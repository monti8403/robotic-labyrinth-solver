"""Plate command mapping, backlash compensation and unstick pulses."""

import math
from typing import Optional, Tuple

from .config import ControlConfig


def axes_to_tilt(
    ux_deg: float,
    uy_deg: float,
    invert_x: bool = False,
    invert_y: bool = False,
    swap_xy: bool = False,
) -> Tuple[float, float]:
    """Map image-frame control angles (ux, uy) to physical (roll_deg, pitch_deg)."""
    sx = -ux_deg if invert_x else ux_deg
    sy = -uy_deg if invert_y else uy_deg
    # Default physical convention from Labirinto_ESP32.ino:
    #   pitch > 0 lowers +X edge -> rolls ball toward +X
    #   roll  > 0 raises +Y edge -> rolls ball toward -Y (adjustable via invert_y/swap_xy)
    if swap_xy:
        return sx, sy
    return -sy, sx


class BacklashCompensator:
    """Single-axis feedforward backlash compensator with peak/valley direction hysteresis
    and optional continuous smooth ramp (`ramp_deg > 0`) to prevent bang-bang kicks.

    When `ramp_deg <= 0`: switches between +backlash_deg/2 and -backlash_deg/2 once the
    command retraces by >= hysteresis_deg from the last extreme.
    When `ramp_deg > 0`: uses a continuous play-operator inverse that stays 100% immune to
    jitter within ±hysteresis_deg and ramps smoothly from -b/2 to +b/2 over `ramp_deg`.
    """

    def __init__(
        self,
        backlash_deg: float = 0.0,
        hysteresis_deg: float = 0.15,
        ramp_deg: float = 0.0,
    ) -> None:
        self.backlash_deg = max(0.0, float(backlash_deg))
        self.hysteresis_deg = max(0.0, float(hysteresis_deg))
        self.ramp_deg = max(0.0, float(ramp_deg))
        self._direction: int = 0
        self._state: float = 0.0
        self._anchor: Optional[float] = None

    def reset(self, anchor_deg: Optional[float] = None) -> None:
        self._direction = 0
        self._state = 0.0
        self._anchor = float(anchor_deg) if anchor_deg is not None else None

    @property
    def direction(self) -> int:
        return self._direction

    @property
    def state(self) -> float:
        return self._state if self.ramp_deg > 1e-9 else float(self._direction)

    def apply(self, cmd_deg: float) -> float:
        if self.backlash_deg <= 1e-9:
            return cmd_deg
        if self._anchor is None:
            self._anchor = cmd_deg
            return cmd_deg

        eps = 1e-12
        if self.ramp_deg > 1e-9:
            delta = cmd_deg - self._anchor
            if abs(delta) > self.hysteresis_deg - eps:
                sign = 1.0 if delta > 0.0 else -1.0
                excess = delta - sign * self.hysteresis_deg
                self._state = max(-1.0, min(1.0, self._state + (2.0 / self.ramp_deg) * excess))
                self._anchor = cmd_deg - sign * self.hysteresis_deg
                self._direction = 1 if self._state > 0.05 else (-1 if self._state < -0.05 else 0)
            return cmd_deg + 0.5 * self.backlash_deg * self._state

        if self._direction == 0:
            delta = cmd_deg - self._anchor
            if delta >= self.hysteresis_deg - eps:
                self._direction = 1
                self._anchor = cmd_deg
            elif delta <= -self.hysteresis_deg + eps:
                self._direction = -1
                self._anchor = cmd_deg
            else:
                return cmd_deg
        elif self._direction > 0:
            if cmd_deg > self._anchor:
                self._anchor = cmd_deg
            elif cmd_deg <= self._anchor - self.hysteresis_deg + eps:
                self._direction = -1
                self._anchor = cmd_deg
        else:
            if cmd_deg < self._anchor:
                self._anchor = cmd_deg
            elif cmd_deg >= self._anchor + self.hysteresis_deg - eps:
                self._direction = 1
                self._anchor = cmd_deg

        self._state = float(self._direction)
        return cmd_deg + 0.5 * self.backlash_deg * self._direction


class PlateDrive:
    def __init__(self, cfg: ControlConfig) -> None:
        self.cfg = cfg
        self.relative_level: Optional[Tuple[float, float]] = None
        self.backlash_roll = BacklashCompensator(cfg.backlash_roll_deg, cfg.backlash_hysteresis_deg, cfg.backlash_ramp_deg)
        self.backlash_pitch = BacklashCompensator(cfg.backlash_pitch_deg, cfg.backlash_hysteresis_deg, cfg.backlash_ramp_deg)
        self.reset()

    def reset(self, reset_backlash: bool = True) -> None:
        self.abort_unstick()
        if reset_backlash:
            self.backlash_roll.reset(self.cfg.roll_trim_deg)
            self.backlash_pitch.reset(self.cfg.pitch_trim_deg)

    def neutral_tilt(self) -> Tuple[float, float]:
        limit = min(6.0, abs(self.cfg.tilt_max_deg))
        trim = self.cfg.roll_trim_deg, self.cfg.pitch_trim_deg
        roll, pitch = self.relative_level if self.relative_level is not None else trim
        return max(-limit, min(limit, roll)), max(-limit, min(limit, pitch))

    def abort_unstick(self) -> None:
        self.unstick_state = 0
        self.unstick_amp_deg = 0.0
        self.unstick_failures = 0
        self._unstick_anchor: Optional[Tuple[float, float]] = None
        self.unstick_tangent = (0.0, 0.0)
        self._unstick_elapsed_s = 0.0

    def update_unstick(
        self, pos: Tuple[float, float], tangent: Tuple[float, float], dt_s: float
    ) -> bool:
        """Advance the pulse sequence and report whether to override the drive command."""
        cfg = self.cfg
        eps = 1e-12
        # Keep retrying. The caller changes direction after failed pulses.
        if self.unstick_state and self._unstick_anchor is not None:
            dx, dy = pos[0] - self._unstick_anchor[0], pos[1] - self._unstick_anchor[1]
            tx, ty = self.unstick_tangent
            if dx * tx + dy * ty >= cfg.unstick_release_mm:
                self.abort_unstick()
                self._unstick_anchor = pos
                return True
            self._unstick_elapsed_s += dt_s
            if self.unstick_state == 1 and self._unstick_elapsed_s + eps >= cfg.unstick_pulse_s:
                self.unstick_state = 2
                self.unstick_amp_deg = cfg.unstick_observe_deg
                self._unstick_elapsed_s = 0.0
            elif self.unstick_state == 2 and self._unstick_elapsed_s + eps >= cfg.unstick_observe_s:
                self.unstick_failures += 1
                self.unstick_state = 1
                level = min(self.unstick_failures, len(cfg.unstick_amplitudes_deg) - 1)
                self.unstick_amp_deg = cfg.unstick_amplitudes_deg[level]
                self._unstick_elapsed_s = 0.0
        elif self._unstick_anchor is None or math.dist(pos, self._unstick_anchor) > cfg.unstick_anchor_mm:
            self._unstick_anchor = pos
            self._unstick_elapsed_s = 0.0
        else:
            self._unstick_elapsed_s += dt_s
            if self._unstick_elapsed_s + eps >= cfg.unstick_stall_s:
                self.unstick_state = 1
                self.unstick_amp_deg = cfg.unstick_amplitudes_deg[0]
                self._unstick_anchor = pos
                self.unstick_tangent = tangent
                self._unstick_elapsed_s = 0.0
        return self.unstick_state != 0
