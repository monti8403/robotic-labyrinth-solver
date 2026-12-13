"""Decoupled Dual-Axis Digital PID Controller & Waypoint Progression Manager.

Control law per axis (Astrom & Hagglund, 2006):
    e(k) = ref(k) - pos_filt(k)
    u(k) = Kp * e(k) + Ki * sum(e * dt) - Kd * v_filt(k)

Derivative operates strictly on measured velocity (-Kd * v) to eliminate derivative kick
during waypoint transitions, with conditional-integration anti-windup and ±tilt_max_deg clamp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from .config import ControlConfig


@dataclass
class ControlOutput:
    roll_deg: float
    pitch_deg: float
    ux_deg: float
    uy_deg: float
    ex_mm: float
    ey_mm: float


class SingleAxisPID:
    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        limit: float,
        integral_limit: float,
        integral_deadband_mm: float = 0.0,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = abs(limit)
        self.integral_limit = abs(integral_limit)
        self.integral_deadband_mm = max(0.0, float(integral_deadband_mm))
        self.integral = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error_mm: float, vel_mm_s: float, dt_s: float) -> float:
        p_term = self.kp * error_mm
        d_term = -self.kd * vel_mm_s
        # Hold integral inside deadband to avoid slow limit-cycle hunting inside backlash
        e_int = error_mm if abs(error_mm) >= self.integral_deadband_mm else 0.0
        proposed_int = max(-self.integral_limit, min(self.integral_limit, self.integral + e_int * dt_s))
        u_unsat = p_term + self.ki * proposed_int + d_term

        # Conditional integration anti-windup
        if -self.limit <= u_unsat <= self.limit:
            self.integral = proposed_int
        elif (u_unsat > self.limit and error_mm < 0.0) or (u_unsat < -self.limit and error_mm > 0.0):
            self.integral = proposed_int

        u = p_term + self.ki * self.integral + d_term
        return max(-self.limit, min(self.limit, u))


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
    """Single-axis feedforward backlash compensator with peak/valley direction hysteresis.

    Adds +backlash_deg/2 when commanding in the positive direction and -backlash_deg/2
    when commanding in the negative direction. Flips direction only after retracing by
    at least hysteresis_deg from the last extreme (peak/valley), avoiding camera-noise
    chatter while still tracking slow monotonic ramps.
    """

    def __init__(self, backlash_deg: float = 0.0, hysteresis_deg: float = 0.15) -> None:
        self.backlash_deg = max(0.0, float(backlash_deg))
        self.hysteresis_deg = max(0.0, float(hysteresis_deg))
        self._direction: int = 0
        self._anchor: Optional[float] = None

    def reset(self) -> None:
        self._direction = 0
        self._anchor = None

    @property
    def direction(self) -> int:
        return self._direction

    def apply(self, cmd_deg: float) -> float:
        if self.backlash_deg <= 1e-9:
            return cmd_deg
        if self._anchor is None:
            self._anchor = cmd_deg
            return cmd_deg

        eps = 1e-12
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

        return cmd_deg + 0.5 * self.backlash_deg * self._direction


class DecoupledDualPID:
    def __init__(self, cfg: ControlConfig) -> None:
        self.cfg = cfg
        self.pid_x = SingleAxisPID(
            cfg.kp, cfg.ki, cfg.kd, cfg.tilt_max_deg, cfg.integral_limit, cfg.integral_deadband_mm
        )
        self.pid_y = SingleAxisPID(
            cfg.kp, cfg.ki, cfg.kd, cfg.tilt_max_deg, cfg.integral_limit, cfg.integral_deadband_mm
        )
        self.backlash_roll = BacklashCompensator(cfg.backlash_roll_deg, cfg.backlash_hysteresis_deg)
        self.backlash_pitch = BacklashCompensator(cfg.backlash_pitch_deg, cfg.backlash_hysteresis_deg)

    def reset(self, reset_backlash: bool = True) -> None:
        self.pid_x.reset()
        self.pid_y.reset()
        if reset_backlash:
            self.backlash_roll.reset()
            self.backlash_pitch.reset()

    def sync_from_config(self) -> None:
        """Sync live-edited ControlConfig gains and backlash parameters into runtime objects."""
        for axis_pid in (self.pid_x, self.pid_y):
            axis_pid.kp = self.cfg.kp
            axis_pid.ki = self.cfg.ki
            axis_pid.kd = self.cfg.kd
            axis_pid.limit = abs(self.cfg.tilt_max_deg)
            axis_pid.integral_limit = abs(self.cfg.integral_limit)
            axis_pid.integral_deadband_mm = max(0.0, float(self.cfg.integral_deadband_mm))
        self.backlash_roll.backlash_deg = max(0.0, float(self.cfg.backlash_roll_deg))
        self.backlash_roll.hysteresis_deg = max(0.0, float(self.cfg.backlash_hysteresis_deg))
        self.backlash_pitch.backlash_deg = max(0.0, float(self.cfg.backlash_pitch_deg))
        self.backlash_pitch.hysteresis_deg = max(0.0, float(self.cfg.backlash_hysteresis_deg))

    def neutral_tilt(self) -> Tuple[float, float]:
        """Return software-leveled neutral (roll_trim_deg, pitch_trim_deg)."""
        return (self.cfg.roll_trim_deg, self.cfg.pitch_trim_deg)

    def update(
        self,
        target_xy_mm: Tuple[float, float],
        pos_xy_mm: Tuple[float, float],
        vel_xy_mm_s: Tuple[float, float],
        dt_s: float,
    ) -> ControlOutput:
        ex = target_xy_mm[0] - pos_xy_mm[0]
        ey = target_xy_mm[1] - pos_xy_mm[1]
        ux = self.pid_x.update(ex, vel_xy_mm_s[0], dt_s)
        uy = self.pid_y.update(ey, vel_xy_mm_s[1], dt_s)

        roll_deg, pitch_deg = axes_to_tilt(ux, uy, self.cfg.invert_x, self.cfg.invert_y, self.cfg.swap_xy)
        roll_deg = self.backlash_roll.apply(roll_deg + self.cfg.roll_trim_deg)
        pitch_deg = self.backlash_pitch.apply(pitch_deg + self.cfg.pitch_trim_deg)
        lim = abs(self.cfg.tilt_max_deg)
        roll_deg = max(-lim, min(lim, roll_deg))
        pitch_deg = max(-lim, min(lim, pitch_deg))

        return ControlOutput(
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            ux_deg=ux,
            uy_deg=uy,
            ex_mm=ex,
            ey_mm=ey,
        )


class WaypointManager:
    def __init__(self, acceptance_radius_mm: float = 8.0) -> None:
        self.acceptance_radius_mm = acceptance_radius_mm
        self.waypoints: List[Tuple[float, float]] = []
        self.idx: int = 0
        self.goal_reached: bool = False

    def set_waypoints(self, waypoints_mm: List[Tuple[float, float]]) -> None:
        self.waypoints = list(waypoints_mm)
        self.idx = 1 if len(self.waypoints) > 1 else 0
        self.goal_reached = False

    @property
    def active_waypoint(self) -> Optional[Tuple[float, float]]:
        if not self.waypoints:
            return None
        return self.waypoints[min(self.idx, len(self.waypoints) - 1)]

    def update(self, x_mm: float, y_mm: float) -> Optional[Tuple[float, float]]:
        if not self.waypoints:
            return None
        while self.idx < len(self.waypoints):
            wx, wy = self.waypoints[self.idx]
            if math.hypot(wx - x_mm, wy - y_mm) <= self.acceptance_radius_mm:
                if self.idx == len(self.waypoints) - 1:
                    self.goal_reached = True
                    return (wx, wy)
                self.idx += 1
            else:
                break
        return self.active_waypoint
