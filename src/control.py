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
    u_along_deg: float = 0.0
    u_cross_deg: float = 0.0
    stall_boost: bool = False
    anti_stall_deg: float = 0.0
    anti_stall_state: str = "IDLE"
    stall_limit_hit: bool = False


class SingleAxisPID:
    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        limit: float,
        integral_limit: float,
        integral_deadband_mm: float = 0.0,
        zero_cross_bleed: float = 1.0,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = abs(limit)
        self.integral_limit = abs(integral_limit)
        self.integral_deadband_mm = max(0.0, float(integral_deadband_mm))
        self.zero_cross_bleed = max(0.0, min(1.0, float(zero_cross_bleed)))
        self.integral = 0.0
        self._prev_error = 0.0

    def reset(self) -> None:
        self.integral = 0.0
        self._prev_error = 0.0

    def update(self, error_mm: float, vel_mm_s: float, dt_s: float) -> float:
        # Bleed stale opposing integral on error sign reversal to prevent slingshot overshoot
        if (
            self.zero_cross_bleed < 1.0
            and abs(error_mm) >= self.integral_deadband_mm
            and (self._prev_error * error_mm) < 0.0
        ):
            self.integral *= self.zero_cross_bleed
        if abs(error_mm) >= self.integral_deadband_mm:
            self._prev_error = error_mm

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


class AntiStallController:
    """Progressive tilt-boost anti-stall state machine for static-friction / deadband recovery.

    Monitors filtered ball displacement around a spatial anchor (immune to isolated 1-frame
    velocity-noise spikes at 60 Hz). When the ball remains trapped within ``move_thresh_mm``
    for ``stall_time_s`` without reaching the goal, it adds stepped extra tilt ``step_deg``
    every ``step_period_s`` strictly along the active commanded / path direction up to
    ``max_extra_deg`` (and bounded by ``total_cap_deg <= tilt_max_deg``).

    On confirmed breakaway (``release_disp_mm``), extra tilt decays smoothly (faster at high
    breakaway speeds) into a short cooldown to prevent both slingshot overshoot and immediate
    re-stalling. If the ball stays immobile at the cap for ``max_hold_s``, it safely releases
    the extra effort and enters a thermal/safety cooldown (locking after ``max_cycles`` failed
    attempts at the same physical spot until the ball moves or the goal changes).
    """

    def __init__(self, cfg: ControlConfig) -> None:
        self.enabled: bool = False
        self.move_thresh_mm: float = 1.5
        self.release_disp_mm: float = 4.0
        self.stall_time_s: float = 2.5
        self.step_deg: float = 0.25
        self.step_period_s: float = 0.5
        self.max_extra_deg: float = 2.0
        self.total_cap_deg: float = 5.5
        self.max_hold_s: float = 3.0
        self.release_rate_deg_s: float = 3.0
        self.fast_release_speed_mm_s: float = 50.0
        self.fast_release_rate_deg_s: float = 10.0
        self.cooldown_s: float = 1.0
        self.max_fail_cooldown_s: float = 5.0
        self.max_cycles: int = 2
        self.state: str = "IDLE"
        self.extra_deg: float = 0.0
        self._anchor_pos: Optional[Tuple[float, float]] = None
        self._stall_anchor: Optional[Tuple[float, float]] = None
        self._stall_timer_s: float = 0.0
        self._step_timer_s: float = 0.0
        self._hold_timer_s: float = 0.0
        self._cooldown_s: float = 0.0
        self._output_saturated: bool = False
        self._fail_release: bool = False
        self._fail_cycles: int = 0
        self._fail_spot: Optional[Tuple[float, float]] = None
        self.sync_from_config(cfg)

    def sync_from_config(self, cfg: ControlConfig) -> None:
        was_enabled = self.enabled
        self.enabled = bool(getattr(cfg, "anti_stall_enabled", False))
        self.move_thresh_mm = max(0.1, float(getattr(cfg, "anti_stall_move_thresh_mm", 1.5)))
        self.release_disp_mm = max(self.move_thresh_mm + 0.5, float(getattr(cfg, "anti_stall_release_disp_mm", 4.0)))
        self.stall_time_s = max(0.1, float(getattr(cfg, "anti_stall_time_s", 2.5)))
        self.step_deg = max(0.05, float(getattr(cfg, "anti_stall_step_deg", 0.25)))
        self.step_period_s = max(0.05, float(getattr(cfg, "anti_stall_step_period_s", 0.5)))
        self.max_extra_deg = max(0.0, float(getattr(cfg, "anti_stall_max_extra_deg", 2.0)))
        self.total_cap_deg = min(
            abs(float(cfg.tilt_max_deg)),
            max(0.5, abs(float(getattr(cfg, "anti_stall_total_cap_deg", 5.5)))),
        )
        self.max_hold_s = max(0.2, float(getattr(cfg, "anti_stall_max_hold_s", 3.0)))
        self.release_rate_deg_s = max(0.2, float(getattr(cfg, "anti_stall_release_rate_deg_s", 3.0)))
        self.fast_release_speed_mm_s = max(5.0, float(getattr(cfg, "anti_stall_fast_release_speed_mm_s", 50.0)))
        self.fast_release_rate_deg_s = max(
            self.release_rate_deg_s, float(getattr(cfg, "anti_stall_fast_release_rate_deg_s", 10.0))
        )
        self.cooldown_s = max(0.0, float(getattr(cfg, "anti_stall_cooldown_s", 1.0)))
        self.max_fail_cooldown_s = max(self.cooldown_s, float(getattr(cfg, "anti_stall_max_fail_cooldown_s", 5.0)))
        self.max_cycles = max(1, int(getattr(cfg, "anti_stall_max_cycles", 2)))
        if was_enabled and not self.enabled:
            self.reset()
        elif self.extra_deg > self.max_extra_deg:
            self.extra_deg = self.max_extra_deg

    def reset(self) -> None:
        self.state = "IDLE"
        self.extra_deg = 0.0
        self._anchor_pos = None
        self._stall_anchor = None
        self._stall_timer_s = 0.0
        self._step_timer_s = 0.0
        self._hold_timer_s = 0.0
        self._cooldown_s = 0.0
        self._output_saturated = False
        self._fail_release = False
        self._fail_cycles = 0
        self._fail_spot = None

    def set_output_saturated(self, saturated: bool) -> None:
        self._output_saturated = bool(saturated)

    def update(
        self,
        pos_xy_mm: Tuple[float, float],
        vel_xy_mm_s: Tuple[float, float],
        dt_s: float,
        *,
        active: bool,
        goal_reached: bool,
        dir_unit: Optional[Tuple[float, float]] = None,
    ) -> Tuple[float, str, bool]:
        """Advance anti-stall state machine. Returns ``(extra_deg, state, limit_hit_event)``."""
        if not self.enabled or self.max_extra_deg <= 1e-9:
            if self.state != "IDLE" or self.extra_deg != 0.0:
                self.reset()
            return 0.0, "IDLE", False

        if goal_reached:
            self.reset()
            return 0.0, "IDLE", False

        if not active:
            if self.state in ("RAMPING", "MAX_HOLD", "RELEASING"):
                self.extra_deg = 0.0
                self.state = "IDLE"
                self._stall_timer_s = 0.0
                self._step_timer_s = 0.0
                self._hold_timer_s = 0.0
                self._stall_anchor = None
                self._output_saturated = False
            elif self.state == "IDLE":
                self._anchor_pos = pos_xy_mm
                self._stall_timer_s = 0.0
            return 0.0, self.state, False

        if dt_s <= 0.0 or dt_s > 0.25:
            return self.extra_deg, self.state, False

        limit_hit = False
        vx, vy = vel_xy_mm_s
        speed = math.hypot(vx, vy)

        if self.state == "LIMIT_STOP":
            if (
                self._fail_spot is not None
                and math.hypot(pos_xy_mm[0] - self._fail_spot[0], pos_xy_mm[1] - self._fail_spot[1]) > 10.0
            ):
                self.reset()
                self._anchor_pos = pos_xy_mm
            return 0.0, self.state, False

        if self.state == "COOLDOWN":
            self._cooldown_s = max(0.0, self._cooldown_s - dt_s)
            self._anchor_pos = pos_xy_mm
            self._stall_timer_s = 0.0
            if self._cooldown_s <= 0.0:
                self.state = "IDLE"
            return 0.0, self.state, False

        if self.state == "RELEASING":
            v_along = (vx * dir_unit[0] + vy * dir_unit[1]) if dir_unit is not None else speed
            eff_speed = max(abs(v_along), speed)
            rate = self.fast_release_rate_deg_s if eff_speed >= self.fast_release_speed_mm_s else self.release_rate_deg_s
            self.extra_deg = max(0.0, self.extra_deg - rate * dt_s)
            self._anchor_pos = pos_xy_mm
            self._stall_timer_s = 0.0
            if self.extra_deg <= 1e-6:
                self.extra_deg = 0.0
                self._output_saturated = False
                if self._fail_release:
                    self._fail_release = False
                    if self._fail_cycles >= self.max_cycles:
                        self.state = "LIMIT_STOP"
                    else:
                        self.state = "COOLDOWN"
                        self._cooldown_s = self.max_fail_cooldown_s
                else:
                    if self.cooldown_s > 0.0:
                        self.state = "COOLDOWN"
                        self._cooldown_s = self.cooldown_s
                    else:
                        self.state = "IDLE"
            return self.extra_deg, self.state, False

        if self.state == "IDLE":
            if self._anchor_pos is None:
                self._anchor_pos = pos_xy_mm
                self._stall_timer_s = 0.0
                return 0.0, "IDLE", False

            disp = math.hypot(pos_xy_mm[0] - self._anchor_pos[0], pos_xy_mm[1] - self._anchor_pos[1])
            if disp > self.move_thresh_mm:
                self._anchor_pos = pos_xy_mm
                self._stall_timer_s = 0.0
                if (
                    self._fail_spot is not None
                    and math.hypot(pos_xy_mm[0] - self._fail_spot[0], pos_xy_mm[1] - self._fail_spot[1]) > 10.0
                ):
                    self._fail_cycles = 0
                    self._fail_spot = None
                return 0.0, "IDLE", False

            self._stall_timer_s += dt_s
            if self._stall_timer_s >= self.stall_time_s - 1e-9:
                self._stall_anchor = self._anchor_pos
                self._step_timer_s = 0.0
                self._hold_timer_s = 0.0
                self._fail_release = False
                self._output_saturated = False
                self.extra_deg = min(self.max_extra_deg, self.step_deg)
                self.state = "MAX_HOLD" if self.extra_deg >= self.max_extra_deg - 1e-9 else "RAMPING"
            return self.extra_deg, self.state, False

        # States RAMPING and MAX_HOLD: check confirmed breakaway first
        anchor = self._stall_anchor if self._stall_anchor is not None else pos_xy_mm
        dx = pos_xy_mm[0] - anchor[0]
        dy = pos_xy_mm[1] - anchor[1]
        disp_tot = math.hypot(dx, dy)
        disp_fwd = (dx * dir_unit[0] + dy * dir_unit[1]) if dir_unit is not None else disp_tot
        if disp_tot >= self.release_disp_mm or (disp_fwd >= 0.85 * self.release_disp_mm and speed >= 10.0):
            self._fail_cycles = 0
            self._fail_spot = None
            self._fail_release = False
            self._stall_anchor = None
            self._output_saturated = False
            self.state = "RELEASING"
            return self.extra_deg, self.state, False

        if self.state == "RAMPING":
            if self._output_saturated or self.extra_deg >= self.max_extra_deg - 1e-9:
                self.state = "MAX_HOLD"
                self._hold_timer_s = 0.0
            else:
                self._step_timer_s += dt_s
                while self._step_timer_s >= self.step_period_s - 1e-9:
                    self._step_timer_s = max(0.0, self._step_timer_s - self.step_period_s)
                    self.extra_deg = min(self.max_extra_deg, self.extra_deg + self.step_deg)
                    if self.extra_deg >= self.max_extra_deg - 1e-9:
                        self.state = "MAX_HOLD"
                        self._hold_timer_s = 0.0
                        break
        elif self.state == "MAX_HOLD":
            self._hold_timer_s += dt_s
            if self._hold_timer_s >= self.max_hold_s - 1e-9:
                limit_hit = True
                if (
                    self._fail_spot is not None
                    and math.hypot(pos_xy_mm[0] - self._fail_spot[0], pos_xy_mm[1] - self._fail_spot[1]) <= 10.0
                ):
                    self._fail_cycles += 1
                else:
                    self._fail_cycles = 1
                    self._fail_spot = pos_xy_mm
                self._fail_release = True
                self._stall_anchor = None
                self.state = "RELEASING"

        return self.extra_deg, self.state, limit_hit


class DecoupledDualPID:
    """Dual-axis ball-on-plate controller supporting 3 live-selectable modes:
    - 'classic_pid': Option A PID + step backlash compensator.
    - 'smooth_pid':  Option A PID + continuous ramp backlash + zero-crossing integral bleed.
    - 'cascade_vel': Outer position -> radially capped velocity ref (v_max) -> inner velocity PI
                     + continuous ramp backlash (eliminates high-speed slingshots).
    """

    def __init__(self, cfg: ControlConfig) -> None:
        self.cfg = cfg
        self.pid_x = SingleAxisPID(
            cfg.kp, cfg.ki, cfg.kd, cfg.tilt_max_deg, cfg.integral_limit, cfg.integral_deadband_mm
        )
        self.pid_y = SingleAxisPID(
            cfg.kp, cfg.ki, cfg.kd, cfg.tilt_max_deg, cfg.integral_limit, cfg.integral_deadband_mm
        )
        self._vel_int_x = 0.0
        self._vel_int_y = 0.0
        self._prev_ev_x = 0.0
        self._prev_ev_y = 0.0
        self._reset_path_frame()
        self._still_time_s = 0.0
        self._was_stalled = False
        self.backlash_roll = BacklashCompensator(cfg.backlash_roll_deg, cfg.backlash_hysteresis_deg, cfg.backlash_ramp_deg)
        self.backlash_pitch = BacklashCompensator(cfg.backlash_pitch_deg, cfg.backlash_hysteresis_deg, cfg.backlash_ramp_deg)
        self.anti_stall = AntiStallController(cfg)
        self.sync_from_config()
        self.backlash_roll.reset(cfg.roll_trim_deg)
        self.backlash_pitch.reset(cfg.pitch_trim_deg)

    def _reset_path_frame(self) -> None:
        self._vel_int_along = 0.0
        self._prev_ev_along = 0.0
        self._vel_int_cross = 0.0
        self._prev_ev_cross = 0.0
        self._path_still_s = 0.0
        self._stall_pos: Optional[Tuple[float, float]] = None
        self._prev_path_velocity = (0.0, 0.0)
        self._coast_s = 0.0

    def reset_anti_stall(self) -> None:
        self.anti_stall.reset()

    def reset(self, reset_backlash: bool = True) -> None:
        self.pid_x.reset()
        self.pid_y.reset()
        self._vel_int_x = 0.0
        self._vel_int_y = 0.0
        self._prev_ev_x = 0.0
        self._prev_ev_y = 0.0
        self._reset_path_frame()
        self._still_time_s = 0.0
        self._was_stalled = False
        self.anti_stall.reset()
        if reset_backlash:
            self.backlash_roll.reset(self.cfg.roll_trim_deg)
            self.backlash_pitch.reset(self.cfg.pitch_trim_deg)

    def sync_from_config(self) -> None:
        """Sync live-edited ControlConfig mode, gains, and backlash parameters into runtime objects."""
        mode = str(getattr(self.cfg, "controller_mode", "classic_pid"))
        use_smooth = mode in ("smooth_pid", "cascade_vel")
        bleed = 0.25 if mode == "smooth_pid" else 1.0
        eff_ramp = max(1.2, float(self.cfg.backlash_ramp_deg)) if use_smooth else float(self.cfg.backlash_ramp_deg)
        for axis_pid in (self.pid_x, self.pid_y):
            axis_pid.kp = self.cfg.kp
            axis_pid.ki = self.cfg.ki
            axis_pid.kd = self.cfg.kd
            axis_pid.limit = abs(self.cfg.tilt_max_deg)
            axis_pid.integral_limit = abs(self.cfg.integral_limit)
            axis_pid.integral_deadband_mm = max(0.0, float(self.cfg.integral_deadband_mm))
            axis_pid.zero_cross_bleed = bleed
        self.backlash_roll.backlash_deg = max(0.0, float(self.cfg.backlash_roll_deg))
        self.backlash_roll.hysteresis_deg = max(0.0, float(self.cfg.backlash_hysteresis_deg))
        self.backlash_roll.ramp_deg = max(0.0, eff_ramp) if use_smooth else 0.0
        self.backlash_pitch.backlash_deg = max(0.0, float(self.cfg.backlash_pitch_deg))
        self.backlash_pitch.hysteresis_deg = max(0.0, float(self.cfg.backlash_hysteresis_deg))
        self.backlash_pitch.ramp_deg = max(0.0, eff_ramp) if use_smooth else 0.0
        self.anti_stall.sync_from_config(self.cfg)

    def neutral_tilt(self) -> Tuple[float, float]:
        """Return software-leveled neutral (roll_trim_deg, pitch_trim_deg)."""
        return (self.cfg.roll_trim_deg, self.cfg.pitch_trim_deg)

    def _update_cascade_vel(
        self,
        ex: float,
        ey: float,
        vx: float,
        vy: float,
        dt_s: float,
    ) -> Tuple[float, float]:
        # Outer position loop -> desired velocity capped radially at cascade_v_max_mm_s
        k_pos = (self.cfg.kp / self.cfg.kd) if self.cfg.kd > 1e-6 else 1.0
        k_vel = max(1e-4, self.cfg.kd)
        k_ivel = max(0.0, self.cfg.ki)
        v_max = max(10.0, float(self.cfg.cascade_v_max_mm_s))
        pf_on = bool(getattr(self.cfg, "path_frame_control", False))
        # Honor Enrico spec: stiction_ff = 0 when path_frame_control is active (incl. goal brake zone!)
        stiction_ff = 0.0 if pf_on else max(0.0, float(getattr(self.cfg, "stiction_ff_deg", 0.0)))
        lim = abs(self.cfg.tilt_max_deg)
        # Keep goal-brake / 2D fallback integral calm (<= 350) when path_frame uses high IntLim for stalls
        int_lim = min(abs(self.cfg.integral_limit), 350.0) if pf_on else abs(self.cfg.integral_limit)
        db = max(0.0, float(self.cfg.integral_deadband_mm))

        vx_ref = k_pos * ex
        vy_ref = k_pos * ey
        v_mag = math.hypot(vx_ref, vy_ref)
        if v_mag > v_max:
            scale = v_max / v_mag
            vx_ref *= scale
            vy_ref *= scale

        # Stribeck / Coulomb static-friction feedforward (Olsson et al. 1998):
        # Applied only when stationary (|v| < 20 mm/s) and outside deadband, fading smoothly to 0
        # as the ball starts rolling so breakaway is fast without post-breakaway slingshot.
        ux_ff, uy_ff = 0.0, 0.0
        if stiction_ff > 1e-9:
            e_mag = math.hypot(ex, ey)
            v_ref_mag = math.hypot(vx_ref, vy_ref)
            v_speed = math.hypot(vx, vy)
            err_gate = max(0.0, min(1.0, (e_mag - db) / 10.0))
            stick_gate = max(0.0, 1.0 - v_speed / 20.0)
            if err_gate > 0.0 and stick_gate > 0.0 and v_ref_mag > 1e-6:
                ff_mag = stiction_ff * err_gate * stick_gate
                ux_ff = ff_mag * (vx_ref / v_ref_mag)
                uy_ff = ff_mag * (vy_ref / v_ref_mag)

        def _inner_pi(
            e_pos: float,
            v_ref_ax: float,
            v_meas_ax: float,
            ev: float,
            prev_ev: float,
            v_int: float,
            u_ff: float,
        ) -> Tuple[float, float, float]:
            # Bleed velocity integral when velocity error flips sign (prevents slingshot)
            if (prev_ev * ev) < 0.0 and abs(ev) > 5.0:
                v_int *= 0.25
            # Breakaway integral release when Stribeck FF is enabled: once rolling along target,
            # bleed stale static-breakaway integral smoothly (tau = 0.15 s) to prevent overspeed.
            if (
                stiction_ff > 1e-9
                and dt_s > 0.0
                and abs(v_meas_ax) > 15.0
                and (v_meas_ax * v_ref_ax) > 0.0
                and (v_int * v_ref_ax) > 0.0
            ):
                v_int *= math.exp(-dt_s / 0.15)
            ev_int = ev if abs(e_pos) >= db else 0.0
            proposed = max(-int_lim, min(int_lim, v_int + ev_int * dt_s))
            u_unsat = k_vel * ev + k_ivel * proposed + u_ff
            if -lim <= u_unsat <= lim or (u_unsat > lim and ev < 0.0) or (u_unsat < -lim and ev > 0.0):
                v_int = proposed
            u = max(-lim, min(lim, k_vel * ev + k_ivel * v_int + u_ff))
            return u, ev, v_int

        # Always-on 1-step integral reset at breakaway after >= 1.0 s standstill
        v_speed_now = math.hypot(vx, vy)
        if v_speed_now < 5.0:
            self._still_time_s += max(0.0, dt_s)
            if self._still_time_s >= 1.0:
                self._was_stalled = True
        else:
            self._still_time_s = 0.0
            if self._was_stalled and v_speed_now > 15.0 and (vx * ex + vy * ey) > 0.0:
                self._vel_int_x = 0.0
                self._vel_int_y = 0.0
                self._was_stalled = False

        ux, self._prev_ev_x, self._vel_int_x = _inner_pi(
            ex, vx_ref, vx, vx_ref - vx, self._prev_ev_x, self._vel_int_x, ux_ff
        )
        uy, self._prev_ev_y, self._vel_int_y = _inner_pi(
            ey, vy_ref, vy, vy_ref - vy, self._prev_ev_y, self._vel_int_y, uy_ff
        )
        return ux, uy

    def interrupt_standstill(self) -> None:
        """A missing measurement interrupts the boost timer without discarding the integral."""
        self._path_still_s = 0.0

    @property
    def stall_boost(self) -> bool:
        return self._path_still_s >= 1.0

    def _update_cascade_path_frame(
        self,
        ex: float,
        ey: float,
        vx: float,
        vy: float,
        dt_s: float,
        tangent: Tuple[float, float],
        straight_corridor: bool,
        pos_xy_mm: Tuple[float, float],
    ) -> Tuple[float, float, float, float]:
        """Path-frame velocity cascade (Enrico follow-up 2):
        - Reduces forward drive to zero at overspeed and coasts briefly after a rebound.
        - Uses rolling_ff_deg instead of standstill kick (stiction_ff=0)
        - Silences transverse axis inside ±cross_deadband_mm on straight corridors
        - Releases stall integral only after confirmed forward motion.
        Returns (ux, uy, u_along, u_cross).
        """
        t_norm = math.hypot(tangent[0], tangent[1])
        tx, ty = (tangent[0] / t_norm, tangent[1] / t_norm) if t_norm > 1e-9 else (1.0, 0.0)
        nx, ny = -ty, tx

        e_along = ex * tx + ey * ty
        v_along = vx * tx + vy * ty
        e_cross = ex * nx + ey * ny
        v_cross = vx * nx + vy * ny

        k_pos = (self.cfg.kp / self.cfg.kd) if self.cfg.kd > 1e-6 else 1.0
        k_vel = max(1e-4, self.cfg.kd)
        k_ivel = max(0.0, self.cfg.ki)
        v_max = max(10.0, float(self.cfg.cascade_v_max_mm_s))
        v_min = max(0.0, min(v_max, float(getattr(self.cfg, "v_min_mm_s", 20.0))))
        rolling_ff = float(getattr(self.cfg, "rolling_ff_deg", 0.0))
        cross_db = max(0.0, float(getattr(self.cfg, "cross_deadband_mm", 4.0)))
        lim = abs(self.cfg.tilt_max_deg)
        int_lim = abs(self.cfg.integral_limit)
        db = max(0.0, float(self.cfg.integral_deadband_mm))

        # 1) Always-on standstill detector & 1-step integral release on breakaway
        if 0.0 < dt_s <= 0.25 and math.hypot(vx, vy) < 5.0:
            self._path_still_s += dt_s
            if self.stall_boost:
                self._stall_pos = pos_xy_mm
        else:
            self.interrupt_standstill()
        if self._stall_pos is not None and v_along > 20.0:
            dx, dy = pos_xy_mm[0] - self._stall_pos[0], pos_xy_mm[1] - self._stall_pos[1]
            if dx * tx + dy * ty >= 4.0:
                self._vel_int_along = 0.0
                self._stall_pos = None

        # Compare both samples on the same tangent so a corner alone cannot trigger a rebound.
        prev_along = self._prev_path_velocity[0] * tx + self._prev_path_velocity[1] * ty
        self._prev_path_velocity = (vx, vy)
        self._coast_s = max(0.0, self._coast_s - max(0.0, dt_s))
        if 0.0 < dt_s <= 0.10 and prev_along < 0.0 < v_along and v_along - prev_along >= 40.0:
            self._coast_s = 0.18

        # 2) Keep steering during the coast. The separate 2D goal controller can still brake.
        eff_rolling_ff = rolling_ff if straight_corridor else 0.0
        v_ref_cap = v_max if straight_corridor else max(v_min, 0.7 * v_max)
        v_ref_along = max(v_min, min(v_ref_cap, k_pos * e_along))
        ev_along = v_ref_along - v_along
        if self._stall_pos is None and (self._prev_ev_along * ev_along) < 0.0 and abs(ev_along) > 5.0:
            self._vel_int_along *= 0.25
        self._prev_ev_along = ev_along

        ev_int = ev_along if (abs(e_along) >= db or v_along < v_min) else 0.0
        # Accelerate only new integral increments, never the effort already stored.
        if self.stall_boost:
            ev_int *= 3.0
        proposed = max(-int_lim, min(int_lim, self._vel_int_along + ev_int * dt_s))
        u_unsat = eff_rolling_ff + k_vel * ev_along + k_ivel * proposed
        if self._coast_s > 0.0:
            u_along = 0.0
        else:
            # No reverse drive up to 140 mm/s (preserves backlash & rebound coast);
            # apply gentle capped braking only on runaway breakaway shots (>140 mm/s).
            lo_lim = -min(1.5, 0.015 * (v_along - 140.0)) if v_along > 140.0 else 0.0
            if lo_lim <= u_unsat <= lim or (u_unsat > lim and ev_along < 0.0) or (u_unsat < lo_lim and ev_along > 0.0):
                self._vel_int_along = proposed
            u_along = max(lo_lim, min(lim, eff_rolling_ff + k_vel * ev_along + k_ivel * self._vel_int_along))

        # 3) Cross-path control: quiet inside ±cross_deadband_mm on straight corridors, full 2-D at corners
        if straight_corridor:
            self._vel_int_cross = 0.0
            self._prev_ev_cross = 0.0
            if abs(e_cross) <= cross_db:
                u_cross = 0.0
            else:
                e_eff = e_cross - math.copysign(cross_db, e_cross)
                u_cross = max(-lim, min(lim, 0.5 * self.cfg.kp * e_eff - 0.5 * self.cfg.kd * v_cross))
        else:
            v_ref_cross = max(-v_max, min(v_max, k_pos * e_cross))
            ev_cross = v_ref_cross - v_cross
            if (self._prev_ev_cross * ev_cross) < 0.0 and abs(ev_cross) > 5.0:
                self._vel_int_cross *= 0.25
            self._prev_ev_cross = ev_cross
            ev_c_int = ev_cross if abs(e_cross) >= db else 0.0
            prop_c = max(-int_lim, min(int_lim, self._vel_int_cross + ev_c_int * dt_s))
            uc_unsat = k_vel * ev_cross + k_ivel * prop_c
            if -lim <= uc_unsat <= lim or (uc_unsat > lim and ev_cross < 0.0) or (uc_unsat < -lim and ev_cross > 0.0):
                self._vel_int_cross = prop_c
            u_cross = max(-lim, min(lim, k_vel * ev_cross + k_ivel * self._vel_int_cross))

        # 4) Rotate back to image frame (ux, uy)
        ux = max(-lim, min(lim, u_along * tx + u_cross * nx))
        uy = max(-lim, min(lim, u_along * ty + u_cross * ny))
        return ux, uy, u_along, u_cross

    def update(
        self,
        target_xy_mm: Tuple[float, float],
        pos_xy_mm: Tuple[float, float],
        vel_xy_mm_s: Tuple[float, float],
        dt_s: float,
        path_tangent: Optional[Tuple[float, float]] = None,
        remaining_path_mm: Optional[float] = None,
        straight_corridor: bool = False,
        has_path_los: bool = True,
        goal_reached: bool = False,
        anti_stall_active: bool = True,
    ) -> ControlOutput:
        ex = target_xy_mm[0] - pos_xy_mm[0]
        ey = target_xy_mm[1] - pos_xy_mm[1]
        mode = str(getattr(self.cfg, "controller_mode", "classic_pid"))
        use_pf = (
            mode == "cascade_vel"
            and bool(getattr(self.cfg, "path_frame_control", False))
            and path_tangent is not None
            and has_path_los
            and (
                remaining_path_mm is None
                or remaining_path_mm > float(getattr(self.cfg, "goal_brake_zone_mm", 35.0))
            )
        )
        tx, ty = 1.0, 0.0
        has_tangent = False
        if path_tangent is not None:
            tn = math.hypot(path_tangent[0], path_tangent[1])
            if tn > 1e-9:
                tx, ty = path_tangent[0] / tn, path_tangent[1] / tn
                has_tangent = True

        if use_pf:
            ux, uy, u_along, u_cross = self._update_cascade_path_frame(
                ex, ey, vel_xy_mm_s[0], vel_xy_mm_s[1], dt_s, path_tangent, straight_corridor, pos_xy_mm  # type: ignore[arg-type]
            )
            self._vel_int_x = 0.0
            self._vel_int_y = 0.0
        elif mode == "cascade_vel":
            self._reset_path_frame()
            ux, uy = self._update_cascade_vel(ex, ey, vel_xy_mm_s[0], vel_xy_mm_s[1], dt_s)
            if has_tangent:
                u_along = ux * tx + uy * ty
                u_cross = ux * (-ty) + uy * tx
            else:
                u_along, u_cross = 0.0, 0.0
        else:
            ux = self.pid_x.update(ex, vel_xy_mm_s[0], dt_s)
            uy = self.pid_y.update(ey, vel_xy_mm_s[1], dt_s)
            if has_tangent:
                u_along = ux * tx + uy * ty
                u_cross = ux * (-ty) + uy * tx
            else:
                u_along, u_cross = 0.0, 0.0

        # Progressive anti-stall tilt boost strictly along the commanded / path direction
        lim = abs(self.cfg.tilt_max_deg)
        coasting = use_pf and (self._coast_s > 0.0)
        dir_unit: Optional[Tuple[float, float]] = None
        if use_pf and has_tangent:
            dir_unit = (tx, ty)
        else:
            u_norm = math.hypot(ux, uy)
            e_norm = math.hypot(ex, ey)
            if u_norm >= 0.25:
                dir_unit = (ux / u_norm, uy / u_norm)
            elif e_norm > 1e-6:
                dir_unit = (ex / e_norm, ey / e_norm)

        err_far_enough = use_pf or (math.hypot(ex, ey) > max(float(self.cfg.integral_deadband_mm), 2.0))
        can_anti_stall = anti_stall_active and (not goal_reached) and (not coasting) and (dir_unit is not None) and err_far_enough
        anti_stall_deg, anti_stall_state, stall_limit_hit = self.anti_stall.update(
            pos_xy_mm,
            vel_xy_mm_s,
            dt_s,
            active=can_anti_stall,
            goal_reached=goal_reached,
            dir_unit=dir_unit,
        )
        if anti_stall_deg > 1e-9 and dir_unit is not None:
            if use_pf:
                u_along = min(lim, u_along + anti_stall_deg)
                nx, ny = -ty, tx
                ux = max(-lim, min(lim, u_along * tx + u_cross * nx))
                uy = max(-lim, min(lim, u_along * ty + u_cross * ny))
            else:
                ux = max(-lim, min(lim, ux + anti_stall_deg * dir_unit[0]))
                uy = max(-lim, min(lim, uy + anti_stall_deg * dir_unit[1]))
                if has_tangent:
                    u_along = ux * tx + uy * ty
                    u_cross = ux * (-ty) + uy * tx

        roll_deg, pitch_deg = axes_to_tilt(ux, uy, self.cfg.invert_x, self.cfg.invert_y, self.cfg.swap_xy)
        roll_deg = self.backlash_roll.apply(roll_deg + self.cfg.roll_trim_deg)
        pitch_deg = self.backlash_pitch.apply(pitch_deg + self.cfg.pitch_trim_deg)
        if anti_stall_deg > 1e-9:
            eff_cap = min(lim, self.anti_stall.total_cap_deg)
            hit_cap = (abs(roll_deg) >= eff_cap - 1e-3) or (abs(pitch_deg) >= eff_cap - 1e-3)
            self.anti_stall.set_output_saturated(hit_cap)
            roll_deg = max(-eff_cap, min(eff_cap, roll_deg))
            pitch_deg = max(-eff_cap, min(eff_cap, pitch_deg))
        else:
            self.anti_stall.set_output_saturated(False)
            roll_deg = max(-lim, min(lim, roll_deg))
            pitch_deg = max(-lim, min(lim, pitch_deg))

        return ControlOutput(
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            ux_deg=ux,
            uy_deg=uy,
            ex_mm=ex,
            ey_mm=ey,
            u_along_deg=u_along,
            u_cross_deg=u_cross,
            stall_boost=use_pf and self.stall_boost,
            anti_stall_deg=anti_stall_deg,
            anti_stall_state=anti_stall_state,
            stall_limit_hit=stall_limit_hit,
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


class CarrotTracker:
    """Pure-pursuit moving-target ("carrot") tracker on a dense A* centerline polyline.

    Projects the ball position onto a local arc-length window around previous progress `s`
    (preventing cross-wall jumps into parallel corridors), advances smoothly even when the
    ball slides along a corridor wall, and places the PID target `lookahead_mm` ahead on
    the polyline (clamped to the final goal).
    """

    def __init__(
        self,
        lookahead_mm: float = 32.0,
        acceptance_radius_mm: float = 14.0,
        back_window_mm: float = 15.0,
        fwd_window_mm: float = 55.0,
    ) -> None:
        self.lookahead_mm = max(2.0, float(lookahead_mm))
        self.acceptance_radius_mm = max(1.0, float(acceptance_radius_mm))
        self.back_window_mm = max(0.0, float(back_window_mm))
        self.fwd_window_mm = max(5.0, float(fwd_window_mm))
        self.path_mm: List[Tuple[float, float]] = []
        self.cum_s: List[float] = []
        self.total_length_mm: float = 0.0
        self.progress_s: float = 0.0
        self.cross_track_err_mm: float = 0.0
        self.has_path_los: bool = True
        self.goal_reached: bool = False
        self._active_target: Optional[Tuple[float, float]] = None
        self._initialized: bool = False

    def set_path(self, path_mm: List[Tuple[float, float]]) -> None:
        self.path_mm = list(path_mm)
        self.cum_s = []
        self.total_length_mm = 0.0
        self.progress_s = 0.0
        self.cross_track_err_mm = 0.0
        self.has_path_los = True
        self.goal_reached = False
        self._initialized = False
        if not self.path_mm:
            self._active_target = None
            return
        self.cum_s = [0.0]
        for i in range(1, len(self.path_mm)):
            dx = self.path_mm[i][0] - self.path_mm[i - 1][0]
            dy = self.path_mm[i][1] - self.path_mm[i - 1][1]
            self.cum_s.append(self.cum_s[-1] + math.hypot(dx, dy))
        self.total_length_mm = self.cum_s[-1]
        self._active_target = self._sample_at_s(min(self.total_length_mm, self.lookahead_mm))

    def resync_full_path(self) -> None:
        """Allow next update() to project globally onto the full polyline (e.g. live mode switch)."""
        self._initialized = False

    @property
    def active_target(self) -> Optional[Tuple[float, float]]:
        return self._active_target

    @property
    def progress_pct(self) -> float:
        if self.total_length_mm <= 1e-6:
            return 100.0 if self.goal_reached else 0.0
        return max(0.0, min(100.0, 100.0 * self.progress_s / self.total_length_mm))

    @property
    def remaining_length_mm(self) -> float:
        return max(0.0, self.total_length_mm - self.progress_s)

    def tangent_at(self, s_mm: float, window_mm: float = 10.0) -> Optional[Tuple[float, float]]:
        """Unit tangent of the dense path averaged over the next ~window_mm from s_mm."""
        if len(self.path_mm) < 2 or self.total_length_mm <= 1e-6:
            return None
        w = max(1.0, float(window_mm))
        s0 = max(0.0, min(self.total_length_mm, float(s_mm)))
        s1 = min(self.total_length_mm, s0 + w)
        if (s1 - s0) < 1e-3:
            s0 = max(0.0, s1 - w)
        p0 = self._sample_at_s(s0)
        p1 = self._sample_at_s(s1)
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        norm = math.hypot(dx, dy)
        if norm <= 1e-9:
            return None
        return (dx / norm, dy / norm)

    def is_straight_ahead(self, max_angle_deg: float = 20.0) -> bool:
        """True when path is straight (< max_angle_deg turn over lookahead_mm) with free LOS."""
        if (not self.has_path_los) or (not self._initialized):
            return False
        t0 = self.tangent_at(self.progress_s)
        t1 = self.tangent_at(min(self.total_length_mm, self.progress_s + self.lookahead_mm))
        if t0 is None or t1 is None:
            return False
        dot = max(-1.0, min(1.0, t0[0] * t1[0] + t0[1] * t1[1]))
        return math.degrees(math.acos(dot)) < float(max_angle_deg)

    def _sample_at_s(self, s_query: float) -> Tuple[float, float]:
        if len(self.path_mm) == 1 or s_query <= 0.0:
            return self.path_mm[0]
        if s_query >= self.total_length_mm:
            return self.path_mm[-1]
        for i in range(len(self.cum_s) - 1):
            s0, s1 = self.cum_s[i], self.cum_s[i + 1]
            if s0 <= s_query <= s1:
                ds = s1 - s0
                alpha = (s_query - s0) / ds if ds > 1e-9 else 0.0
                ax, ay = self.path_mm[i]
                bx, by = self.path_mm[i + 1]
                return (ax + alpha * (bx - ax), ay + alpha * (by - ay))
        return self.path_mm[-1]

    @staticmethod
    def _has_free_los_mm(
        ax: float,
        ay: float,
        bx: float,
        by: float,
        occupancy_grid: "object",
        board_width_mm: float,
    ) -> bool:
        """Check whether the straight segment (ax,ay)->(bx,by) avoids inflated obstacle cells.

        Starts checking slightly past the ball (skipping the ball's own cell if it touches a wall)
        so a ball resting against a wall is never trapped at zero lookahead.
        """
        g_h, g_w = occupancy_grid.shape  # type: ignore[attr-defined]
        mm_per_cell = board_width_mm / float(g_w)
        dist = math.hypot(bx - ax, by - ay)
        if dist <= 1e-6:
            return True
        steps = max(4, int(math.ceil(dist / (0.5 * mm_per_cell))))
        # Skip the first ~4 mm around the ball center in case the ball touches an inflated border cell
        start_i = min(steps, max(1, int(math.ceil(4.0 / (dist / steps)))))
        for i in range(start_i, steps + 1):
            t = i / float(steps)
            px = ax + t * (bx - ax)
            py = ay + t * (by - ay)
            ic = max(0, min(g_w - 1, int(round(px / mm_per_cell - 0.5))))
            ir = max(0, min(g_h - 1, int(round(py / mm_per_cell - 0.5))))
            if occupancy_grid[ir, ic] != 0:  # type: ignore[index]
                return False
        return True

    def update(
        self,
        x_mm: float,
        y_mm: float,
        occupancy_grid: Optional[object] = None,
        board_width_mm: float = 0.0,
    ) -> Optional[Tuple[float, float]]:
        if not self.path_mm:
            return None
        gx, gy = self.path_mm[-1]
        goal_dist = math.hypot(gx - x_mm, gy - y_mm)
        check_los = occupancy_grid is not None and board_width_mm > 0.0
        hold_radius = 35.0 if self.goal_reached else min(35.0, self.acceptance_radius_mm)
        goal_visible = (not check_los) or (
            (goal_dist <= hold_radius or len(self.path_mm) == 1)
            and self._has_free_los_mm(x_mm, y_mm, gx, gy, occupancy_grid, board_width_mm)
        )
        if len(self.path_mm) == 1:
            self._initialized = True
            self.cross_track_err_mm = goal_dist
            self.has_path_los = goal_visible
            self.goal_reached = goal_visible and goal_dist <= hold_radius
            self._active_target = (gx, gy)
            return self._active_target

        if self._initialized:
            s_min = max(0.0, self.progress_s - self.back_window_mm)
            s_max = min(self.total_length_mm, self.progress_s + self.fwd_window_mm)
        else:
            s_min = 0.0
            s_max = self.total_length_mm

        best_vis_dist = float("inf")
        best_vis_s = self.progress_s
        best_any_dist = float("inf")
        best_any_s = self.progress_s
        for i in range(len(self.path_mm) - 1):
            seg_s0 = self.cum_s[i]
            seg_s1 = self.cum_s[i + 1]
            if seg_s1 < s_min or seg_s0 > s_max:
                continue
            ax, ay = self.path_mm[i]
            bx, by = self.path_mm[i + 1]
            abx = bx - ax
            aby = by - ay
            denom = abx * abx + aby * aby
            if denom <= 1e-12:
                t = 0.0
                px, py = ax, ay
            else:
                t = max(0.0, min(1.0, ((x_mm - ax) * abx + (y_mm - ay) * aby) / denom))
                px = ax + t * abx
                py = ay + t * aby
            d = math.hypot(x_mm - px, y_mm - py)
            s_here = seg_s0 + t * (seg_s1 - seg_s0)
            if d < best_any_dist:
                best_any_dist = d
                best_any_s = s_here
            if (not check_los) or self._has_free_los_mm(x_mm, y_mm, px, py, occupancy_grid, board_width_mm):
                if d < best_vis_dist:
                    best_vis_dist = d
                    best_vis_s = s_here

        self._initialized = True
        if check_los and not math.isfinite(best_vis_dist):
            # Wall separates the ball from the active path window (e.g. dead-end pocket):
            # do NOT jump progress across walls; flag has_path_los=False so auto-replan rescues immediately.
            self.has_path_los = False
            self.cross_track_err_mm = best_any_dist if math.isfinite(best_any_dist) else 0.0
        else:
            self.has_path_los = True
            self.progress_s = best_vis_s if math.isfinite(best_vis_dist) else best_any_s
            self.cross_track_err_mm = best_vis_dist if math.isfinite(best_vis_dist) else (
                best_any_dist if math.isfinite(best_any_dist) else 0.0
            )

        self.goal_reached = self.has_path_los and goal_visible and goal_dist <= hold_radius

        s_target = self.total_length_mm if self.goal_reached else min(self.total_length_mm, self.progress_s + self.lookahead_mm)
        target = self._sample_at_s(s_target)

        # LOS-clamped lookahead: prevent carrot around a 90-deg corner from pulling the ball into the wall
        if (not self.goal_reached) and check_los:
            if not self._has_free_los_mm(x_mm, y_mm, target[0], target[1], occupancy_grid, board_width_mm):
                s_floor = min(self.total_length_mm, self.progress_s + 6.0)
                s_cand = s_target - 3.0
                found_vis_target = False
                while s_cand >= s_floor:
                    cand = self._sample_at_s(s_cand)
                    if self._has_free_los_mm(x_mm, y_mm, cand[0], cand[1], occupancy_grid, board_width_mm):
                        target = cand
                        found_vis_target = True
                        break
                    s_cand -= 3.0
                if not found_vis_target:
                    target = self._sample_at_s(s_floor)
                    if not self._has_free_los_mm(x_mm, y_mm, target[0], target[1], occupancy_grid, board_width_mm):
                        self.has_path_los = False

        self._active_target = target
        return self._active_target
