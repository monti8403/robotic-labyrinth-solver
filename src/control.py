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
    def __init__(self, kp: float, ki: float, kd: float, limit: float, integral_limit: float) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = abs(limit)
        self.integral_limit = abs(integral_limit)
        self.integral = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error_mm: float, vel_mm_s: float, dt_s: float) -> float:
        p_term = self.kp * error_mm
        d_term = -self.kd * vel_mm_s
        proposed_int = max(-self.integral_limit, min(self.integral_limit, self.integral + error_mm * dt_s))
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


class DecoupledDualPID:
    def __init__(self, cfg: ControlConfig) -> None:
        self.cfg = cfg
        self.pid_x = SingleAxisPID(cfg.kp, cfg.ki, cfg.kd, cfg.tilt_max_deg, cfg.integral_limit)
        self.pid_y = SingleAxisPID(cfg.kp, cfg.ki, cfg.kd, cfg.tilt_max_deg, cfg.integral_limit)

    def reset(self) -> None:
        self.pid_x.reset()
        self.pid_y.reset()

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
        lim = abs(self.cfg.tilt_max_deg)
        roll_deg = max(-lim, min(lim, roll_deg + self.cfg.roll_trim_deg))
        pitch_deg = max(-lim, min(lim, pitch_deg + self.cfg.pitch_trim_deg))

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
