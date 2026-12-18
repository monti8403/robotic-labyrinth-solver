"""Level estimation from the delayed plate command and the ball's raw motion."""

from collections import deque
import math

import numpy as np

from .config import ControlConfig
from .control import axes_to_tilt
from .planner import _nearest_free_cell

GRAVITY_GAIN = 122.3
ROLLING_FRICTION = 0.18
FIT_WINDOW_S = 0.22
FIT_STEP_S = 0.05
IMPACT_GUARD_S = 0.10
IMPACT_ACCEL = GRAVITY_GAIN * (6 + 1.5)
# Calibration: bench runs of 2026-12-18 show the real gain nearer 175, and strong pushes above IMPACT_ACCEL.
CALIBRATION_GAIN = 175.0
CALIBRATION_IMPACT_ACCEL = 1700.0
WALL_WEIGHT = 0.25  # rolling along a wall: informative but noisier on the bench


def play_step(previous, command, width):
    return tuple(max(u - b / 2, min(u + b / 2, y)) for y, u, b in zip(previous, command, width))


class LevelEstimator:
    def __init__(self, cfg: ControlConfig, prior: tuple[float, float], gain: float = GRAVITY_GAIN,
                 impact_accel: float = IMPACT_ACCEL) -> None:
        self.cfg = cfg
        self.gain, self.impact_accel = gain, impact_accel
        self.samples: tuple[list, list] = ([], [])  # (plate, acceleration, direction, weight) per tilt axis
        x = axes_to_tilt(1, 0, cfg.invert_x, cfg.invert_y, cfg.swap_xy)
        y = axes_to_tilt(0, 1, cfg.invert_x, cfg.invert_y, cfg.swap_xy)
        self.axes = tuple(0 if sign else 1 for sign in x)
        self.signs = tuple(sx or sy for sx, sy in zip(x, y))
        self.level = list(prior)
        self.variance = [1.5**2] * 2
        self.valid_s = [0.0, 0.0]
        self.acquired: list[float | None] = [None, None]
        self._positions = deque()
        self._commands = deque()
        self._pending = deque()
        self._last_fit = -math.inf
        self._last_impact = -math.inf

    @property
    def sd(self) -> tuple[float, float]:
        return math.sqrt(self.variance[0]), math.sqrt(self.variance[1])

    def sent(self, t: float, command: tuple[float, float]) -> None:
        plate = play_step(self._commands[-1][1], command, self.cfg.relative_play_deg) if self._commands else command
        self._commands.append((t, plate))

    def predict_velocity(self, t: float, vel: tuple, level: tuple, gain: tuple) -> tuple[float, float]:
        """Add the acceleration of the commands sent in the last delay, not yet visible in `vel`."""
        out = [float(vel[0]), float(vel[1])]
        since = t - self.cfg.relative_delay_s
        ends = [when for when, _ in self._commands][1:] + [t]
        for (start, plate), end in zip(self._commands, ends):
            span = min(end, t) - max(start, since)
            if span > 0:
                for i, (axis, sign) in enumerate(zip(self.axes, self.signs)):
                    out[axis] += gain[i] * sign * (plate[i] - level[i]) * span
        return out[0], out[1]

    def interrupt(self) -> None:
        self._positions.clear()
        self._pending.clear()
        self._last_fit = -math.inf

    def observe(self, t, pos, found, grid=None, cell_mm=1.0) -> None:
        # A long inter-frame interval also signals a gap in the captured positions.
        if not found or (self._positions and not 0 < t - self._positions[-1][0] <= 0.075):
            self.interrupt()
        # Retain the last dispatch at or before the fit centre minus the delay.
        while len(self._commands) > 1 and self._commands[1][0] <= t - self.cfg.relative_delay_s - FIT_WINDOW_S:
            self._commands.popleft()
        if not found:
            return
        clear = [1.0, 1.0]  # weight of each axis, 0 where a wall blocks it
        if grid is not None:
            c, r = (int(math.floor(p / cell_mm)) for p in pos)
            h, w = grid.shape
            if not (0 < r < h - 1 and 0 < c < w - 1):
                clear = [0.0, 0.0]
            elif grid[r, c]:
                # Touching a wall: only the axis along it still moves freely.
                cell = _nearest_free_cell(grid, r, c, max_radius=4)
                clear = [WALL_WEIGHT * (cell is not None and cell[1] == c),
                         WALL_WEIGHT * (cell is not None and cell[0] == r)]
            else:
                clear = [1.0 * (not (grid[r, c - 1] or grid[r, c + 1])),
                         1.0 * (not (grid[r - 1, c] or grid[r + 1, c]))]
        self._positions.append((t, pos, clear))
        while len(self._positions) > 1 and self._positions[1][0] <= t - FIT_WINDOW_S + 1e-9:
            self._positions.popleft()
        span = t - self._positions[0][0]
        if span < FIT_WINDOW_S - 1e-9 or len(self._positions) < 5 or t - self._last_fit < FIT_STEP_S - 1e-9:
            return
        dt = min(0.075, t - self._last_fit) if math.isfinite(self._last_fit) else FIT_STEP_S
        self._last_fit = t
        centre = t - span / 2
        times = np.fromiter((p[0] - centre for p in self._positions), float)
        basis = np.column_stack((np.ones_like(times), times, times**2 / 2))
        _, velocity, accel = np.linalg.lstsq(basis, [p[1] for p in self._positions], rcond=None)[0]
        if math.hypot(*accel) > self.impact_accel:
            self._last_impact = centre
            self._pending.clear()
            return
        plate = next((p for when, p in reversed(self._commands) if when <= centre - self.cfg.relative_delay_s), None)
        if plate is not None and centre - self._last_impact > IMPACT_GUARD_S:
            samples = [
                (plate[i] - sign * (accel[axis] + self.gain * ROLLING_FRICTION
                                    * math.copysign(1, velocity[axis])) / self.gain,
                 (plate[i], sign * accel[axis], sign * math.copysign(1, velocity[axis])))
                if abs(velocity[axis]) >= 15 and all(p[2][axis] for p in self._positions) else None
                for i, (axis, sign) in enumerate(zip(self.axes, self.signs))
            ]
            weights = [min(p[2][axis] for p in self._positions) for axis in self.axes]
            self._pending.append((centre, dt, samples, weights))
        while self._pending and centre - self._pending[0][0] >= IMPACT_GUARD_S - 1e-9:
            _, elapsed, samples, weights = self._pending.popleft()
            for i, (sample, weight) in enumerate(zip(samples, weights)):
                if sample is not None:
                    self._accept(i, sample[0], elapsed * weight)
                    self.samples[i].append((*sample[1], weight))

    def _accept(self, axis: int, sample: float, dt: float) -> None:
        self.valid_s[axis] += dt
        # Overlapping fits contribute only their fraction of one independent window.
        noise = 0.65**2 * FIT_WINDOW_S / dt
        variance = self.variance[axis]
        anchor = self.acquired[axis]
        if anchor is not None:
            variance += 0.05**2 * dt
        gain = variance / (variance + noise)
        innovation = sample - self.level[axis]
        residual = max(-2.0, min(2.0, innovation))
        delta = gain * residual
        if anchor is not None:
            rate = self.cfg.relative_track_deg_s * dt
            delta = max(-rate, min(rate, delta))
        value = self.level[axis] + delta
        if anchor is not None:
            value = max(anchor - 1.5, min(anchor + 1.5, value))
        self.level[axis] = value
        # A heavily clipped innovation carries correspondingly less information.
        weight = min(1.0, 2.0 / max(1e-12, abs(innovation)))
        self.variance[axis] = (1 - gain * weight) * variance

    def done(self, axis: int) -> bool:
        return self.variance[axis] <= 0.2**2 and self.valid_s[axis] >= 2.5

    def fit(self, axis: int, earlier: list = ()) -> tuple[float, float, float] | None:
        """Level, gain and level SD from acceleration = gain * (plate - level) - friction * direction."""
        samples = [*earlier, *self.samples[axis]]
        if len(samples) < 40:  # 2 s of usable motion
            return None
        plate, accel, direction, weight = np.array(samples).T
        model = np.column_stack((plate, -np.ones_like(plate), -direction))
        w = weight
        for _ in range(12):  # Huber weights: undetected wall contacts must not pull the level
            root = np.sqrt(w)
            coef = np.linalg.lstsq(model * root[:, None], accel * root, rcond=None)[0]
            error = np.abs(accel - model @ coef)
            scale = 1.48 * np.median(error) + 1e-9
            w = weight / np.maximum(1.0, error / (1.3 * scale))
        gain, offset, _ = coef
        if gain <= 0:
            return None
        # Samples are FIT_STEP_S apart but each spans FIT_WINDOW_S: scale the covariance accordingly.
        covariance = np.linalg.pinv((model * w[:, None]).T @ model) * scale**2 * FIT_WINDOW_S / FIT_STEP_S
        gradient = np.array([-offset / gain**2, 1 / gain, 0.0])
        return offset / gain, gain, math.sqrt(gradient @ covariance @ gradient)

    def track(self) -> None:
        """Slow down each axis once it has converged. The other one keeps acquiring."""
        for axis in (0, 1):
            if self.acquired[axis] is None and self.done(axis):
                self.acquired[axis] = self.level[axis]
