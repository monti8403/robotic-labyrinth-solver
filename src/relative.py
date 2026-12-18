"""Auto-level and direction-field driving, shared by Studio and the simulator."""

import math

from .control import DecoupledDualPID, axes_to_tilt
from .level import CALIBRATION_GAIN, CALIBRATION_IMPACT_ACCEL, GRAVITY_GAIN, LevelEstimator
from .planner import DirectionField
from .vision import MazeMap

GOAL_RADIUS_MM = 14.0
ACQUIRE_TIMEOUT_S = 25.0
CALIBRATION_TIMEOUT_S = 60.0
CALIBRATION_AMPLITUDES_DEG = (1.0, 1.5, 2.0, 2.5)
CALIBRATION_STEP_S = 2.5
CALIBRATION_SD_DEG = 0.25
CALIBRATION_GAIN_RANGE = (80.0, 350.0)  # outside this the fit is not a rolling ball
BASE_MOVED_DEG = 1.0


class RelativeController:
    def __init__(self, pid: DecoupledDualPID) -> None:
        self.pid = pid
        self.cfg = pid.cfg
        self.estimator: LevelEstimator | None = None
        self.phase = "Idle"
        self.message = ""
        self.aim_xy: tuple[float, float] | None = None
        self.v_ref: float | None = None
        self.field: DirectionField | None = None
        self.calibration: tuple[tuple[float, float], tuple[float, float], tuple[float, float]] | None = None
        self.runs_used = 0
        self._pool: tuple[list, list] = ([], [])  # motion since the last calibration, per tilt axis
        self._calibrating = self._learning = False

    @property
    def active(self) -> bool:
        return self.phase in ("Level X", "Level Y", "To start", "To goal")

    def begin(self, t: float, pos: tuple, maze: MazeMap, board_mm: float, start: tuple, goal: tuple,
              last_sent: tuple | None = None, *, calibrate: bool = False, calibrated: bool = False) -> bool:
        """Auto-level then drive. `calibrate` only measures the level, `calibrated` drives with the measured one."""
        self.cancel("Idle")
        if calibrated and self.calibration is None:
            self.message = "Calibrate the level first"
            return False
        self._start_field = DirectionField(maze.occupancy_grid, maze.edt_mm_grid, start, board_mm)
        self._goal_field = DirectionField(maze.occupancy_grid, maze.edt_mm_grid, goal, board_mm)
        if self._start_field.aim(*pos) is None or self._goal_field.aim(*start) is None:
            self.message = "Place ball in free space and select a reachable start and goal"
            return False
        self._start_xy, self._goal_xy = start, goal
        self.field = self._start_field
        self.pid.reset(reset_backlash=False)
        self.pid.backlash_roll.reset(0.0)
        self.pid.backlash_pitch.reset(0.0)
        if last_sent is None:
            last_sent = self.pid.neutral_tilt()
        self._calibrating, self._learning = calibrate, calibrated
        self._previous_level = self.pid.relative_level
        if calibrated:
            self.pid.relative_level = self.calibration[0]
        self.estimator = (LevelEstimator(self.cfg, self.pid.neutral_tilt(), CALIBRATION_GAIN, CALIBRATION_IMPACT_ACCEL)
                          if calibrate or calibrated else LevelEstimator(self.cfg, self.pid.neutral_tilt()))
        self.estimator.sent(t, last_sent)
        self._next_fit, self._fits = t, [None, None]
        self._acquire_start = t
        self.acquire_time = None
        self.acquired_level = None
        self._rock_origin = pos
        self._rock_sign = 1
        self._rock_anchor = pos[0]
        self._rock_since = self._reversal_t = t
        self._rock_stalls = 0
        self.phase = "Level X"
        self.message = ""
        if calibrated:
            self.estimator.variance = [sd**2 for sd in self.calibration[1]]
            self.estimator.acquired = list(self.calibration[0])
            self.acquire_time, self.acquired_level = 0.0, self.calibration[0]
            self.phase = "To start"
        return True

    def cancel(self, phase: str = "Cancelled") -> None:
        if self._calibrating:  # interrupted: a partial level must not replace the previous one
            self.pid.relative_level = self._previous_level
            self._calibrating = False
        self.phase = phase
        self.message = ""
        self.aim_xy, self.v_ref = None, None
        self.pid.abort_unstick()
        if self.estimator is not None:
            self.estimator.interrupt()

    def _command(self, ux: float, uy: float) -> tuple[float, float]:
        r, p = axes_to_tilt(ux, uy, self.cfg.invert_x, self.cfg.invert_y, self.cfg.swap_xy)
        lr, lp = self.pid.neutral_tilt()
        # Compensate offsets in the level frame, so updating level cannot flip the backlash state.
        limit = min(6.0, abs(self.cfg.tilt_max_deg))
        return (max(-limit, min(limit, lr + self.pid.backlash_roll.apply(r))),
                max(-limit, min(limit, lp + self.pid.backlash_pitch.apply(p))))

    def _rock(self, t: float, pos: tuple, vel: tuple, axis: int) -> tuple[float, float]:
        assert self.field is not None
        step = self.field.cell_mm
        sign = self._rock_sign
        ahead = 0.0
        probe = list(pos)
        for i in range(1, math.ceil(38 / step) + 1):
            probe[axis] = pos[axis] + i * sign * step
            if not self.field.free(tuple(probe)) or abs(probe[axis] - self._rock_origin[axis]) > 38:
                break
            ahead = i * step
        speed = max(0.0, sign * vel[axis])
        stopping = 4 + speed * 0.20 + speed**2 / (2 * GRAVITY_GAIN * 3)
        if abs(pos[axis] - self._rock_anchor) >= 2.0:
            self._rock_anchor = pos[axis]
            self._rock_since = t
            self._rock_stalls = 0
        stalled = t - self._rock_since
        if t - self._reversal_t >= 0.30 and (ahead <= stopping or stalled >= 2.1):
            self._rock_sign = sign = -sign
            self._rock_stalls += stalled >= 2.1
            self._rock_anchor, self._rock_since, self._reversal_t = pos[axis], t, t
            stalled = 0.0
        base = 3
        if self._calibrating:  # several small tilts: they separate the ball's gain from the level
            base = CALIBRATION_AMPLITUDES_DEG[int((t - self._acquire_start) / CALIBRATION_STEP_S)
                                              % len(CALIBRATION_AMPLITUDES_DEG)]
        amplitude = sign * (base + min(2, int(stalled / 0.6)))
        cross = 1 - axis
        drift = pos[cross] - self._rock_origin[cross]
        predicted = drift + 0.20 * vel[cross]
        guard = 0.0
        # Contain residual transverse velocity while exciting the other axis.
        if abs(predicted) > 12:
            excess = predicted - math.copysign(12, predicted)
            guard = max(-3.0, min(3.0, -excess / (GRAVITY_GAIN * 0.20**2)))
        return self._command(amplitude if axis == 0 else guard, amplitude if axis == 1 else guard)

    def _calibrated_axes(self, t: float) -> list[bool]:
        if t >= self._next_fit:
            self._next_fit = t + 0.5
            self._fits = [self.estimator.fit(0), self.estimator.fit(1)]
        low, high = CALIBRATION_GAIN_RANGE
        return [f is not None and f[2] <= CALIBRATION_SD_DEG and low <= f[1] <= high for f in self._fits]

    def _learn_from_run(self) -> str:
        """Refit the saved level on all the motion since the calibration, including this completed run."""
        est, (saved, saved_sd, saved_gain) = self.estimator, self.calibration
        low, high = CALIBRATION_GAIN_RANGE
        for axis, name in enumerate(("roll", "pitch")):
            run = est.fit(axis)
            if run is not None and low <= run[1] <= high and abs(run[0] - saved[axis]) > BASE_MOVED_DEG + 2 * run[2]:
                return f"Goal reached, run not learned: {name} differs by {run[0] - saved[axis]:+.1f} deg. " \
                       "Base moved? Calibrate again"
        values = []
        for axis in (0, 1):
            fit = est.fit(axis, self._pool[axis])
            values.append(tuple(map(float, fit)) if fit is not None and low <= fit[1] <= high
                          else (saved[axis], saved_gain[axis], saved_sd[axis]))
            # ponytail: the pool grows by ~300 samples a run; cap it if sessions reach hundreds of runs.
            self._pool[axis].extend(est.samples[axis])
        level, gain, sd = zip(*values)
        self.calibration = level, sd, gain
        self.pid.relative_level = level
        self.runs_used += 1
        return ""

    def _pulse_direction(self, pos: tuple, tx: float, ty: float) -> tuple[float, float]:
        """Every amplitude ahead first, then also backwards and sideways, skipping walls."""
        extra = self.pid.unstick_failures - len(self.cfg.unstick_amplitudes_deg)
        if extra < 0:
            return tx, ty
        ways = [d for d in ((-tx, -ty), (-ty, tx), (ty, -tx))
                if self.field.free((pos[0] + 4 * d[0], pos[1] + 4 * d[1]))] + [(tx, ty)]
        return ways[extra % len(ways)]

    def step(self, t: float, raw_pos: tuple, pos: tuple, vel: tuple, dt: float,
             found: bool = True, safe: bool = True) -> tuple[float, float]:
        if not safe:
            self.cancel("Failsafe")
        if not self.active:
            return self.pid.neutral_tilt()
        assert self.field is not None and self.estimator is not None
        est = self.estimator
        est.observe(t, raw_pos, found, self.field.grid, self.field.cell_mm)
        if not found:
            self.pid.abort_unstick()
            self.aim_xy, self.v_ref = None, None
            return self.pid.neutral_tilt()
        if any(est.valid_s):
            self.pid.relative_level = tuple(est.level)

        if self.phase.startswith("Level"):
            axis = int(self.phase == "Level Y")
            done = self._calibrated_axes(t) if self._calibrating else [est.done(0), est.done(1)]
            timed_out = t - self._acquire_start >= (CALIBRATION_TIMEOUT_S if self._calibrating else ACQUIRE_TIMEOUT_S)
            if self._calibrating and (all(done) or timed_out):
                if all(done):
                    level, gain, sd = zip(*((float(a), float(b), float(c)) for a, b, c in self._fits))
                    self.calibration = level, sd, gain
                    self.acquire_time = t - self._acquire_start
                    self.acquired_level = self.pid.relative_level = level
                    self._calibrating = False
                    self._pool, self.runs_used = est.samples, 0
                    self.cancel("Level calibrated")
                else:
                    missing = " and ".join(name for name, ok in zip(("roll", "pitch"), done) if not ok)
                    self.cancel("Calibration failed")
                    self.message = f"Level not saved: {missing} not reliable. Move the ball to a wider area and retry"
                return self.pid.neutral_tilt()
            if all(done) or timed_out:
                self.acquire_time = t - self._acquire_start
                self.acquired_level = tuple(est.level)
                self.phase = "To start"
                if timed_out:
                    self.message = "Auto-level incomplete: still learning the level while driving"
            else:
                next_axis = 1 if done[est.axes.index(0)] else 0
                if self._rock_stalls >= 2:
                    # Stuck both ways: the other axis can free the ball, even if already measured.
                    next_axis, self._rock_stalls = 1 - axis, 0
                elif not done[est.axes.index(axis)]:
                    next_axis = axis
                if next_axis != axis:
                    self.phase = "Level Y" if next_axis else "Level X"
                    self._rock_sign = 1
                    self._rock_anchor, self._rock_since, self._reversal_t = pos[next_axis], t, t
                return self._rock(t, pos, vel, next_axis)

        est.track()
        if self.phase == "To start" and math.dist(raw_pos, self._start_xy) <= GOAL_RADIUS_MM:
            self.phase = "To goal"
            self.field = self._goal_field
            self.pid.abort_unstick()
        if self.phase == "To goal" and math.dist(raw_pos, self._goal_xy) <= GOAL_RADIUS_MM:
            self.cancel("Goal reached")
            if self._learning:
                self.message = self._learn_from_run()
            return self.pid.neutral_tilt()
        aim = self.field.aim(*pos)
        if aim is None:
            self.cancel("No route")
            self.message = "No reachable direction from the ball"
            return self.pid.neutral_tilt()
        self.aim_xy, _, turn = aim
        dx, dy = self.aim_xy[0] - pos[0], self.aim_xy[1] - pos[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            return self.pid.neutral_tilt()
        if self.cfg.relative_predict and self._learning:  # needs the calibrated level and gain
            vel = est.predict_velocity(t, vel, self.pid.neutral_tilt(), self.calibration[2])
        tx, ty = dx / distance, dy / distance
        along = vel[0] * tx + vel[1] * ty
        cross = -vel[0] * ty + vel[1] * tx
        target = self.cfg.relative_speed_mm_s
        braking = 0.0
        if turn is not None:
            corner = max(0.0, min(1.0, tx * turn[0] + ty * turn[1]))
            turn_speed = target * (0.25 + 0.75 * corner)
            usable = max(0.0, distance - 0.20 * max(target, along))
            target = min(target, math.sqrt(turn_speed**2 + 2 * GRAVITY_GAIN * usable))
            if target < self.cfg.relative_speed_mm_s:
                braking = 1.0
        self.v_ref = target
        push = max(-braking, 0.04 * (target - along))
        horizon = max(0.20, distance / max(target, along))
        drift = cross * horizon
        predicted = self.aim_xy[0] - ty * drift, self.aim_xy[1] + tx * drift
        sideways = 0.0
        if abs(drift) > 2.0 and not self.field.visible(pos, predicted):
            sideways = max(-2.0, min(2.0, -cross / (GRAVITY_GAIN * horizon)))
        failures = self.pid.unstick_failures
        if self.pid._update_unstick(pos, (tx, ty), dt):
            if self.pid.unstick_failures > failures:
                self.pid._unstick_tangent = self._pulse_direction(pos, tx, ty)
            tx, ty = self.pid._unstick_tangent
            push, sideways = self.pid.unstick_amp_deg, 0.0
        return self._command(push * tx - sideways * ty, push * ty + sideways * tx)
