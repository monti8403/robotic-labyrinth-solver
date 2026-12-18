"""Auto-level and direction-field driving, shared by Studio and the simulator."""

import math

from .control import DecoupledDualPID, axes_to_tilt
from .level import GRAVITY_GAIN, LevelEstimator
from .planner import DirectionField
from .vision import MazeMap

GOAL_RADIUS_MM = 14.0
ACQUIRE_TIMEOUT_S = 25.0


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

    @property
    def active(self) -> bool:
        return self.phase in ("Level X", "Level Y", "To start", "To goal")

    def begin(self, t: float, pos: tuple, maze: MazeMap, board_mm: float, start: tuple, goal: tuple,
              last_sent: tuple | None = None) -> bool:
        self.cancel("Idle")
        self._start_field = DirectionField(maze.occupancy_grid, maze.edt_mm_grid, start, board_mm)
        self._goal_field = DirectionField(maze.occupancy_grid, maze.edt_mm_grid, goal, board_mm)
        if (not self._start_field.free(start) or not self._goal_field.free(goal)
                or self._start_field.aim(*pos) is None or self._goal_field.aim(*start) is None):
            self.message = "Place ball in free space and select a reachable start and goal"
            return False
        self.field = self._start_field
        self.pid.reset(reset_backlash=False)
        self.pid.backlash_roll.reset(0.0)
        self.pid.backlash_pitch.reset(0.0)
        self.estimator = LevelEstimator(self.cfg, self.pid.neutral_tilt())
        self.estimator.sent(t, last_sent if last_sent is not None else self.pid.neutral_tilt())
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
        return True

    def cancel(self, phase: str = "Cancelled") -> None:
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
        amplitude = sign * (3 + min(2, int(stalled / 0.6)))
        cross = 1 - axis
        drift = pos[cross] - self._rock_origin[cross]
        predicted = drift + 0.20 * vel[cross]
        guard = 0.0
        # Contain residual transverse velocity while exciting the other axis.
        if abs(predicted) > 12:
            excess = predicted - math.copysign(12, predicted)
            guard = max(-3.0, min(3.0, -excess / (GRAVITY_GAIN * 0.20**2)))
        return self._command(amplitude if axis == 0 else guard, amplitude if axis == 1 else guard)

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
            done = [est.done(0), est.done(1)]
            timed_out = t - self._acquire_start >= ACQUIRE_TIMEOUT_S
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
        if self.phase == "To start" and math.dist(raw_pos, self.field.goal) <= GOAL_RADIUS_MM:
            self.phase = "To goal"
            self.field = self._goal_field
            self.pid.abort_unstick()
        if self.phase == "To goal" and math.dist(raw_pos, self.field.goal) <= GOAL_RADIUS_MM:
            self.cancel("Goal reached")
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
