"""Reproduce the paired maze benchmark or replay level estimation on archived runs."""

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import csv
from functools import lru_cache
import math
import os
from pathlib import Path
import statistics
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.config import SystemConfig
from src.control import CarrotTracker, DecoupledDualPID
from src.level import LevelEstimator, play_step
from src.planner import plan_centerline_astar
from src.relative import RelativeController
from src.vision import MazeMap, SteadyStateKalmanFilter

DATA = ROOT / "docs/bench_data"
MAPS = (("m4_193118_walls.png", 220.0), ("m4_walls_bin_20261213.png", 208.0))
DT = 1 / 60
SEND_S = 0.033
TIMEOUT = 120
RADIUS = 10.05
PLAY = (2.26, 2.99)
PRESET = ROOT / "config/phone_config.json"
NOMINAL = 0.5, 3.5  # breakaway tilt range per 10 mm cell
STICKY = 1.5, 4.5  # bench run 183307 stayed stuck at a 3.75 deg push
VARIANTS = (
    ("Current", None, 0.18, 1.0, NOMINAL), ("Relative 60", 60, 0.18, 1.0, NOMINAL),
    ("Relative 80", 80, 0.18, 1.0, NOMINAL), ("Relative 100", 100, 0.18, 1.0, NOMINAL),
    ("Relative 60 / delay 0.26", 60, 0.26, 1.0, NOMINAL),
    ("Relative 60 / delay 0.26 / play -25%", 60, 0.26, 0.75, NOMINAL),
    ("Relative 60 / delay 0.26 / play +25%", 60, 0.26, 1.25, NOMINAL),
    ("Current / sticky", None, 0.18, 1.0, STICKY), ("Relative 60 / sticky", 60, 0.18, 1.0, STICKY),
    ("Relative 60 / sticky / delay 0.26", 60, 0.26, 1.0, STICKY),
)


@lru_cache(maxsize=2)
def load_map(index):
    name, width = MAPS[index]
    walls = cv2.imread(str(DATA / name), cv2.IMREAD_GRAYSCALE)
    if walls is None:
        raise FileNotFoundError(DATA / name)
    walls = np.where(walls > 127, 255, 0).astype(np.uint8)
    walls[[0, -1], :] = walls[:, [0, -1]] = 255
    scale = width / walls.shape[1]
    dist = cv2.distanceTransform(255 - walls, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * scale
    radius = round(RADIUS / scale)
    inflated = cv2.dilate(walls, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1,) * 2))
    edt = cv2.distanceTransform(255 - inflated, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * scale
    size = 100, round(walls.shape[0] * 100 / walls.shape[1])
    grid = (cv2.resize(inflated, size, interpolation=cv2.INTER_AREA) > 127).astype(np.uint8)
    edt = cv2.resize(edt, size, interpolation=cv2.INTER_AREA)
    edt[grid != 0] = 0
    return MazeMap(walls, inflated, grid, edt, 0), dist, width, scale


class Ball:
    """Rolling disc with Coulomb friction and contact normals from the raw wall EDT."""

    def __init__(self, pos, dist, scale, cfg, seed, delay, play_scale, breakaway):
        rng = np.random.default_rng(seed)
        self.x, self.y = pos
        self.vx = self.vy = 0.0
        self.dist, self.scale = dist.tolist(), scale
        self.breakaway = rng.uniform(*breakaway, (math.ceil(dist.shape[0] * scale / 10),
                                                math.ceil(dist.shape[1] * scale / 10))).tolist()
        self.noise = rng.normal(0.0, 0.03, (TIMEOUT * 60 + 1, 2)).tolist()
        self.model = LevelEstimator(cfg, (0.0, 0.0))
        self.plate = cfg.roll_trim_deg, cfg.pitch_trim_deg
        self.level = tuple(rng.uniform(-1.5, 1.5, 2) + self.plate)
        self.delay = delay
        self.play = tuple(p * play_scale for p in PLAY)
        self.pending = deque()

    def send(self, t, cmd):
        self.plate = play_step(self.plate, tuple(round(max(-6, min(6, v)), 2) for v in cmd), self.play)
        self.pending.append((t + self.delay, self.plate))

    def clearance(self, x, y):
        # Bilinear interpolation of EDT and its derivative within the containing pixel.
        px, py = x / self.scale - 0.5, y / self.scale - 0.5
        c, r = math.floor(px), math.floor(py)
        u, v = px - c, py - r
        a, b = self.dist[r][c:c + 2]
        d, e = self.dist[r + 1][c:c + 2]
        top, bottom = a + u * (b - a), d + u * (e - d)
        nx, ny = (1 - v) * (b - a) + v * (e - d), bottom - top
        norm = math.hypot(nx, ny)
        return top + v * (bottom - top), nx / max(norm, 1e-12), ny / max(norm, 1e-12)

    def advance(self, t, tilt):
        if t <= 0:
            return
        ax = ay = 0.0
        for i, (axis, sign) in enumerate(zip(self.model.axes, self.model.signs)):
            a = 122.3 * sign * (tilt[i] - self.level[i])
            if axis == 0:
                ax = a
            else:
                ay = a
        clearance, nx, ny = self.clearance(self.x, self.y)
        normal = ax * nx + ay * ny
        if clearance <= RADIUS + 1e-6 and normal < 0 and self.vx * nx + self.vy * ny <= 1e-6:
            tangent = -ax * ny + ay * nx
            sliding = min(abs(tangent), -0.1 * normal)
            drag = math.copysign(sliding, -self.vx * ny + self.vy * nx or tangent)
            ax -= normal * nx - drag * ny
            ay -= normal * ny + drag * nx
        speed = math.hypot(self.vx, self.vy)
        force = math.hypot(ax, ay)
        if speed <= 1e-8 and force < 122.3 * self.breakaway[int(self.y / 10)][int(self.x / 10)]:
            return
        vx, vy = self.vx + t * ax, self.vy + t * ay
        speed = math.hypot(vx, vy)
        decay = max(0.0, 1.0 - t * 122.3 * 0.18 / max(speed, 1e-12))
        vx, vy = vx * decay, vy * decay
        x, y = self.x + t * vx, self.y + t * vy
        for _ in range(4):
            clearance, nx, ny = self.clearance(x, y)
            penetration = RADIUS - clearance
            if penetration <= 1e-6:
                break
            x, y = x + penetration * nx, y + penetration * ny
            impact = min(0.0, vx * nx + vy * ny)
            vx, vy = vx - 1.4 * impact * nx, vy - 1.4 * impact * ny
        self.x, self.y, self.vx, self.vy = x, y, vx, vy

    def tick(self, i, tilt):
        t = i * DT
        end = t + DT
        while self.pending and self.pending[0][0] <= end:
            when, new_tilt = self.pending.popleft()
            self.advance(max(0.0, when - t), tilt)
            t, tilt = max(t, when), new_tilt
        self.advance(max(0.0, end - t), tilt)
        return tilt


def cases(n):
    rng = np.random.default_rng(20261218)
    for index in range(len(MAPS)):
        maze, dist, width, scale = load_map(index)
        _, labels = cv2.connectedComponents((maze.occupancy_grid == 0).astype(np.uint8), connectivity=4)
        component = np.argmax(np.bincount(labels.ravel())[1:]) + 1
        r, c = np.where((labels == component) & (maze.edt_mm_grid >= 2.0))
        points = (np.column_stack((c, r)) + 0.5) * width / labels.shape[1]
        px = (points / scale).astype(int)
        points = points[dist[px[:, 1], px[:, 0]] >= RADIUS + 1.0]
        px = (points / scale).astype(int)
        centre = np.array([width, dist.shape[0] * scale]) / 2
        central = points[np.argmax(dist[px[:, 1], px[:, 0]] - 0.25 * np.linalg.norm(points - centre, axis=1))]
        for number in range(n):
            while True:
                start, goal = points[rng.choice(len(points), 2, replace=False)]
                if math.dist(start, goal) >= 55 and math.dist(central, start) >= 20:
                    break
            yield index, number + 1, tuple(map(float, central)), tuple(map(float, start)), tuple(map(float, goal)), int(rng.integers(2**32))


def run_case(job):
    (index, _, initial, start, goal, seed), (_, target, delay, play_scale, breakaway) = job
    cfg = SystemConfig.load(PRESET)
    maze, dist, width, scale = load_map(index)
    c, p = cfg.control, cfg.planner
    c.relative_mode = target is not None
    pid = DecoupledDualPID(c)
    ball = Ball(initial, dist, scale, c, seed, delay, play_scale, breakaway)
    tilt = pid.neutral_tilt()
    lpf = SteadyStateKalmanFilter(cfg.filter.kalman_sigma_r_mm, cfg.filter.kalman_sigma_a_mm_s2)
    rel = RelativeController(pid) if c.relative_mode else None
    tracker = CarrotTracker(p.lookahead_mm, p.acceptance_radius_mm)
    stage = start
    off_since = last_replan_pos = None
    last_replan = -math.inf

    def plan(pos):
        result = plan_centerline_astar(maze.occupancy_grid, maze.edt_mm_grid, pos, stage, width,
                                      p.edt_weight, p.los_min_clearance_mm)
        tracker.set_path(result.path_mm)

    if rel:
        c.relative_speed_mm_s = target
        assert rel.begin(0, initial, maze, width, start, goal)
    else:
        plan(initial)
    arrival = None
    still = peak = 0
    status = "Timeout"
    dispatch = 0
    for i in range(TIMEOUT * 60):
        t = i * DT
        nx, ny = ball.noise[i]
        raw = ball.x + nx, ball.y + ny
        fx, fy, vx, vy = lpf.update(*raw, DT)
        speed = math.hypot(ball.vx, ball.vy)
        still += int(speed < 5)
        peak = max(peak, speed)
        if rel:
            cmd = rel.step(t, raw, raw, (vx, vy), DT)
            if rel.phase == "Goal reached":
                arrival = t
            if not rel.active:
                status = rel.phase
        else:
            if math.dist(raw, stage) <= p.acceptance_radius_mm:
                if stage == goal:
                    arrival, status = t, "Goal reached"
                else:
                    stage = goal
                    plan((fx, fy))
                    off_since = last_replan_pos = None
            if tracker._initialized:
                seg = tracker.cross_track_err_mm
                if seg > 25 or not tracker.has_path_los:
                    off_since = t if off_since is None else off_since
                else:
                    off_since = last_replan_pos = None
                duplicate = last_replan_pos is not None and math.dist((fx, fy), last_replan_pos) < 15 and seg <= 25
                if off_since is not None and t - off_since >= 1.2 and t - last_replan >= 2.5 and not duplicate:
                    last_replan, last_replan_pos, off_since = t, (fx, fy), None
                    pid.abort_unstick()
                    if seg > 25:
                        pid.reset(reset_backlash=False)
                    plan((fx, fy))
            aim = tracker.update(fx, fy, maze.occupancy_grid, width) if tracker.active_target is not None else None
            cmd = pid.neutral_tilt()
            if aim is not None:
                out = pid.update(aim, (fx, fy), (vx, vy), DT, tracker.tangent_at(tracker.progress_s),
                                 tracker.remaining_length_mm, tracker.is_straight_ahead(20),
                                 tracker.has_path_los, not tracker.goal_reached)
                cmd = out.roll_deg, out.pitch_deg
                if out.unstick_cancelled:
                    cmd = pid.neutral_tilt()
        # A dispatch between camera frames holds the command from the latest frame.
        if dispatch * SEND_S < t + DT - 1e-10:
            sent_t = dispatch * SEND_S
            dispatch += 1
            ball.send(sent_t, cmd)
            if rel and rel.active:
                rel.estimator.sent(sent_t, tuple(round(v, 2) for v in cmd))
        if arrival is not None or (rel and not rel.active):
            break
        tilt = ball.tick(i, tilt)
    acq = rel.acquire_time if rel else None
    error = math.dist(rel.acquired_level, ball.level) if rel and rel.acquired_level is not None else None
    return arrival, acq, error, 100 * still / (i + 1), peak, status


def replay():
    maze, _, width, _ = load_map(0)
    cell_mm = width / maze.occupancy_grid.shape[1]
    cfg = SystemConfig.load(PRESET).control
    for run in ("20261213_182041", "20261218_171231", "20261218_181112"):
        est = LevelEstimator(cfg, (0.0, 0.0))
        with (DATA / f"closedloop_enrico_{run}.csv").open(newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                t = float(row["t_s"])
                est.observe(t, (float(row["x_raw_mm"]), float(row["y_raw_mm"])), row["ball_found"] == "1",
                            maze.occupancy_grid, cell_mm)
                if row.get("cmd_sent", "1") == "1":
                    est.sent(t, (float(row["roll_cmd_deg"]), float(row["pitch_cmd_deg"])))
        print(run, "level", tuple(round(float(v), 3) for v in est.level), "SD", tuple(round(v, 3) for v in est.sd),
              "valid motion (s)", tuple(round(v, 2) for v in est.valid_s))


def report(routes, results, csv_path):
    if csv_path:
        jobs = [(case, variant) for variant in VARIANTS for case in routes]
        with csv_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("variant", "map", "case", "seed", "placement", "start", "goal",
                             "arrival_s", "auto_level_s", "level_error_deg_l2", "still_pct", "peak_mm_s", "status"))
            for ((m, n, pos, start, goal, seed), variant), row in zip(jobs, results):
                writer.writerow((variant[0], MAPS[m][0], n, seed, pos, start, goal, *row))

    def median(values):
        data = [v for v in values if v is not None]
        return f"{statistics.median(data):.2f}" if data else "-"

    n = len(routes)
    print("| Variant | Arrivals | Median total s | Median drive s | Median auto-level s | Mean still % | Median level error deg | Peak mm/s |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|")
    for i, (name, *_rest) in enumerate(VARIANTS):
        block = results[i * n:(i + 1) * n]
        if _rest[0] is None:
            baseline = block
        arrival, acq, err, still, peak, status = zip(*block)
        drive = [total - (leveling or 0) for total, leveling in zip(arrival, acq) if total is not None]
        print(f"| {name} | {sum(t is not None for t in arrival)}/{n} | {median(arrival)} | {median(drive)} | {median(acq)} | "
              f"{statistics.mean(still):.2f} | {median(err)} | {max(peak):.2f} |", flush=True)
        if _rest[0] is not None:
            losses = [f"{case[0] + 1}:{case[1]} ({'no arrival' if new is None else f'+{new - old[0]:.1f}s'})"
                      for case, new, old in zip(routes, arrival, baseline)
                      if old[0] is not None and (new is None or new > old[0])]
            print(f"  {name} losses against the same-friction Current: {', '.join(losses) or 'none'}")
            print(f"  End states: {dict((s, status.count(s)) for s in sorted(set(status)))}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", action="store_true")
    parser.add_argument("--per-map", type=int, default=20)
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    if args.replay:
        replay()
        return
    if args.per_map < 1:
        parser.error("--per-map must be positive")
    routes = list(cases(args.per_map))
    jobs = [(case, variant) for variant in VARIANTS for case in routes]
    with ProcessPoolExecutor(max(1, min(8, (os.cpu_count() or 2) - 2))) as pool:
        results = list(pool.map(run_case, jobs))
    report(routes, results, args.csv)


if __name__ == "__main__":
    main()
