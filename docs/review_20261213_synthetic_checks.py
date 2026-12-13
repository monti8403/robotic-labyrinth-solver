"""Synthetic checks used in docs/review_vision_maze_20261213.md (no hardware, no camera).

Run from the repo root:  python docs/review_20261213_synthetic_checks.py
Uses the real VisionPipeline, planner and config/system_config.json.
"""

import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from src.config import SystemConfig  # noqa: E402
from src.planner import plan_centerline_astar  # noqa: E402
from src.vision import VisionPipeline  # noqa: E402

cfg = SystemConfig.load(ROOT / "config" / "system_config.json")
ppm = cfg.board.px_per_mm
W, H = cfg.board.rectified_w_px, cfg.board.rectified_h_px
BALL_R_MM = 20.1 / 2
WALL_BGR, BALL_BGR, FLOOR_BGR = (25, 25, 25), (95, 40, 12), (225, 225, 225)


def rect(img, x0, y0, x1, y1):
    cv2.rectangle(img, (int(x0 * ppm), int(y0 * ppm)), (int(x1 * ppm), int(y1 * ppm)), WALL_BGR, -1)


def ball_scene(ball_mm):
    img = np.full((H, W, 3), FLOOR_BGR, np.uint8)
    for x in (60, 110, 160):
        rect(img, x, 20, x + 3, 150)
    rect(img, 20, 150, 190, 153)
    cv2.circle(img, (int(ball_mm[0] * ppm), int(ball_mm[1] * ppm)), int(round(BALL_R_MM * ppm)), BALL_BGR, -1)
    return img


def check_ball(vision, label):
    print(f"--- 2.1 ball detection, {label}")
    for name, pos in (("free, 25 mm from walls", (85, 80)), ("touching a wall", (60 - BALL_R_MM, 80))):
        det, _ = vision.detect_ball(ball_scene(pos))
        err = np.hypot(det.x_mm - pos[0], det.y_mm - pos[1]) if det.found else float("nan")
        print(f"{name:24s} found={det.found!s:5s} err={err:.1f} mm circularity={det.circularity:.2f}")


def check_plan(vision):
    print("--- 2.2 serpentine maze")
    img = np.full((H, W, 3), FLOOR_BGR, np.uint8)
    for r in ((0, 0, 208, 4), (0, 193, 208, 197), (0, 0, 4, 197), (204, 0, 208, 197),
              (50, 4, 53, 150), (100, 47, 103, 193), (150, 4, 153, 150)):
        rect(img, *r)
    m = vision.segment_maze(img, mask_out_ball=False)
    t0 = time.perf_counter()
    res = plan_centerline_astar(m.occupancy_grid, m.edt_mm_grid, (25, 25), (180, 180), cfg.board.width_mm,
                                cfg.planner.edt_weight, cfg.planner.los_min_clearance_mm)
    print(f"success={res.success} time={1000 * (time.perf_counter() - t0):.0f} ms expanded={res.expanded_nodes} "
          f"cells={len(res.path_cells)} waypoints={len(res.waypoints_mm)}")
    w = res.waypoints_mm
    print("segment lengths [mm]:", [round(float(np.hypot(w[i + 1][0] - w[i][0], w[i + 1][1] - w[i][1]))) for i in range(len(w) - 1)])
    edt = cv2.distanceTransform(cv2.bitwise_not(m.walls_bin_px), cv2.DIST_L2, 5) * cfg.board.mm_per_px
    cell = cfg.board.width_mm / m.occupancy_grid.shape[1]
    d = [edt[int((r + .5) * cell * ppm), int((c + .5) * cell * ppm)] for r, c in res.path_cells]
    print(f"distance from wall faces along the path: min {min(d):.1f} mm, median {np.median(d):.1f} mm")


if __name__ == "__main__":
    cfg.maze.ball_radius_mm = BALL_R_MM
    v = VisionPipeline(cfg)
    check_ball(v, "current ball_hsv")
    b = cfg.ball_hsv
    b.h_low, b.h_high, b.s_low, b.s_high, b.v_low, b.v_high = 100, 130, 120, 255, 40, 255
    check_ball(v, "blue-only window H 100-130, S>=120, V>=40")
    check_plan(v)
