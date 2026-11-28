"""Offline unit tests verifying IK, homography, Otsu maze segmentation,
100x100 EDT-weighted A*, 1st-order LPF, and dual-axis PID with zero hardware.

Usage:
    python tools/run_unit_tests.py
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.actuator import closed_form_ik_deg
from src.config import SystemConfig
from src.control import DecoupledDualPID, WaypointManager
from src.planner import plan_centerline_astar
from src.vision import FirstOrderLowPassFilter, VisionPipeline


def test_closed_form_ik() -> None:
    # Exact reference table from firmware/enrico_esp32_e0r0/Labirinto_ESP32.ino
    ref_table = [
        (0.0, 0.0, True, 0.0000, 0.0000),
        (6.0, 0.0, True, -0.1935, 31.1851),
        (0.0, 6.0, True, -30.6623, -0.0448),
        (6.0, 6.0, True, -30.8720, 31.3394),
        (-6.0, -6.0, True, 30.6340, -31.4897),
        (20.0, 0.0, False, 0.0, 0.0),
    ]
    for roll, pitch, reachable, exp0, exp1 in ref_table:
        res = closed_form_ik_deg(roll, pitch)
        if not reachable:
            assert res is None, f"Expected unreachable for ({roll}, {pitch})"
        else:
            assert res is not None, f"Expected reachable for ({roll}, {pitch})"
            assert abs(res[0] - exp0) < 0.01 and abs(res[1] - exp1) < 0.01, (
                f"IK mismatch at ({roll}, {pitch}): got {res}, expected ({exp0}, {exp1})"
            )
    print("[PASS] Closed-form IK matches Enrico Labirinto_ESP32.ino within 0.01 deg")


def test_synthetic_vision_and_planner() -> None:
    cfg = SystemConfig()
    vision = VisionPipeline(cfg)

    # Build a synthetic 500x500 canonical board (light beige floor, matte black walls, blue corners, red ball)
    sz = cfg.board.rectified_px
    board = np.full((sz, sz, 3), (170, 200, 220), dtype=np.uint8)  # BGR beige

    # Outer walls + 2 internal baffles (matte black)
    cv2.rectangle(board, (0, 0), (sz - 1, sz - 1), (20, 20, 20), 14)
    cv2.rectangle(board, (160, 10), (175, 340), (20, 20, 20), -1)
    cv2.rectangle(board, (320, 160), (335, 490), (20, 20, 20), -1)

    # 4 bright blue corner markers (inset 20 px from outer border)
    marker_centers_canon = np.array([[20, 20], [480, 20], [480, 480], [20, 480]], dtype=np.float32)
    for cx, cy in marker_centers_canon.astype(int):
        cv2.rectangle(board, (cx - 12, cy - 12), (cx + 12, cy + 12), (240, 60, 20), -1)  # BGR bright blue

    # Bright red matte ball at (80, 80) px -> (32 mm, 32 mm)
    cv2.circle(board, (80, 80), 18, (25, 25, 235), -1)  # BGR bright red

    # Warp onto a simulated tilted 720p camera frame
    cam_corners = np.array([[240, 110], [1020, 95], [1110, 640], [170, 615]], dtype=np.float32)
    H_sim = cv2.getPerspectiveTransform(marker_centers_canon, cam_corners)
    cam_frame = cv2.warpPerspective(board, H_sim, (1280, 720), borderValue=(110, 110, 110))

    # 1) Automatic 4-marker detection & rectification
    det_corners, _ = vision.detect_colored_markers(cam_frame)
    assert det_corners is not None, "Failed to detect 4 blue corner markers"
    corner_err = float(np.max(np.linalg.norm(det_corners - cam_corners, axis=1)))
    assert corner_err < 1.5, f"Corner localization error too high: {corner_err:.2f} px"

    vision.compute_homography(det_corners)
    rect = vision.rectify(cam_frame)

    # 2) Otsu maze segmentation + full-res inflation + 100x100 EDT
    maze = vision.segment_maze(rect, mask_out_ball=True)
    assert maze.occupancy_grid.shape == (100, 100)
    assert np.any(maze.occupancy_grid == 1) and np.any(maze.occupancy_grid == 0)

    # 3) Ball detection
    ball, _ = vision.detect_ball(rect)
    assert ball.found, "Failed to detect red ball in rectified frame"

    # 4) Cost-weighted A* centerline planning (100x100)
    t0 = time.perf_counter()
    plan = plan_centerline_astar(
        maze.occupancy_grid,
        maze.edt_mm_grid,
        start_mm=(ball.x_mm, ball.y_mm),
        goal_mm=(175.0, 175.0),
        board_mm=cfg.board.board_mm,
        edt_weight=cfg.planner.edt_weight,
        los_min_clearance_mm=cfg.planner.los_min_clearance_mm,
    )
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert plan.success, "A* failed to find a collision-free path on synthetic maze"
    for r, c in plan.path_cells:
        assert maze.occupancy_grid[r, c] == 0, "A* path intersected an inflated obstacle!"
    print(
        f"[PASS] Synthetic CV+A*: corner_err={corner_err:.2f}px, Otsu={maze.otsu_threshold:.1f}, "
        f"ball=({ball.x_mm:.1f},{ball.y_mm:.1f})mm, A*={dt_ms:.2f}ms ({len(plan.waypoints_mm)} wps)"
    )


def test_lpf_and_pid() -> None:
    cfg = SystemConfig()
    lpf = FirstOrderLowPassFilter(cutoff_hz=4.5)
    pid = DecoupledDualPID(cfg.control)
    wm = WaypointManager(acceptance_radius_mm=8.0)
    wm.set_waypoints([(0.0, 0.0), (50.0, 0.0), (100.0, 50.0)])

    # Simulate solid sphere rolling on 2-DOF plate: acc = (5/7)*g*sin(theta) - b*v
    x, y, vx, vy = 0.0, 0.0, 0.0, 0.0
    dt = 1.0 / 30.0
    for _ in range(300):
        fx, fy, fvx, fvy = lpf.update(x, y, dt)
        wp = wm.update(fx, fy)
        assert wp is not None
        out = pid.update(wp, (fx, fy), (fvx, fvy), dt)
        assert abs(out.roll_deg) <= cfg.control.tilt_max_deg + 1e-9
        assert abs(out.pitch_deg) <= cfg.control.tilt_max_deg + 1e-9
        ax = (5.0 / 7.0) * 9810.0 * math.sin(math.radians(out.ux_deg)) - 3.0 * vx
        ay = (5.0 / 7.0) * 9810.0 * math.sin(math.radians(out.uy_deg)) - 3.0 * vy
        vx += ax * dt
        vy += ay * dt
        x += vx * dt
        y += vy * dt

    assert wm.goal_reached, f"Closed-loop simulation did not reach goal (ended at {x:.1f}, {y:.1f})"
    print(f"[PASS] Closed-loop LPF + Dual PID simulation reached goal ({x:.1f}, {y:.1f}) mm")


if __name__ == "__main__":
    test_closed_form_ik()
    test_synthetic_vision_and_planner()
    test_lpf_and_pid()
    print("\nALL UNIT TESTS PASSED.")
