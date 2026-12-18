"""Offline unit tests verifying IK, homography, Otsu maze segmentation,
100x100 EDT-weighted A*, 1st-order LPF, and dual-axis PID with zero hardware.

Usage:
    python tools/run_unit_tests.py
"""

from __future__ import annotations

import csv
import importlib.util
import json
import math
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch
from collections import deque
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.actuator import MockActuator, closed_form_ik_deg
from src.config import CameraConfig, SystemConfig
from src.control import BacklashCompensator, CarrotTracker, DecoupledDualPID, WaypointManager
from src.logger import CSV_COLUMNS, RunLogger
from src.level import GRAVITY_GAIN, LevelEstimator, ROLLING_FRICTION, play_step
from src.planner import DirectionField, plan_centerline_astar, point_to_segment_dist_mm
from src.relative import RelativeController
from src.ui_calibration import count_marker_candidates
from src.ui_tk import ThreadedCamera, compute_letterbox, configure_notebook_style, map_canvas_to_image_xy
from src.vision import (
    BallDetection,
    BallJumpGate,
    FirstOrderLowPassFilter,
    MazeMap,
    SteadyStateKalmanFilter,
    VisionPipeline,
    save_image_unicode,
    step_ball_filter,
)
from tools.level_platform import infer_axis_signs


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


def test_paper_maze_red_cyan_black_and_trim() -> None:
    # 1) Backward-compatible legacy JSON loading + current config/system_config.json loading
    cfg = SystemConfig.load(ROOT / "config" / "system_config.json")
    assert cfg.maze.wall_mode in ("hsv", "otsu", "adaptive", "manual_thresh")
    cfg.maze.wall_mode = "hsv"
    with tempfile.TemporaryDirectory() as tmp:
        legacy_path = Path(tmp) / "legacy.json"
        legacy_path.write_text(
            json.dumps({"maze": {"wall_mode": "otsu"}, "control": {"kp": 0.2}}),
            encoding="utf-8",
        )
        legacy_cfg = SystemConfig.load(legacy_path)
        assert legacy_cfg.maze.wall_mode == "otsu"
        assert legacy_cfg.control.roll_trim_deg == 0.0

    # 2) Paper maze synthetic scene: white paper, 4 red markers, cyan walls, black 14 mm ball (208x197 mm)
    cfg.board.board_width_mm = 208.0
    cfg.board.board_height_mm = 197.0
    cfg.maze.close_outer_border = False
    cfg.ball_hsv.h_low, cfg.ball_hsv.h_high = 0, 180
    cfg.ball_hsv.s_low, cfg.ball_hsv.s_high = 0, 232
    cfg.ball_hsv.v_low, cfg.ball_hsv.v_high = 0, 66
    cfg.ball_hsv.min_area_px = 150
    cfg.ball_hsv.min_circularity = 0.5
    assert cfg.board.width_mm == 208.0 and cfg.board.height_mm == 197.0
    assert cfg.board.rectified_w_px == 500 and cfg.board.rectified_h_px == 474
    vision = VisionPipeline(cfg)
    sz_w = cfg.board.rectified_w_px
    sz_h = cfg.board.rectified_h_px
    board = np.full((sz_h, sz_w, 3), (245, 245, 245), dtype=np.uint8)

    # Outer cyan border + 2 internal cyan highlighter baffles
    cyan_bgr = (235, 220, 30)
    cv2.rectangle(board, (0, 0), (sz_w - 1, sz_h - 1), cyan_bgr, 14)
    cv2.rectangle(board, (160, 10), (176, 320), cyan_bgr, -1)
    cv2.rectangle(board, (320, 150), (336, sz_h - 10), cyan_bgr, -1)

    # 4 hand-drawn-style red corner markers
    marker_centers_canon = np.array([[20, 20], [sz_w - 20, 20], [sz_w - 20, sz_h - 20], [20, sz_h - 20]], dtype=np.float32)
    for cx, cy in marker_centers_canon.astype(int):
        cv2.rectangle(board, (cx - 12, cy - 12), (cx + 12, cy + 12), (25, 25, 230), -1)

    # Black 14 mm ball (R = 7 mm -> ~17 px) at (80, 80) px
    cv2.circle(board, (80, 80), 17, (18, 18, 18), -1)

    cam_corners = np.array([[250, 100], [1030, 90], [1100, 645], [165, 620]], dtype=np.float32)
    H_sim = cv2.getPerspectiveTransform(marker_centers_canon, cam_corners)
    cam_frame = cv2.warpPerspective(board, H_sim, (1280, 720), borderValue=(180, 180, 180))

    det_corners, _ = vision.detect_colored_markers(cam_frame)
    assert det_corners is not None, "Failed to detect 4 red corner markers"
    corner_err = float(np.max(np.linalg.norm(det_corners - cam_corners, axis=1)))
    assert corner_err < 1.5, f"Red corner localization error too high: {corner_err:.2f} px"

    vision.compute_homography(det_corners)
    rect = vision.rectify(cam_frame)
    assert rect.shape[:2] == (sz_h, sz_w)

    maze = vision.segment_maze(rect, mask_out_ball=True)
    assert maze.occupancy_grid.shape == (95, 100)
    assert np.any(maze.occupancy_grid == 1) and np.any(maze.occupancy_grid == 0)

    ball, _ = vision.detect_ball(rect)
    assert ball.found, "Failed to detect black 14 mm ball on paper maze"
    exp_ball_x_mm = ((80.0 - 20.0) / float(sz_w - 40)) * ((sz_w - 1) * cfg.board.mm_per_px)
    exp_ball_y_mm = ((80.0 - 20.0) / float(sz_h - 40)) * ((sz_h - 1) * cfg.board.mm_per_px)
    ball_err_mm = math.hypot(ball.x_mm - exp_ball_x_mm, ball.y_mm - exp_ball_y_mm)
    assert ball_err_mm < 1.5, f"Black ball localization error too high: {ball_err_mm:.2f} mm"

    plan = plan_centerline_astar(
        maze.occupancy_grid,
        maze.edt_mm_grid,
        start_mm=(ball.x_mm, ball.y_mm),
        goal_mm=(175.0, 165.0),
        board_mm=cfg.board.width_mm,
        edt_weight=cfg.planner.edt_weight,
        los_min_clearance_mm=cfg.planner.los_min_clearance_mm,
    )
    assert plan.success, "A* failed on paper-maze cyan HSV setup"
    for r, c in plan.path_cells:
        assert maze.occupancy_grid[r, c] == 0, "Paper-maze A* path intersected inflated cyan wall!"

    # 3) Adaptive threshold smoke test on dark-wall synthetic board
    cfg_adapt = SystemConfig()
    cfg_adapt.maze.wall_mode = "adaptive"
    vis_adapt = VisionPipeline(cfg_adapt)
    dark_board = np.full((500, 500, 3), (235, 235, 235), dtype=np.uint8)
    cv2.rectangle(dark_board, (160, 10), (176, 340), (25, 25, 25), -1)
    maze_adapt = vis_adapt.segment_maze(dark_board, mask_out_ball=False)
    assert np.any(maze_adapt.occupancy_grid == 1) and np.any(maze_adapt.occupancy_grid == 0)

    # 4) Software trim offset + clamp verification
    cfg.control.tilt_max_deg = 2.5
    cfg.control.roll_trim_deg = 0.85
    cfg.control.pitch_trim_deg = -0.60
    pid = DecoupledDualPID(cfg.control)
    assert pid.neutral_tilt() == (0.85, -0.60)
    out_zero = pid.update((100.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    assert abs(out_zero.roll_deg - 0.85) < 1e-9 and abs(out_zero.pitch_deg - (-0.60)) < 1e-9
    out_sat = pid.update((200.0, 200.0), (0.0, 0.0), (0.0, 0.0), 0.05)
    assert abs(out_sat.roll_deg) <= 2.5 + 1e-9 and abs(out_sat.pitch_deg) <= 2.5 + 1e-9

    # 5) Stiction axis-sign inference checks
    assert infer_axis_signs(0.0, -10.0, 10.0, 0.0) == (False, False, False)
    assert infer_axis_signs(0.0, 10.0, -10.0, 0.0) == (True, True, False)
    assert infer_axis_signs(10.0, 0.0, 0.0, 10.0) == (False, False, True)
    assert infer_axis_signs(-10.0, 0.0, 0.0, -10.0) == (True, True, True)

    print(
        f"[PASS] Paper-maze (red/cyan/black 14mm) + adaptive + trim + stiction signs: "
        f"corner_err={corner_err:.2f}px, ball_err={ball_err_mm:.2f}mm, A*={len(plan.waypoints_mm)} wps"
    )


def test_ui_letterbox_mapping() -> None:
    # 500x474 image inside an 800x600 canvas -> height-limited scale = 600/474
    dw, dh, ox, oy, scale = compute_letterbox(800, 600, 500, 474)
    assert dh == 600 and dw == int(round(500 * (600.0 / 474.0)))
    assert oy == 0 and ox == (800 - dw) // 2 and abs(scale - (600.0 / 474.0)) < 1e-6

    # Click outside letterbox margin -> None
    assert map_canvas_to_image_xy(0, 300, 800, 600, 500, 474) is None
    assert map_canvas_to_image_xy(799, 300, 800, 600, 500, 474) is None

    # Click top-left and center inside rendered image
    assert map_canvas_to_image_xy(ox, oy, 800, 600, 500, 474) == (0, 0)
    cx, cy = map_canvas_to_image_xy(400, 300, 800, 600, 500, 474) or (-1, -1)
    assert abs(cx - 250) <= 1 and abs(cy - 237) <= 1
    print("[PASS] UI letterbox & click-to-image coordinate mapping verified")


def test_threaded_camera() -> None:
    class _DummyCap:
        def __init__(self) -> None:
            self.reads = 0
            self.released = False

        def read(self):
            self.reads += 1
            time.sleep(0.005)
            frame = np.full((16, 16, 3), self.reads % 255, dtype=np.uint8)
            return True, frame

        def release(self) -> None:
            self.released = True

    cap = _DummyCap()
    cam = ThreadedCamera(cap)
    try:
        frame = None
        deadline = time.perf_counter() + 1.0
        while time.perf_counter() < deadline:
            frame = cam.get_latest(-1)
            if frame is not None:
                break
            time.sleep(0.005)
        assert frame is not None, "ThreadedCamera did not produce a frame in time"
        assert frame.capture_ms >= 0.0
        assert frame.frame.shape == (16, 16, 3)
        # Same seq should return None immediately (non-blocking)
        assert cam.get_latest(frame.seq) is None
    finally:
        cam.stop_and_release()
        cam.stop_and_release()  # idempotent check

    assert cap.released, "ThreadedCamera.stop_and_release() did not release capture"
    print("[PASS] ThreadedCamera non-blocking frame capture & release verified")


def test_ball_reacquisition_no_velocity_spike() -> None:
    lpf = FirstOrderLowPassFilter(cutoff_hz=4.5)
    dt = 0.048
    prev_found = False

    for x_mm in (50.0, 52.5, 55.0):
        _, _, vx, vy = step_ball_filter(lpf, True, x_mm, 50.0, dt, prev_found)
        prev_found = True

    # Brief loss (< 500 ms failsafe timeout) for 4 frames while ball rolls 100 mm
    for _ in range(4):
        fx, fy, vx, vy = step_ball_filter(lpf, False, 0.0, 0.0, dt, prev_found)
        prev_found = False
        assert vx == 0.0 and vy == 0.0

    # Re-acquire: must reset filter and emit zero velocity instead of ~2000+ mm/s spike
    fx, fy, vx, vy = step_ball_filter(lpf, True, 155.0, 50.0, dt, prev_found)
    prev_found = True
    assert abs(fx - 155.0) < 1e-9 and abs(fy - 50.0) < 1e-9
    assert vx == 0.0 and vy == 0.0, f"Expected zero velocity on re-acquisition, got ({vx}, {vy})"

    # Subsequent consecutive frame produces normal finite velocity
    _, _, vx_next, vy_next = step_ball_filter(lpf, True, 157.0, 50.0, dt, prev_found)
    assert 0.0 < vx_next < 200.0 and abs(vy_next) < 1e-6

    # Large frame gap (> 0.25 s) must also reset velocity
    _, _, vx_gap, vy_gap = step_ball_filter(lpf, True, 180.0, 50.0, 0.40, prev_found)
    assert vx_gap == 0.0 and vy_gap == 0.0
    print("[PASS] Ball re-acquisition & large-dt gap reset eliminates false velocity spikes")


def test_black_ball_with_black_otsu_walls() -> None:
    cfg = SystemConfig()
    cfg.maze.wall_mode = "otsu"
    cfg.ball_hsv.h_low, cfg.ball_hsv.h_high = 0, 180
    cfg.ball_hsv.s_low, cfg.ball_hsv.s_high = 0, 232
    cfg.ball_hsv.v_low, cfg.ball_hsv.v_high = 0, 66
    cfg.ball_hsv.min_area_px = 150
    cfg.ball_hsv.min_circularity = 0.5

    sz = cfg.board.rectified_px
    board = np.full((sz, sz, 3), (220, 225, 230), dtype=np.uint8)
    # Matte black outer walls + internal baffle
    cv2.rectangle(board, (0, 0), (sz - 1, sz - 1), (20, 20, 20), 14)
    cv2.rectangle(board, (160, 10), (176, 340), (20, 20, 20), -1)
    # Circular matte black ball at (80, 80)
    cv2.circle(board, (80, 80), 17, (18, 18, 18), -1)

    vision = VisionPipeline(cfg)
    maze = vision.segment_maze(board, mask_out_ball=True)
    assert maze.walls_bin_px[150, 168] == 255, "Black Otsu wall was erased by black ball_hsv mask!"
    assert maze.walls_bin_px[80, 80] == 0, "Circular black ball was not masked out of Otsu walls"
    assert np.any(maze.occupancy_grid == 1) and np.any(maze.occupancy_grid == 0)
    print("[PASS] Black ball contour masking preserves matte-black Otsu maze walls")


def test_logger_csv_timing_columns() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        logger = RunLogger(tmp, prefix="test_timing")
        base_row = {col: 0.0 for col in CSV_COLUMNS}
        base_row["dt_ms"] = 48.0
        base_row["ball_found"] = 1
        base_row["wp_idx"] = 1
        base_row["failsafe"] = 0
        logger.log(base_row)
        logger.log(base_row)
        summary = logger.close_and_summarize()
        assert "t_frame_to_cmd_ms" in summary
        with logger.csv_path.open("r", encoding="utf-8") as fp:
            reader = csv.DictReader(fp)
            assert reader.fieldnames == CSV_COLUMNS
            for required in (
                "t_s",
                "t_capture_ms",
                "t_queue_ms",
                "t_ball_ms",
                "t_proc_ms",
                "t_frame_to_cmd_ms",
                "t_total_pc_ms",
                "uart_ack_rtt_ms",
            ):
                assert required in (reader.fieldnames or []), f"Missing CSV column: {required}"
    print("[PASS] RunLogger CSV timing columns & MATLAB backward compatibility verified")


def test_save_image_unicode() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "Università" / "probe_éà.png"
        img = np.full((32, 48, 3), (10, 120, 240), dtype=np.uint8)
        assert save_image_unicode(out, img), "save_image_unicode returned False"
        assert out.exists() and out.stat().st_size > 0, "PNG file was not written to Unicode path"
        decoded = cv2.imdecode(np.frombuffer(out.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
        assert decoded is not None and decoded.shape == img.shape
    print("[PASS] save_image_unicode writes PNGs safely to non-ASCII Windows paths")


def test_backlash_compensator() -> None:
    # Zero backlash must be an exact pass-through
    c0 = BacklashCompensator(0.0, 0.15)
    assert c0.apply(1.23) == 1.23 and c0.apply(-0.45) == -0.45

    # Peak/valley hysteresis ignores small jitter (<0.15) but tracks slow monotonic ramps
    c = BacklashCompensator(backlash_deg=2.0, hysteresis_deg=0.15)
    assert abs(c.apply(2.0) - 2.0) < 1e-9 and c.direction == 0
    assert abs(c.apply(2.10) - 2.10) < 1e-9 and c.direction == 0  # below hysteresis
    assert abs(c.apply(2.02) - 2.02) < 1e-9 and c.direction == 0  # small noise
    # Slow monotonic ramp upward (0.05 deg steps) crosses +0.15 from anchor 2.0
    assert abs(c.apply(2.15) - 3.15) < 1e-9 and c.direction == 1
    assert abs(c.apply(2.50) - 3.50) < 1e-9 and c.direction == 1
    # Small downward jitter at peak (2.50 -> 2.40, delta=-0.10 > -0.15) does NOT flip
    assert abs(c.apply(2.40) - 3.40) < 1e-9 and c.direction == 1
    # Retracing >= 0.15 below peak (2.50 -> 2.34) flips to -1 and jumps across gap
    assert abs(c.apply(2.34) - 1.34) < 1e-9 and c.direction == -1
    c.reset()
    assert c.direction == 0

    # Integration in DecoupledDualPID respects +-tilt_max_deg clamp
    cfg = SystemConfig()
    cfg.control.kp = 0.035
    cfg.control.ki = 0.0
    cfg.control.kd = 0.0
    cfg.control.tilt_max_deg = 6.0
    cfg.control.roll_trim_deg = 2.0
    cfg.control.backlash_roll_deg = 2.0
    cfg.control.backlash_pitch_deg = 1.8
    cfg.control.backlash_hysteresis_deg = 0.15
    pid = DecoupledDualPID(cfg.control)
    o1 = pid.update((100.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    assert abs(o1.roll_deg - 2.0) < 1e-9
    o2 = pid.update((100.0, 80.0), (100.0, 100.0), (0.0, 0.0), 0.05)  # uy=-0.7 -> roll=+0.7+2.0=+2.7 -> +1.0=+3.7
    assert abs(o2.roll_deg - 3.7) < 1e-9
    o_sat = pid.update((100.0, -500.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    assert abs(o_sat.roll_deg) <= 6.0 + 1e-9
    print("[PASS] BacklashCompensator peak/valley hysteresis & PID clamp verified")


def test_integral_deadband_and_backlash_failsafe_preserve() -> None:
    cfg = SystemConfig()
    cfg.control.kp = 0.025
    cfg.control.ki = 0.008
    cfg.control.kd = 0.025
    cfg.control.tilt_max_deg = 6.0
    cfg.control.integral_limit = 200.0
    cfg.control.integral_deadband_mm = 5.0
    cfg.control.roll_trim_deg = 0.0
    cfg.control.pitch_trim_deg = 0.0
    cfg.control.backlash_roll_deg = 3.2
    cfg.control.backlash_pitch_deg = 2.8
    cfg.control.backlash_hysteresis_deg = 0.2

    pid = DecoupledDualPID(cfg.control)
    # Outside deadband (ex = 20 mm): integral accumulates
    pid.update((120.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.1)
    assert abs(pid.pid_x.integral - 2.0) < 1e-9
    # Inside deadband (|ex| = 4.9 mm < 5.0 mm): integral holds constant
    pid.update((104.9, 100.0), (100.0, 100.0), (0.0, 0.0), 0.1)
    assert abs(pid.pid_x.integral - 2.0) < 1e-9
    # Exactly at deadband boundary (|ex| = 5.0 mm): integral resumes
    pid.update((105.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.1)
    assert abs(pid.pid_x.integral - 2.5) < 1e-9

    # Drive backlash direction non-zero, then verify reset(reset_backlash=False) keeps direction
    pid.update((100.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    pid.update((130.0, 70.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    roll_dir = pid.backlash_roll.direction
    pitch_dir = pid.backlash_pitch.direction
    assert roll_dir != 0 and pitch_dir != 0

    pid.reset(reset_backlash=False)
    assert pid.pid_x.integral == 0.0 and pid.pid_y.integral == 0.0
    assert pid.backlash_roll.direction == roll_dir and pid.backlash_pitch.direction == pitch_dir

    pid.reset(reset_backlash=True)
    assert pid.backlash_roll.direction == 0 and pid.backlash_pitch.direction == 0
    print("[PASS] Integral deadband & failsafe backlash-direction preservation verified")


def test_ball_jump_gate() -> None:
    gate = BallJumpGate(max_jump_mm=25.0, confirm_frames=2)
    d0 = gate.filter(BallDetection(found=True, x_mm=100.0, y_mm=100.0))
    assert d0.found and d0.x_mm == 100.0

    # Normal motion (10 mm in 1 frame) passes with zero lag
    d1 = gate.filter(BallDetection(found=True, x_mm=110.0, y_mm=100.0))
    assert d1.found and d1.x_mm == 110.0

    # Isolated single-frame false detection (100 mm jump to dark corner) is rejected
    d_spike = gate.filter(BallDetection(found=True, x_mm=10.0, y_mm=20.0))
    assert not d_spike.found

    # True ball returns on next frame and is immediately accepted
    d_back = gate.filter(BallDetection(found=True, x_mm=115.0, y_mm=100.0))
    assert d_back.found and d_back.x_mm == 115.0

    # Genuine repositioning (2 consistent frames at new location) is accepted on 2nd frame
    d_re1 = gate.filter(BallDetection(found=True, x_mm=40.0, y_mm=40.0))
    assert not d_re1.found
    d_re2 = gate.filter(BallDetection(found=True, x_mm=42.0, y_mm=41.0))
    assert d_re2.found and d_re2.x_mm == 42.0
    print("[PASS] BallJumpGate single-frame outlier rejection & fast re-acquisition verified")


def test_unified_gui_helpers() -> None:
    import src.main as main_mod

    assert callable(main_mod.main) and callable(configure_notebook_style)
    cfg = SystemConfig()
    pid = DecoupledDualPID(cfg.control)
    cfg.control.kp = 0.042
    cfg.control.backlash_roll_deg = 1.9
    cfg.control.backlash_pitch_deg = 2.7
    pid.sync_from_config()
    assert abs(pid.pid_x.kp - 0.042) < 1e-9 and abs(pid.pid_y.kp - 0.042) < 1e-9
    assert abs(pid.backlash_roll.backlash_deg - 1.9) < 1e-9
    assert abs(pid.backlash_pitch.backlash_deg - 2.7) < 1e-9

    mask = np.zeros((300, 400), dtype=np.uint8)
    for cx, cy in ((50, 50), (350, 50), (350, 250), (50, 250)):
        cv2.circle(mask, (cx, cy), 12, 255, -1)
    assert count_marker_candidates(mask, cfg.marker_hsv) == 4
    mask_two = np.zeros((300, 400), dtype=np.uint8)
    for cx, cy in ((50, 50), (350, 250)):
        cv2.circle(mask_two, (cx, cy), 12, 255, -1)
    assert count_marker_candidates(mask_two, cfg.marker_hsv) == 2
    print("[PASS] Unified GUI helpers (sync_from_config & marker count) verified")


def test_dynamic_homography_roi_tracking() -> None:
    cfg = SystemConfig()
    cfg.marker_hsv.h_low, cfg.marker_hsv.h_high = 168, 10
    cfg.marker_hsv.s_low, cfg.marker_hsv.s_high = 120, 255
    cfg.marker_hsv.v_low, cfg.marker_hsv.v_high = 80, 255
    vision = VisionPipeline(cfg)

    def make_frame(corners: np.ndarray, hide_idx: int = -1) -> np.ndarray:
        img = np.full((720, 1280, 3), (200, 200, 200), dtype=np.uint8)
        for i, (cx, cy) in enumerate(corners.astype(int)):
            if i == hide_idx:
                continue
            cv2.rectangle(img, (cx - 10, cy - 10), (cx + 10, cy + 10), (20, 20, 235), -1)
        return img

    c0 = np.array([[300.0, 120.0], [920.0, 130.0], [900.0, 600.0], [280.0, 590.0]], dtype=np.float32)
    f0 = make_frame(c0)
    ok0, n0 = vision.update_dynamic_homography(f0)
    assert ok0 and n0 == 4 and vision.H is not None

    # Tilt-shifted frame (+18 px in x, -12 px in y): tracked via fast local ROI
    c1 = c0 + np.array([18.0, -12.0], dtype=np.float32)
    f1 = make_frame(c1)
    ok1, n1 = vision.update_dynamic_homography(f1)
    assert ok1 and n1 == 4
    err1 = float(np.max(np.linalg.norm(vision._last_corners_px - c1, axis=1)))
    assert err1 < 1.0, f"Dynamic ROI homography corner error too high: {err1:.2f} px"
    H_prev = vision.H.copy()

    # Occluded corner frame: holds last valid H cleanly without crashing or corrupting H
    f_occ = make_frame(c1, hide_idx=2)
    ok_occ, n_occ = vision.update_dynamic_homography(f_occ)
    assert (not ok_occ) and n_occ == 3
    assert np.allclose(vision.H, H_prev), "Occluded frame must hold previous valid H"
    print(f"[PASS] Dynamic per-frame H(t) ROI tracking & occlusion hold verified (err={err1:.2f}px)")


def test_speckle_filter_and_segment_distance() -> None:
    # 1) Connected-component speckle filter removes tiny <35 px^2 corridor specks while keeping real walls
    cfg = SystemConfig()
    cfg.maze.wall_mode = "manual_thresh"
    cfg.maze.manual_gray_thresh = 100
    cfg.maze.ball_radius_mm = 10.05
    cfg.maze.safety_margin_mm = 0.0
    sz = cfg.board.rectified_px
    board = np.full((sz, sz, 3), (235, 235, 235), dtype=np.uint8)
    cv2.rectangle(board, (0, 0), (sz - 1, sz - 1), (15, 15, 15), 10)
    # 3x3 px isolated speck right in the middle of open space (area ~9 px^2 < 35)
    cv2.rectangle(board, (248, 248), (251, 251), (10, 10, 10), -1)
    vp = VisionPipeline(cfg)
    mm = vp.segment_maze(board, mask_out_ball=False)
    assert mm.walls_bin_px[250, 250] == 0, "Tiny isolated speckle was not filtered out!"
    assert mm.walls_bin_px[5, 250] == 255, "Real outer wall was wrongly removed!"

    # 2) point_to_segment_dist_mm geometry check
    assert abs(point_to_segment_dist_mm(50.0, 10.0, 0.0, 0.0, 100.0, 0.0) - 10.0) < 1e-6
    assert abs(point_to_segment_dist_mm(130.0, 40.0, 0.0, 0.0, 100.0, 0.0) - 50.0) < 1e-6
    assert abs(point_to_segment_dist_mm(10.0, 10.0, 10.0, 10.0, 10.0, 10.0)) < 1e-9
    print("[PASS] Wall speckle filter (<35 px^2) & off-path segment distance verified")


def test_carrot_tracker_and_backlash_hysteresis() -> None:
    # 1) U-shaped serpentine path with two parallel corridors separated by 24 mm:
    #    Start (20,20) -> (120,20) -> (120,44) -> (20,44)
    path: list[tuple[float, float]] = []
    for x in range(20, 121, 2):
        path.append((float(x), 20.0))
    for y in range(22, 45, 2):
        path.append((120.0, float(y)))
    for x in range(118, 19, -2):
        path.append((float(x), 44.0))

    ct = CarrotTracker(lookahead_mm=30.0, acceptance_radius_mm=14.0)
    ct.set_path(path)
    # Ball starts at (20, 20) -> carrot at (50, 20)
    t0 = ct.update(20.0, 20.0)
    assert t0 is not None and abs(t0[0] - 50.0) < 0.5 and abs(t0[1] - 20.0) < 0.5
    # Ball rides 14 mm off centerline (y=34, closer to return corridor y=44!) at x=45:
    # Local arc-length window MUST prevent jumping to the return corridor!
    t1 = ct.update(45.0, 34.0)
    assert t1 is not None and abs(ct.progress_s - 25.0) < 1.0 and abs(t1[0] - 75.0) < 1.0 and abs(t1[1] - 20.0) < 1.0
    assert abs(ct.cross_track_err_mm - 14.0) < 0.5

    # Advance around turn to goal and verify goal_reached + hold at goal
    for bx, by in ((80.0, 22.0), (118.0, 25.0), (118.0, 44.0), (75.0, 44.0), (35.0, 44.0), (28.0, 44.0)):
        tg = ct.update(bx, by)
    assert ct.goal_reached and tg == (20.0, 44.0)

    # 2) BacklashCompensator with hysteresis=0.50 deg ignores +/-0.18 deg camera/D-term jitter (0 flips!)
    bc = BacklashCompensator(backlash_deg=3.0, hysteresis_deg=0.50)
    bc.apply(0.0)
    bc.apply(3.8)  # latches dir = +1
    assert bc.direction == 1
    flips = 0
    prev_out = bc.apply(3.8)
    for jitter in (0.15, -0.18, 0.12, -0.17, 0.18, -0.15, 0.10, -0.16):
        out = bc.apply(3.8 + jitter)
        if abs(out - prev_out) > 2.0:
            flips += 1
        prev_out = out
    assert flips == 0 and bc.direction == 1, f"Expected 0 jitter flips, got {flips}"
    # Genuine reversal >0.50 deg flips cleanly
    out_rev = bc.apply(3.2)
    assert bc.direction == -1 and abs(out_rev - (3.2 - 1.5)) < 1e-9

    # 3) LOS-clamped Carrot: wall corner blocks direct diagonal to s+32 mm, so carrot stays before corner
    occ = np.zeros((100, 100), dtype=np.uint8)
    # Vertical inflated wall at x=114..136 mm (cols 57..68), y=0..118 mm (rows 0..59)
    occ[0:59, 57:68] = 1
    l_path: list[tuple[float, float]] = [(110.0, float(y)) for y in range(80, 125, 2)] + [
        (float(x), 124.0) for x in range(112, 161, 2)
    ]
    ct_los = CarrotTracker(lookahead_mm=36.0, acceptance_radius_mm=14.0)
    ct_los.set_path(l_path)
    # Ball at (110, 100): unclamped s+36 would be (122, 124) cutting straight across wall corner (114..136, y<118)!
    # LOS-clamped target must stay before the corner (x <= 114 mm, pulling down past the wall tip)
    t_los = ct_los.update(110.0, 100.0, occupancy_grid=occ, board_width_mm=200.0)
    assert t_los is not None and t_los[0] <= 114.0 and t_los[1] > 106.0, f"LOS clamp failed: {t_los}"

    # 3b) Dead-end U-pocket behind a solid horizontal wall: MUST NOT jump across wall and MUST flag has_path_los=False
    occ_u = np.zeros((100, 100), dtype=np.uint8)
    # Horizontal ceiling wall at y=30..44 mm (rows 15..22), x=20..64 mm (cols 10..32) + right wall x=58..68, y=30..70
    occ_u[15:22, 10:34] = 1
    occ_u[15:35, 29:34] = 1
    u_path: list[tuple[float, float]] = (
        [(76.0, float(y)) for y in range(80, 23, -2)] + [(float(x), 24.0) for x in range(74, 27, -2)]
    )
    ct_u = CarrotTracker(lookahead_mm=32.0, acceptance_radius_mm=14.0)
    ct_u.set_path(u_path)
    ct_u.update(76.0, 50.0, occupancy_grid=occ_u, board_width_mm=200.0)
    s_before = ct_u.progress_s
    assert ct_u.has_path_los is True
    # Ball slips into U-pocket at (49.5, 50.9): separated by walls from BOTH y=24 corridor AND x=76 corridor
    ct_u.update(49.5, 50.9, occupancy_grid=occ_u, board_width_mm=200.0)
    assert ct_u.has_path_los is False, "Expected has_path_los=False inside wall-separated U-pocket!"
    assert abs(ct_u.progress_s - s_before) < 1e-6, "Carrot must NOT jump progress across solid walls!"

    # 4) Trim-anchored BacklashCompensator fires on frame 1 when |u| >= hysteresis (no 3-5s startup lag!)
    cfg = SystemConfig()
    cfg.control.controller_mode = "classic_pid"
    cfg.control.kp, cfg.control.ki, cfg.control.kd = 0.025, 0.008, 0.025
    cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg = 1.18, 0.63
    cfg.control.backlash_roll_deg, cfg.control.backlash_pitch_deg = 3.0, 3.0
    cfg.control.backlash_hysteresis_deg = 0.50
    cfg.control.invert_x, cfg.control.invert_y = True, True
    pid = DecoupledDualPID(cfg.control)
    out1 = pid.update((100.0, 132.0), (100.0, 100.0), (0.0, 0.0), 0.05)  # ey=+32 -> u_y=+0.80 > 0.50 hyst
    assert pid.backlash_roll.direction == 1, f"Expected immediate frame-1 backlash trigger, got dir={pid.backlash_roll.direction}"
    assert out1.roll_deg > 1.18 + 0.80 + 1.4, f"Expected immediate +1.5 deg backlash on frame 1, got {out1.roll_deg}"
    print("[PASS] CarrotTracker (wall-riding, LOS corner clamp, goal hold) & trim-anchored 0.50 deg backlash verified")


def test_smooth_ramp_pid_and_cascade_velocity() -> None:
    # 1) Continuous ramp backlash: zero chatter on +/-0.25 deg jitter, NO violent 3 deg 1-frame step on reversal!
    bc = BacklashCompensator(backlash_deg=3.0, hysteresis_deg=0.35, ramp_deg=1.5)
    bc.reset(anchor_deg=1.0)
    # Push steadily positive to saturate state = +1.0
    for c in (1.5, 2.0, 2.5, 3.0):
        bc.apply(c)
    assert abs(bc.state - 1.0) < 1e-6
    prev = bc.apply(3.0)
    # Jitter +/-0.25 deg stays strictly inside +/-0.35 hysteresis -> 0 change in offset!
    for j in (0.20, -0.25, 0.15, -0.22):
        _ = bc.apply(3.0 + j)
        assert abs(bc.state - 1.0) < 1e-6
    # Moderate reversal (-0.65 deg -> 0.30 deg past deadband) moves state smoothly (no 3 deg jump!)
    out_rev = bc.apply(2.35)
    jump = abs(out_rev - prev)
    assert jump < 1.5, f"Smooth ramp backlash jumped too much on small reversal: {jump:.2f} deg"
    assert 0.3 < bc.state < 0.9

    # 2) Smooth PID zero-crossing integral bleed drops stale opposing integral
    cfg = SystemConfig()
    cfg.control.controller_mode = "smooth_pid"
    cfg.control.kp, cfg.control.ki, cfg.control.kd = 0.025, 0.008, 0.025
    cfg.control.integral_limit = 350.0
    cfg.control.integral_deadband_mm = 5.0
    cfg.control.backlash_roll_deg, cfg.control.backlash_pitch_deg = 3.0, 3.0
    cfg.control.backlash_hysteresis_deg, cfg.control.backlash_ramp_deg = 0.35, 1.5
    pid = DecoupledDualPID(cfg.control)
    for _ in range(40):
        pid.update((130.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    i_before = pid.pid_x.integral
    assert i_before > 40.0
    pid.update((130.0, 100.0), (140.0, 100.0), (20.0, 0.0), 0.05)  # crossed target: ex = -10 mm
    assert pid.pid_x.integral < i_before * 0.35, f"Expected integral bleed on zero-cross: {i_before} -> {pid.pid_x.integral}"

    # 3) Cascade Velocity mode caps desired speed radially at v_max=45 mm/s -> stops accelerating once v=45!
    cfg.control.controller_mode = "cascade_vel"
    cfg.control.cascade_v_max_mm_s = 45.0
    pid.sync_from_config()
    pid.reset()
    # Huge 120 mm error, but ball is already cruising at 45 mm/s -> velocity error ev = 0 -> ux = 0!
    out_cruise = pid.update((180.0, 100.0), (60.0, 100.0), (45.0, 0.0), 0.05)
    assert abs(out_cruise.ux_deg) < 1e-6, f"Cascade Vel should not accelerate past v_max=45 mm/s, got ux={out_cruise.ux_deg}"
    # Overspeed (v=80 mm/s) -> actively brakes even with positive 120 mm position error!
    out_brake = pid.update((180.0, 100.0), (60.0, 100.0), (80.0, 0.0), 0.05)
    assert out_brake.ux_deg < -0.5, f"Cascade Vel must brake overspeed, got ux={out_brake.ux_deg}"

    # 4) Stribeck static-friction feedforward boosts standstill breakaway, vanishes once rolling,
    #    stays 0 inside goal deadband, and bleeds stale breakaway integral cleanly!
    cfg.control.stiction_ff_deg = 1.2
    cfg.control.integral_deadband_mm = 5.0
    pid.sync_from_config()
    pid.reset()
    out_still = pid.update((140.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    assert out_still.ux_deg > 2.2, f"Expected Stribeck breakaway boost at v=0, got {out_still.ux_deg}"
    pid.reset()
    out_hold = pid.update((104.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    assert out_hold.ux_deg < 0.25, f"Stribeck FF must stay 0 inside deadband, got {out_hold.ux_deg}"
    pid.reset()
    out_roll = pid.update((180.0, 100.0), (60.0, 100.0), (45.0, 0.0), 0.05)
    assert abs(out_roll.ux_deg) < 1e-6, f"Stribeck FF must vanish once rolling at v_max, got {out_roll.ux_deg}"
    pid.reset()
    for _ in range(30):
        pid.update((140.0, 100.0), (100.0, 100.0), (0.0, 0.0), 0.05)
    vint_stall = pid._vel_int_x
    assert vint_stall > 40.0
    for _ in range(8):
        pid.update((140.0, 100.0), (100.0, 100.0), (30.0, 0.0), 0.05)
    assert pid._vel_int_x < vint_stall * 0.55, f"Expected breakaway integral decay: {vint_stall} -> {pid._vel_int_x}"
    print("[PASS] Smooth-Ramp PID (C1+C2) & Cascade Velocity (+ Stribeck FF) verified")


def test_logger_self_describing_metadata() -> None:
    """Verify Enrico Instruction 0: self-describing CSV columns write, read back, and remain
    compatible with docs/review_20261213_csv_metrics.py (np.genfromtxt)."""
    with tempfile.TemporaryDirectory() as tmp:
        logger = RunLogger(tmp, prefix="test_meta")
        required_new = (
            "controller_mode",
            "use_carrot",
            "kp",
            "ki",
            "kd",
            "integral_limit",
            "backlash_roll_deg",
            "backlash_pitch_deg",
            "backlash_hysteresis_deg",
            "backlash_ramp_deg",
            "cascade_v_max_mm_s",
            "lookahead_mm",
            "goal_reached",
            "has_path_los",
            "replan_event",
            "goal_x_mm",
            "goal_y_mm",
            "roll_trim_deg",
            "pitch_trim_deg",
        )
        for col in required_new:
            assert col in CSV_COLUMNS, f"Missing self-describing column: {col}"

        row1 = {col: 0.0 for col in CSV_COLUMNS}
        row1.update(
            {
                "t_s": 0.05,
                "dt_ms": 50.0,
                "ball_found": 1,
                "x_filt_mm": 40.0,
                "y_filt_mm": 170.0,
                "wp_idx": 12,
                "wp_x_mm": 60.0,
                "wp_y_mm": 150.0,
                "roll_cmd_deg": 1.2,
                "pitch_cmd_deg": 0.6,
                "failsafe": 0,
                "controller_mode": "classic_pid",
                "use_carrot": 1,
                "kp": 0.025,
                "ki": 0.008,
                "kd": 0.025,
                "integral_limit": 200.0,
                "backlash_roll_deg": 3.0,
                "backlash_pitch_deg": 3.1,
                "backlash_hysteresis_deg": 0.5,
                "backlash_ramp_deg": 0.0,
                "cascade_v_max_mm_s": 45.0,
                "lookahead_mm": 32.0,
                "goal_reached": 0,
                "has_path_los": 1,
                "replan_event": 0,
                "goal_x_mm": 90.0,
                "goal_y_mm": 102.0,
                "roll_trim_deg": 1.18,
                "pitch_trim_deg": 0.63,
            }
        )
        row2 = dict(row1)
        row2.update(
            {
                "t_s": 0.10,
                "controller_mode": "cascade_vel",
                "kp": 0.015,
                "ki": 0.006,
                "kd": 0.012,
                "integral_limit": 350.0,
                "backlash_ramp_deg": 3.0,
                "goal_reached": 1,
                "has_path_los": 0,
                "replan_event": 1,
            }
        )
        logger.log(row1)
        logger.log(row2)
        logger.close_and_summarize()

        with logger.csv_path.open("r", encoding="utf-8") as fp:
            rows = list(csv.DictReader(fp))
        assert len(rows) == 2
        assert rows[0]["controller_mode"] == "classic_pid"
        assert rows[1]["controller_mode"] == "cascade_vel"
        assert rows[0]["replan_event"] == "0" and rows[1]["replan_event"] == "1"
        assert rows[0]["goal_reached"] == "0" and rows[1]["goal_reached"] == "1"
        assert rows[0]["has_path_los"] == "1" and rows[1]["has_path_los"] == "0"
        assert abs(float(rows[1]["integral_limit"]) - 350.0) < 1e-6
        assert abs(float(rows[1]["goal_x_mm"]) - 90.0) < 1e-6

        # Cross-check compatibility with Enrico's numpy CSV metrics parser
        arr = np.genfromtxt(str(logger.csv_path), delimiter=",", names=True)
        assert arr.shape == (2,)
        assert float(arr["wp_x_mm"][0]) == 60.0 and float(arr["integral_limit"][1]) == 350.0
    print("[PASS] RunLogger self-describing metadata columns (live switch & numpy metrics compat) verified")


def test_path_frame_control() -> None:
    """Verify Enrico follow-up 2 path-frame controller invariants:
    1) On a straight corridor, |e_cross| = 3 mm (<= 4 mm) gives u_cross == 0.
    2) Away from the goal, v_along = 30 mm/s with e_along = 10 mm gives u_along >= 0 (no premature braking).
    3) Inside goal_brake_zone_mm (remaining <= 35 mm), controller can output negative u_along to brake.
    4) Breakaway requires forward speed and displacement, even on a velocity-error sign flip.
    """
    cfg = SystemConfig()
    cfg.control.controller_mode = "cascade_vel"
    cfg.control.path_frame_control = True
    cfg.control.kp = 0.015
    cfg.control.ki = 0.006
    cfg.control.kd = 0.012
    cfg.control.integral_limit = 350.0
    cfg.control.integral_deadband_mm = 5.0
    cfg.control.cascade_v_max_mm_s = 45.0
    cfg.control.v_min_mm_s = 20.0
    cfg.control.rolling_ff_deg = 0.0
    cfg.control.cross_deadband_mm = 4.0
    cfg.control.goal_brake_zone_mm = 35.0
    cfg.control.backlash_roll_deg = 0.0
    cfg.control.backlash_pitch_deg = 0.0
    cfg.control.roll_trim_deg = 0.0
    cfg.control.pitch_trim_deg = 0.0

    # Verify CarrotTracker tangent_at & is_straight_ahead on a straight + 90 deg L-path
    ct = CarrotTracker(lookahead_mm=32.0, acceptance_radius_mm=14.0)
    l_path = [(float(x), 50.0) for x in range(0, 121, 2)] + [(120.0, float(y)) for y in range(52, 151, 2)]
    ct.set_path(l_path)
    ct.update(20.0, 50.0)
    tan_straight = ct.tangent_at(ct.progress_s)
    assert tan_straight is not None and abs(tan_straight[0] - 1.0) < 1e-3 and abs(tan_straight[1]) < 1e-3
    assert ct.is_straight_ahead(20.0) is True
    # Near the 90 deg corner (s = 100, lookahead = 32 reaches around corner) -> NOT straight!
    ct.resync_full_path()
    ct.update(100.0, 50.0)
    assert ct.is_straight_ahead(20.0) is False

    pid = DecoupledDualPID(cfg.control)

    # 1) On a straight path (+X tangent), |e_cross| = 3 mm <= 4 mm -> u_cross == 0.0
    pid.reset()
    out1 = pid.update(
        target_xy_mm=(132.0, 53.0),
        pos_xy_mm=(100.0, 50.0),
        vel_xy_mm_s=(25.0, 0.0),
        dt_s=0.05,
        path_tangent=(1.0, 0.0),
        remaining_path_mm=100.0,
        straight_corridor=True,
        has_path_los=True,
    )
    assert abs(out1.u_cross_deg) < 1e-9, f"Expected u_cross == 0 inside 4 mm deadband, got {out1.u_cross_deg}"

    # 2) Away from goal, v_along = 30 mm/s with small e_along = 10 mm -> u_along >= 0 (never brakes below v_max)
    pid.reset()
    out2 = pid.update(
        target_xy_mm=(110.0, 50.0),
        pos_xy_mm=(100.0, 50.0),
        vel_xy_mm_s=(30.0, 0.0),
        dt_s=0.05,
        path_tangent=(1.0, 0.0),
        remaining_path_mm=100.0,
        straight_corridor=True,
        has_path_los=True,
    )
    assert out2.u_along_deg >= 0.0, f"Expected u_along >= 0 away from goal at v=30 mm/s, got {out2.u_along_deg}"

    # 3) Inside goal_brake_zone_mm (remaining = 20 mm <= 35 mm), controller CAN brake (u_along < 0)
    pid.reset()
    out3 = pid.update(
        target_xy_mm=(110.0, 50.0),
        pos_xy_mm=(100.0, 50.0),
        vel_xy_mm_s=(35.0, 0.0),
        dt_s=0.05,
        path_tangent=(1.0, 0.0),
        remaining_path_mm=20.0,
        straight_corridor=True,
        has_path_los=True,
    )
    assert out3.u_along_deg < -0.1, f"Expected negative braking u_along inside goal brake zone, got {out3.u_along_deg}"

    # 4) A one-frame velocity spike must not release the stored stall effort.
    pid.reset()
    for _ in range(25):  # 1.25 s standstill
        pid.update(
            target_xy_mm=(132.0, 50.0),
            pos_xy_mm=(100.0, 50.0),
            vel_xy_mm_s=(0.0, 0.0),
            dt_s=0.05,
            path_tangent=(1.0, 0.0),
            remaining_path_mm=100.0,
            straight_corridor=True,
            has_path_los=True,
        )
    int_before = pid._vel_int_along
    assert int_before > 30.0, f"Expected positive stall integral before breakaway, got {int_before}"
    for pos, speed in [((101.0, 50.0), 55.0), ((100.0, 55.0), 25.0), ((104.0, 50.0), 20.0)]:
        pid.update((132.0, 50.0), pos, (speed, 0.0), 0.05, (1.0, 0.0), 100.0, True)
        assert pid._vel_int_along > 0.9 * int_before, "False breakaway reset or bleed"
    pid.update((132.0, 50.0), (104.0, 50.0), (21.0, 0.0), 0.05, (1.0, 0.0), 100.0, True)
    assert pid._vel_int_along <= 2.0, f"Expected 1-step integral reset at breakaway: {int_before} -> {pid._vel_int_along}"
    print("[PASS] Path-frame control (tangent, straight cross-deadband, v_min floor, goal brake, 1-step reset) verified")


def test_stall_boost() -> None:
    cfg = SystemConfig().control
    cfg.controller_mode = "cascade_vel"
    cfg.path_frame_control = True
    cfg.kp, cfg.ki, cfg.kd = 0.015, 0.006, 0.012
    cfg.integral_limit = 480.0
    cfg.cascade_v_max_mm_s = 42.0
    cfg.rolling_ff_deg = 0.4
    pid = DecoupledDualPID(cfg)

    def step(vx=0.0, vy=0.0, remaining=100.0, dt=0.05):
        return pid.update((132, 50), (100, 50), (vx, vy), dt, (1, 0), remaining, True)

    for _ in range(19):
        assert not step().stall_boost
    assert math.isclose(pid._vel_int_along, 38.0)
    assert step().stall_boost
    assert math.isclose(pid._vel_int_along, 44.0), "Expected 3x increment after 1 s"
    assert not step(vy=5.0).stall_boost
    assert math.isclose(pid._vel_int_along, 46.0), "Lateral motion must cancel the boost"
    step(vx=10.0)
    assert math.isclose(pid._vel_int_along, 47.5)
    pid.reset()
    trajectory = [step() for _ in range(150)]
    assert trajectory[70].u_along_deg < 3.0 <= trajectory[71].u_along_deg
    assert pid._vel_int_along == 480.0 and math.isclose(trajectory[-1].u_along_deg, 3.76)
    pid.interrupt_standstill()
    assert not step().stall_boost and pid._vel_int_along == 480.0
    assert step(vx=125, remaining=20).u_along_deg < 0
    assert pid._vel_int_along == 0.0
    assert not step(dt=1.1).stall_boost
    assert "stall_boost" in CSV_COLUMNS
    print("[PASS] Stall boost timing, movement cancellation, integral clamp and goal brake")


def test_path_rebound() -> None:
    cfg = SystemConfig().control
    cfg.controller_mode = "cascade_vel"
    cfg.path_frame_control = True
    cfg.kp, cfg.ki, cfg.kd = 0.015, 0.006, 0.012
    cfg.cascade_v_max_mm_s = 42.0
    cfg.rolling_ff_deg = 0.4
    pid = DecoupledDualPID(cfg)

    def step(vy, dt=0.05, remaining=100.0, straight=True):
        return pid.update((60, 82), (50, 50), (0, vy), dt, (0, 1), remaining, straight)

    for straight in (True, False):
        pid.reset()
        assert step(125, straight=straight).u_along_deg == 0.0
        assert step(-110).u_along_deg > 0.0
        step(-13)
        rebound = step(38)
        assert rebound.u_along_deg == 0.0 and rebound.u_cross_deg != 0.0
        assert step(10, 0.10).u_along_deg == 0.0
        assert step(10, 0.06).u_along_deg == 0.0
        assert step(10, 0.04).u_along_deg > 0.0
    step(-141)
    step(38)
    assert step(125, remaining=20).u_along_deg < 0.0
    assert step(10).u_along_deg > 0.0
    step(-141)
    step(38)
    pid.reset()
    assert step(10).u_along_deg > 0.0
    print("[PASS] No reverse drive, timed rebound coast, lateral correction, goal brake and reset")


def test_goal_recovery() -> None:
    ct = CarrotTracker(acceptance_radius_mm=14.0)
    grid = np.zeros((100, 100), dtype=np.uint8)
    for path in ([(100., 100.)], [(float(x), 100.) for x in range(10, 101, 2)]):
        ct.set_path(path)
        ct.update(100, 100)
        ct.update(65, 100)
        assert ct.goal_reached
        ct.update(64, 100)
        assert not ct.goal_reached
        ct.update(80, 100)
        assert not ct.goal_reached
        ct.update(90, 100)
        assert ct.goal_reached
        grid[45, :] = 1
        ct.update(100, 80, grid, 200)
        assert not ct.goal_reached and not ct.has_path_los
        grid.fill(0)
        ct.update(100, 100, grid, 200)
        assert ct.goal_reached and ct.has_path_los
    print("[PASS] Goal hold hysteresis, blocked LOS and reacquisition")


def test_phone_config_and_camera_compat() -> None:
    """Verify additive CameraConfig fields, frozen webcam config, and phone_config.json preset."""
    cam_def = CameraConfig()
    assert cam_def.source == "webcam"
    assert cam_def.phone_format == "1440x1080@60"
    assert cam_def.phone_stabilization == "off"
    assert cam_def.phone_lens == "wide"

    sys_cfg = SystemConfig.load(ROOT / "config" / "system_config.json")
    assert sys_cfg.camera.source == "webcam"

    phone_cfg = SystemConfig.load(ROOT / "config" / "phone_config.json")
    assert phone_cfg.camera.source == "phone_usb"
    assert phone_cfg.camera.phone_format == "1440x1080@60"
    assert phone_cfg.camera.phone_stabilization == "off"
    assert phone_cfg.camera.phone_lens == "wide"
    assert phone_cfg.actuator.port == "COM7"
    assert phone_cfg.board.cached_homography is None
    assert phone_cfg.board.manual_corners_px is None
    for field_name in (
        "kp",
        "ki",
        "kd",
        "integral_limit",
        "path_frame_control",
        "roll_trim_deg",
        "pitch_trim_deg",
        "backlash_roll_deg",
        "backlash_pitch_deg",
    ):
        assert getattr(phone_cfg.control, field_name) == getattr(sys_cfg.control, field_name), field_name

    # Verify gentle high-speed overspeed braking (>140 mm/s) without breaking <=140 mm/s coast
    c = SystemConfig().control
    c.controller_mode = "cascade_vel"
    c.path_frame_control = True
    c.kp, c.ki, c.kd = 0.015, 0.006, 0.012
    c.cascade_v_max_mm_s = 42.0
    c.rolling_ff_deg = 0.4
    pid = DecoupledDualPID(c)
    out_125 = pid.update((132.0, 50.0), (100.0, 50.0), (125.0, 0.0), 1 / 60, (1.0, 0.0), 100.0, True)
    assert out_125.u_along_deg == 0.0
    out_180 = pid.update((132.0, 50.0), (100.0, 50.0), (180.0, 0.0), 1 / 60, (1.0, 0.0), 100.0, True)
    assert math.isclose(out_180.u_along_deg, -0.60, abs_tol=1e-6), out_180.u_along_deg
    out_260 = pid.update((132.0, 50.0), (100.0, 50.0), (260.0, 0.0), 1 / 60, (1.0, 0.0), 100.0, True)
    assert math.isclose(out_260.u_along_deg, -1.50, abs_tol=1e-6), out_260.u_along_deg
    assert pid._vel_int_along >= 0.0, f"Expected no negative integral windup, got {pid._vel_int_along}"

    # Verify localized ball cast-shadow crescent is removed by segment_maze without erasing nearby real walls
    scfg = SystemConfig.load(ROOT / "config" / "phone_config.json")
    sv = VisionPipeline(scfg)
    img = np.full((500, 500, 3), 205, dtype=np.uint8)
    cv2.line(img, (40, 260), (460, 260), (25, 25, 25), 7)       # real horizontal wall
    cv2.circle(img, (250, 200), 23, (230, 80, 10), -1)          # blue ball in BGR
    cv2.ellipse(img, (224, 192), (10, 18), 0, 0, 360, (45, 45, 45), -1)  # cast shadow crescent left of ball
    smap = sv.segment_maze(img, mask_out_ball=True)
    assert int(np.sum(smap.walls_bin_px[170:220, 205:230] > 0)) == 0, "Ball shadow crescent must be removed"
    assert int(np.sum(smap.walls_bin_px[254:266, 60:440] > 0)) > 500, "Real maze wall must be preserved"
    print("[PASS] CameraConfig, phone_config.json, >140 mm/s soft brake & ball-shadow filter verified")


def test_steady_state_kalman() -> None:
    sigma_r, sigma_a = 0.12, 100.0
    kalman = SteadyStateKalmanFilter(sigma_r_mm=sigma_r, sigma_a_mm_s2=sigma_a)
    for dt in (1 / 60, 0.048):
        transition = np.array([[1.0, dt], [0.0, 1.0]])
        acceleration = np.array([0.5 * dt**2, dt])
        process_cov = sigma_a**2 * np.outer(acceleration, acceleration)
        posterior_cov = np.eye(2)
        for _ in range(300):
            prior_cov = transition @ posterior_cov @ transition.T + process_cov
            gain = prior_cov[:, 0] / (prior_cov[0, 0] + sigma_r**2)
            posterior_cov = prior_cov - np.outer(gain, prior_cov[0, :])
        np.testing.assert_allclose(kalman.gains(dt), gain, rtol=1e-10)
        kalman.reset()
        for i in range(80):
            t = i * dt
            state = kalman.update(10 + 35 * t, 3 - 25 * t, dt)
        np.testing.assert_allclose(state, (10 + 35 * t, 3 - 25 * t, 35, -25), atol=1e-8)

    def step(found, elapsed, dt, prev_found):
        return step_ball_filter(kalman, found, 10 + 35 * elapsed, 3 - 25 * elapsed, dt, prev_found)

    step(False, t + 0.05, 0.05, True)
    t += 0.10
    np.testing.assert_allclose(step(True, t, 0.05, False), (10 + 35 * t, 3 - 25 * t, 35, -25), atol=1e-8)
    for i in range(2):
        t += 0.04
        step(False, t, 0.04, i == 0)
    t += 0.04
    assert step(True, t, 0.04, False) == (10 + 35 * t, 3 - 25 * t, 0.0, 0.0)
    t += 0.12
    assert step(True, t, 0.12, True) == (10 + 35 * t, 3 - 25 * t, 0.0, 0.0)
    print("[PASS] Steady-state Kalman vs. Riccati at 60 Hz and 48 ms, unbiased ramps and gap handling")


def test_default_control_replay(commit: str = "acb0c7c") -> None:
    old_source = subprocess.check_output(["git", "show", f"{commit}:src/control.py"], cwd=ROOT)
    with tempfile.TemporaryDirectory() as tmp:
        old_path = Path(tmp) / "control.py"
        old_path.write_bytes(old_source)
        spec = importlib.util.spec_from_file_location(f"src.control_{commit}", old_path)
        assert spec is not None and spec.loader is not None
        baseline = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = baseline
        try:
            spec.loader.exec_module(baseline)
        finally:
            del sys.modules[spec.name]

    preset = ROOT / "config/bench_COM3_20261213_194149.json"
    old = baseline.DecoupledDualPID(SystemConfig.load(preset).control)
    cfg = SystemConfig.load(preset)
    new = DecoupledDualPID(cfg.control)
    assert cfg.filter.mode == "ema" and not new.tilt_feedback and not cfg.control.unstick_pulses
    assert not cfg.control.relative_mode
    new.relative_level = (4.0, -4.0)
    assert new.neutral_tilt() == old.neutral_tilt()
    prev_target = None
    tangent = None
    compared = boosted = 0
    archive = ROOT / "docs/bench_data/closedloop_enrico_20261213_194149_first_goal.csv"
    with archive.open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row["failsafe"] == "1" or row["replan_event"] == "1":
                old.reset(reset_backlash=False)
                new.reset(reset_backlash=False)
                prev_target = tangent = None
            if row["ball_found"] == "0":
                old.interrupt_standstill()
                new.interrupt_standstill()
                continue
            target = (float(row["wp_x_mm"]), float(row["wp_y_mm"]))
            if target == (-1.0, -1.0) or row["failsafe"] == "1":
                continue
            pos = (float(row["x_filt_mm"]), float(row["y_filt_mm"]))
            vel = (float(row["vx_mm_s"]), float(row["vy_mm_s"]))
            goal = (float(row["goal_x_mm"]), float(row["goal_y_mm"]))
            aim = (target[0] - pos[0], target[1] - pos[1])
            # shortcut: the CSV omits planner geometry, use the same local carrot approximation in both controllers.
            if prev_target is not None and math.dist(prev_target, target) > 0.05:
                tangent = (target[0] - prev_target[0], target[1] - prev_target[1])
            path_tangent = tangent or aim
            denom = math.hypot(*aim) * math.hypot(*path_tangent)
            straight = denom > 0 and np.dot(aim, path_tangent) / denom >= math.cos(math.radians(20))
            remaining = 0.0 if row["goal_reached"] == "1" else math.dist(pos, goal)
            dt = float(row["dt_ms"]) / 1000
            args = (target, pos, vel, dt, path_tangent, remaining, straight, row["has_path_los"] == "1")
            want = asdict(old.update(*args))
            current = new.update(*args)
            got = asdict(current)
            got["roll_deg"], got["pitch_deg"] = new.apply_tilt_feedback(
                (current.roll_ref_deg, current.pitch_ref_deg), (current.base_roll_deg, current.base_pitch_deg), None, dt
            )
            for name, value in want.items():
                actual = got[name]
                if isinstance(value, float):
                    assert float(actual).hex() == value.hex(), (row["t_s"], name, actual, value)
                else:
                    assert actual == value, (row["t_s"], name, actual, value)
            boosted += int(got["stall_boost"])
            compared += 1
            prev_target = target
    assert compared > 2000 and boosted > 0
    print(f"[PASS] All legacy outputs match {commit} bit for bit on {compared} CSV rows "
          f"({boosted} replay boost frames, unlogged path geometry estimated)")


def test_delayed_tilt_feedback() -> None:
    cfg = SystemConfig().control
    clock_hz = 600
    for update_ticks, command_ticks in ((6, 6), (10, 24)):
        pid = DecoupledDualPID(cfg)
        pid.tilt_feedback = True
        commands = deque([(0.0, 0.0)] * 72)
        measured = pending = sent = (0.0, 0.0)
        max_corr = 0.0
        for reference in ((3.0, -2.0), (-3.0, 2.0)):
            samples = []
            for tick in range(4 * clock_hz):
                delayed = commands.popleft()
                measured = tuple(max(u - 1.5, min(u + 1.5, tilt)) for u, tilt in zip(delayed, measured))
                if tick % update_ticks == 0:
                    pending = pid.apply_tilt_feedback(reference, reference, measured, update_ticks / clock_hz)
                    max_corr = max(max_corr, *map(abs, pid.tilt_correction))
                if tick % command_ticks == 0:
                    sent = pending
                commands.append(sent)
                samples.append(measured)
            error = max(abs(ref - meas) for ref, meas in zip(reference, measured))
            tail_p2p = float(np.ptp(samples[-clock_hz:], axis=0).max())
            print(f"  3 deg play / 120 ms delay, ki={cfg.tilt_ki_per_s:g} /s, "
                  f"{clock_hz // update_ticks} Hz / {1000 * command_ticks / clock_hz:g} ms send, "
                  f"ref {reference}: error {error:.3f} deg, last-second p-p {tail_p2p:.3f} deg")
            assert error <= cfg.tilt_deadzone_deg + 0.03 and tail_p2p < 0.03
            assert pid.tilt_feedback and pid.tilt_feedback_fault is None
        assert 1.0 < max_corr <= cfg.tilt_correction_limit_deg
        print(f"  Peak correction: {max_corr:.3f} deg")
    print("[PASS] Tilt feedback settles through reversal at both command cadences")


def test_tilt_feedback_auto_off() -> None:
    cfg = SystemConfig().control
    zero = (0.0, 0.0)
    ref = (1.0, -1.0)
    for failure, meas, early_steps in (
        ("missing markers", None, 50),
        ("excessive tilt", (0.0, 9.01), 0),
        ("tracking mismatch", (-3.1, 0.0), 150),
    ):
        pid = DecoupledDualPID(cfg)
        pid.tilt_feedback = True
        for _ in range(25):
            pid.apply_tilt_feedback(ref, ref, zero, 0.01)
        initial = pid.tilt_correction
        assert initial[0] > 0.1
        for _ in range(early_steps):
            pid.apply_tilt_feedback(ref, ref, meas, 0.01)
        assert pid.tilt_feedback, failure
        if meas is None:
            assert pid.tilt_correction == initial
        before = pid.tilt_correction[0]
        pid.apply_tilt_feedback(ref, ref, meas, 0.01)
        assert not pid.tilt_feedback and pid.tilt_feedback_fault, failure
        assert 0 < pid.tilt_correction[0] <= before, (failure, pid.tilt_correction)
        previous = abs(pid.tilt_correction[0])
        for _ in range(30):
            pid.apply_tilt_feedback(ref, ref, zero, 0.01)
            current = abs(pid.tilt_correction[0])
            assert current <= previous, failure
            previous = current
        assert pid.tilt_correction == zero, failure
        pid.reset()
        assert pid.tilt_correction == zero and pid.tilt_feedback_fault is None

    pid.tilt_feedback = True
    for _ in range(40):
        cmd = pid.apply_tilt_feedback((2.0, 0.0), (6.0, 0.0), zero, 0.01)
        assert cmd == (6.0, 0.0) and pid.tilt_correction == zero
    print("[PASS] Tilt feedback auto-off thresholds, smooth ramp-down, reset and saturation anti-windup")


def test_unstick_pulses() -> None:
    cfg = SystemConfig.load(ROOT / "config/bench_COM3_20261213_194149.json").control
    cfg.unstick_pulses = True
    pid = DecoupledDualPID(cfg)
    dt = 0.02

    def step(x=100.0, y=50.0, tangent=(1.0, 0.0), remaining=100.0, allowed=True):
        out = pid.update((132.0, 60.0), (x, y), (30.0, 0.0), dt, tangent, remaining, True, allow_unstick=allowed)
        assert not out.stall_boost
        return out

    phases = []
    amp_sequence = []
    for frame in range(180):
        out = step(y=50.0 + (0.4 if frame % 2 else -0.4))
        state = pid.unstick_state
        if state == 0:
            continue
        assert abs(out.u_cross_deg) > 0
        if not phases or phases[-1][0] != state:
            phases.append((state, 0))
            if state == 1:
                amp_sequence.append(pid.unstick_amp_deg)
        phases[-1] = (state, phases[-1][1] + 1)
        commanded = pid.unstick_amp_deg if state == 1 else cfg.unstick_observe_deg
        assert math.isclose(out.u_along_deg, commanded), (state, out)
        if len(amp_sequence) == 1 and phases[-1] == (1, 1):
            assert frame == 15
            stalled_integral = pid._vel_int_along
        assert pid._vel_int_along == stalled_integral
        if len(amp_sequence) >= 7:
            break
    assert amp_sequence == [3.0, 4.0, 5.0, 5.0, 5.0, 5.0, 5.0]
    assert phases[:-1] == [(1, 10), (2, 15)] * 6 and pid.unstick_failures == 6, phases

    step(x=99.0, y=54.0)
    assert pid.unstick_state == 1, "Lateral and backward displacement cannot release the pulse"
    step(x=101.49)
    assert pid.unstick_state == 1
    step(x=101.5)
    assert pid.unstick_state == 0 and pid._vel_int_along == 0.0

    for kwargs in ({"tangent": None}, {"remaining": 20.0}, {"allowed": False}):
        for _ in range(30):
            step(**kwargs)
            assert pid.unstick_state == 0, kwargs
    cfg.path_frame_control = False
    for _ in range(30):
        step()
        assert pid.unstick_state == 0
    cfg.path_frame_control = True
    for _ in range(25):
        pulse = step()
        if pid.unstick_state == 1:
            break
    assert pid.unstick_state == 1
    ref, observed = (1.0, -1.0), (0.0, 0.0)
    pid.tilt_feedback = True
    for _ in range(20):
        pid.apply_tilt_feedback(ref, ref, observed, 0.01)
        assert pid.tilt_correction == observed
    last_command = (pulse.roll_deg, pulse.pitch_deg)
    assert pid.ball_dropout_tilt(last_command) == pid.neutral_tilt() and pid.unstick_state == 0
    assert pid.ball_dropout_tilt(last_command) == last_command
    for _ in range(25):
        pid.apply_tilt_feedback(ref, ref, observed, 0.01)
        assert pid.tilt_correction == observed
    for _ in range(2):
        pid.apply_tilt_feedback(ref, ref, observed, 0.01)
    assert pid.tilt_correction[0] > 0.0
    pid.reset()
    for _ in range(15):
        step()
    assert pid.unstick_state == 0
    for _ in range(15):
        step(x=101.01)
        assert pid.unstick_state == 0
    step(x=101.01)
    assert pid.unstick_state == 1
    out = step(x=101.01, remaining=20.0)
    assert out.unstick_cancelled and pid.unstick_state == 0
    print("[PASS] Unstick timing, 3/4/5 deg escalation, retries, release, gating, dropout neutral and feedback freeze")


def test_unstick_ball_simulation() -> None:
    """Delayed along-path command, 1 deg rolling resistance, no servo play or wall contact."""
    clock_hz = 600
    for update_ticks, command_ticks in ((6, 6), (10, 24)):
        for static_deg in (2.0, 3.0, 4.0):
            outcomes = []
            for unstick in (True, False):
                cfg = SystemConfig.load(ROOT / "config/bench_COM3_20261213_194149.json").control
                cfg.unstick_pulses = unstick
                pid = DecoupledDualPID(cfg)
                commands = deque([0.0] * 90)
                x = v = peak = sent = pending = 0.0
                sent_at = -command_ticks
                release_step = None
                for tick in range(15 * clock_hz):
                    actual_tilt = commands.popleft()
                    pulse_edge = False
                    if tick % update_ticks == 0:
                        previous_state = pid.unstick_state
                        out = pid.update((x + 32, 0), (x, 0), (v, 0), update_ticks / clock_hz, (1, 0), 100.0, True)
                        pending = out.u_along_deg
                        pulse_edge = pid.unstick_state != previous_state
                    if pulse_edge or tick - sent_at >= command_ticks:
                        sent = pending
                        sent_at = tick
                    commands.append(sent)
                    if v > 0.0 or actual_tilt > static_deg:
                        v = max(0.0, v + 122.3 * (actual_tilt - 1.0) / clock_hz)
                        x += v / clock_hz
                        if release_step is None:
                            release_step = tick
                    if release_step is not None:
                        peak = max(peak, v)
                        if tick - release_step >= clock_hz // 2:
                            break
                outcomes.append((release_step, peak))
            assert outcomes[0][0] is not None
            assert (outcomes[1][0] is None) == (static_deg == 4.0)
            summaries = [
                f"{peak:.1f} mm/s, release at {step / clock_hz:.2f} s" if step is not None else "no breakaway in 15 s"
                for step, peak in outcomes
            ]
            print(f"  {clock_hz // update_ticks} Hz / {1000 * command_ticks / clock_hz:g} ms send, "
                  f"threshold {static_deg:g} deg: pulses {summaries[0]}, x3 boost {summaries[1]}")
    print("[PASS] Ball simulation with 150 ms delay, peak over first 0.5 s after breakaway")


def test_integration_safety_and_bigball_preset() -> None:
    cfg = SystemConfig().control
    cfg.controller_mode = "cascade_vel"
    cfg.path_frame_control = True
    cfg.unstick_pulses = True
    cfg.unstick_max_failures = 2
    cfg.overspeed_brake_mm_s = 90.0
    cfg.kp, cfg.ki, cfg.kd = 0.015, 0.006, 0.012
    cfg.integral_limit = 480.0
    cfg.integral_deadband_mm = 5.0
    pid = DecoupledDualPID(cfg)

    # 1) Safety LIMIT_STOP after 2 failed pulses at same spot; clears once ball moves > unstick_release_mm
    for _ in range(100):
        pid.update((80.0, 50.0), (50.0, 50.0), (0.0, 0.0), 0.02, (1.0, 0.0), 100.0, False)
    assert pid.unstick_limit_hit and pid.unstick_state == 0
    pid.update((80.0, 50.0), (53.0, 50.0), (0.0, 0.0), 0.02, (1.0, 0.0), 100.0, False)
    assert not pid.unstick_limit_hit

    # 2) u_cross integral stays frozen while stationary near a corner (straight_corridor=False)
    pid.reset()
    for _ in range(50):
        pid.update((50.0, 70.0), (50.0, 50.0), (0.0, 0.0), 0.02, (1.0, 0.0), 100.0, False)
    assert pid._vel_int_cross == 0.0

    # 3) Early overspeed braking above overspeed_brake_mm_s=90.0
    pid.reset()
    out_fast = pid.update((80.0, 50.0), (50.0, 50.0), (110.0, 0.0), 0.02, (1.0, 0.0), 100.0, True)
    assert out_fast.u_along_deg < 0.0

    # 4) Verify both phone presets load cleanly
    for p in ("config/phone_config.json", "config/phone_bigball_config.json"):
        loaded = SystemConfig.load(Path(p))
        assert loaded.filter.mode == "kalman" and loaded.control.unstick_pulses
        assert loaded.control.unstick_max_failures == 6
    print("[PASS] Integration safety LIMIT_STOP, u_cross standstill freeze, overspeed brake & presets verified")


def test_relative_level_estimator() -> None:
    cfg = SystemConfig().control
    cfg.swap_xy, cfg.invert_x = True, True
    level = np.array([1.55, -0.75])
    est = LevelEstimator(cfg, (0.0, 0.0))
    grid = np.zeros((200, 200), dtype=np.uint8)
    dt = 0.02
    pos = np.array([100.0, 100.0])
    vel = np.array([85.0, 85.0])
    plate = tuple(level + [0.4, 0.4])
    delayed = deque([plate] * 9)
    for i in range(600):
        t = i * dt
        applied = delayed.popleft()
        est.observe(t, tuple(pos), True, grid, 10.0)
        if i % 2 == 0:
            command = tuple(level + [-1.4 * math.cos(8 * t), 1.8 * math.sin(8 * t)])
            est.sent(t, command)
            plate = play_step(plate, command, cfg.relative_play_deg) if i else command
        delayed.append(plate)
        ax = -GRAVITY_GAIN * (applied[0] - level[0])
        ay = GRAVITY_GAIN * (applied[1] - level[1])
        acceleration = np.array([ax, ay]) - GRAVITY_GAIN * ROLLING_FRICTION * np.sign(vel)
        pos += dt * vel + 0.5 * dt**2 * acceleration
        vel += dt * acceleration
    assert np.allclose(est.level, level, atol=0.16), est.level
    assert min(est.valid_s) >= 2.5 and max(est.sd) < 0.2
    assert max(est.valid_s) <= 12

    for condition in ("still", "wall", "gap"):
        est.interrupt()
        before = tuple(est.level), tuple(est.valid_s)
        speed = 0 if condition == "still" else 60
        for i in range(75):
            t = 20 + i * dt
            est.observe(t, (100.0 + speed * i * dt, 100.0), condition != "gap" or i % 4 != 0,
                        np.ones_like(grid) if condition == "wall" else grid, 10.0)
            est.sent(t, (5.0, 5.0))
        assert before == (tuple(est.level), tuple(est.valid_s)), condition

    along = LevelEstimator(cfg, (0.0, 0.0))
    walls = np.zeros_like(grid)
    walls[10:] = 1  # the ball rolls in x on the occupied edge of a horizontal wall
    along.sent(0.0, (0.0, 0.0))
    for i in range(100):
        along.observe(i * dt, (100.0 + 60 * i * dt, 100.0), True, walls, 10.0)
    x_axis = along.axes.index(0)
    assert along.valid_s[x_axis] > 0.2 and along.valid_s[1 - x_axis] == 0, along.valid_s

    converged = est.valid_s[1]
    est.valid_s[1] = 0.0
    est.track()
    assert est.acquired[0] is not None and est.acquired[1] is None, "Only a converged axis slows down"
    est.valid_s[1] = converged
    est.track()
    assert None not in est.acquired
    before = tuple(est.level)
    for _ in range(2000):
        previous = est.level[0]
        est._accept(0, 50.0, 0.05)
        assert 0 <= est.level[0] - previous <= 0.005 + 1e-12
    assert before[0] < est.level[0] <= before[0] + 1.5
    print("[PASS] Ball-derived level with swapped/inverted axes, paced play and delay, invalid-motion rejection and TRACK limits")


def test_relative_field_and_goal() -> None:
    grid = np.zeros((50, 50), np.uint8)
    grid[[0, -1], :] = grid[:, [0, -1]] = 1
    grid[1:35, 24:26] = 1
    edt = cv2.distanceTransform(1 - grid, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * 2
    maze = MazeMap(grid, grid, grid, edt, 0.0)
    start, goal = (25.0, 30.0), (75.0, 30.0)
    field = DirectionField(grid, edt, goal, 100.0)
    for pos in ((25.0, 30.0), (48.2, 45.0), (47.5, 65.0)):
        target, remaining, turn = field.aim(*pos)
        assert target[1] >= 68 and remaining > math.dist(pos, goal), (pos, target, remaining)
        assert turn is not None and field.visible(pos, target)
    assert field.aim(75, 88)[0] == goal

    # Walls drawn 4 mm too thick on every side: touching one must neither stop nor reject a run.
    thick = cv2.dilate(grid, np.ones((5, 5), np.uint8))
    thick_edt = cv2.distanceTransform(1 - thick, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * 2
    field = DirectionField(thick, thick_edt, goal, 100.0)
    for pos in ((47.0, 30.0), (44.5, 69.0), (2.5, 50.0), (2.5, 2.5)):
        assert not field.free(pos), pos
        target, remaining, _ = field.aim(*pos)
        assert field.free(target) and remaining > 0, pos
    assert field.aim(47.0, 30.0)[0][1] > 30, "From the left side the route goes down around the wall"
    thick_maze = MazeMap(thick, thick, thick, thick_edt, 0.0)
    near = RelativeController(DecoupledDualPID(SystemConfig().control))
    assert near.begin(0, (25.0, 30.0), thick_maze, 100, (3.0, 30.0), (97.0, 30.0))
    closed = np.ones_like(grid)
    closed[5:20, 5:20] = closed[30:45, 30:45] = 0
    assert not near.begin(0, (25.0, 25.0), MazeMap(closed, closed, closed, closed * 0.0, 0.0), 100,
                          (25.0, 25.0), (75.0, 75.0)), "A goal in a separate area stays rejected"

    cfg = SystemConfig().control
    cfg.relative_mode = True
    pid = DecoupledDualPID(cfg)
    rel = RelativeController(pid)
    assert rel.begin(0, start, maze, 100, start, goal)
    assert rel.step(0.1, start, start, (0, 0), 0.02) != pid.neutral_tilt()
    roll, _ = rel.step(0.2, (25, 45), (25, 45), (0, 40), 0.02)
    assert roll > 0.0  # default wiring: positive roll corrects positive Y drift
    rel.estimator.level[:] = [1.25, 0.75]
    rel.estimator.valid_s[:] = [3.0, 3.0]
    rel.estimator.variance[:] = [0.01, 0.01]
    rel.step(3, start, start, (0, 0), 0.02)
    assert rel.phase == "To goal"
    rel.step(3.1, (75, 50), (75, 50), (0, -35), 0.02)
    assert rel.v_ref == 60
    cfg.relative_speed_mm_s = 100
    rel.step(3.2, (75, 48), (75, 48), (0, -35), 0.02)
    assert rel.v_ref == 100
    entry = (75, 43.9)
    assert rel.step(3.3, entry, entry, (0, -100), 0.02) == (1.25, 0.75)
    assert rel.phase == "Goal reached"
    assert rel.step(3.4, start, start, (0, 50), 0.02) == (1.25, 0.75)
    assert rel.begin(4, start, maze, 100, start, goal)
    assert rel.step(4.01, start, start, (0, 0), 0.02, found=False) == (1.25, 0.75)
    assert rel.step(4.6, start, start, (0, 0), 0.02, safe=False) == (1.25, 0.75)
    assert rel.phase == "Failsafe" and not rel.active
    assert rel.begin(5, start, maze, 100, start, goal)
    phases = set()
    for i in range(1200):  # motionless ball: rocking must try both axes
        rel.step(5 + i * 0.02, start, start, (0, 0), 0.02)
        phases.add(rel.phase)
    assert phases == {"Level X", "Level Y"}
    rel.step(45, start, start, (0, 0), 0.02)
    assert rel.active and rel.phase == "To goal" and rel.message and rel.estimator.acquired == [None, None]

    cfg.unstick_max_failures = 2
    stuck, pushes, idle = (75.0, 60.0), set(), 0
    for i in range(1500):
        command = rel.step(45.02 + i * 0.02, stuck, stuck, (0, 0), 0.02)
        idle += command == pid.neutral_tilt()
        if pid.unstick_state == 1:
            pushes.add(tuple(round(v) for v in pid._unstick_tangent))
    assert rel.active and not pid.unstick_limit_hit and idle == 0 and pid.unstick_failures > 40
    assert len(pushes) == 4, pushes
    assert rel._pulse_direction((97.0, 60.0), 0.0, -1.0) != (1.0, 0.0), "Never pulse into a wall"
    print("[PASS] Direction field around a corner and inside inflation, live speed, goal latch, dropout and timeout")


def test_level_calibration() -> None:
    grid = np.zeros((100, 100), np.uint8)
    grid[[0, -1], :] = grid[:, [0, -1]] = 1
    edt = cv2.distanceTransform(1 - grid, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * 2
    maze, spot, goal = MazeMap(grid, grid, grid, edt, 0.0), (100.0, 100.0), (100.0, 160.0)
    cfg = SystemConfig().control
    cfg.relative_mode = True
    cfg.backlash_roll_deg = cfg.backlash_pitch_deg = 3.0
    pid = DecoupledDualPID(cfg)
    rel = RelativeController(pid)
    assert not rel.begin(0, spot, maze, 200, spot, goal, calibrated=True) and rel.message

    def calibrate(t0, gain, level, stop_s=70.0):
        assert rel.begin(t0, spot, maze, 200, spot, spot, calibrate=True)
        pos, vel, plate, t = np.array(spot), np.zeros(2), pid.neutral_tilt(), t0
        delayed = deque([plate] * 9)
        signs = rel.estimator.signs
        while rel.active and t < t0 + stop_s:
            t += 0.02
            command = rel.step(t, tuple(pos), tuple(pos), tuple(vel), 0.02)
            plate = play_step(plate, command, cfg.relative_play_deg)
            rel.estimator.sent(t, command)
            delayed.append(plate)
            tilt = delayed.popleft()
            push = np.zeros(2)
            for i, axis in enumerate(rel.estimator.axes):
                push[axis] = gain * signs[i] * (tilt[i] - level[i])
            if np.any(vel) or math.hypot(*push) > gain * 0.3:
                new = vel + 0.02 * (push - gain * 0.18 * np.sign(vel))
                pos, vel = pos + 0.02 * new, new
                wall = (pos < 8) | (pos > 192)
                pos, vel = np.clip(pos, 8, 192), np.where(wall, -0.4 * vel, vel)
        return t

    level = (1.4, -0.8)
    end = calibrate(0.0, 175.0, level)
    assert rel.phase == "Level calibrated" and end < 60, (rel.phase, rel.message)
    measured, sd, gain = rel.calibration
    assert np.allclose(measured, level, atol=0.3) and max(sd) <= 0.25, rel.calibration
    assert pid.neutral_tilt() == measured and all(120 < g < 260 for g in gain)

    saved = rel.calibration
    for gain, reason in ((0.0, "Calibration failed"), (175.0, "Failsafe")):
        calibrate(100.0, gain, (-3.0, 3.0), 70.0 if gain == 0 else 4.0)
        if reason == "Failsafe":
            assert rel.active
            rel.step(105.0, spot, spot, (0, 0), 0.02, safe=False)
        assert rel.phase == reason and rel.calibration == saved and pid.neutral_tilt() == measured

    for t0 in (200.0, 300.0):  # every run starts from the saved level, without rocking
        pid.relative_level = (5.0, 5.0)
        assert rel.begin(t0, spot, maze, 200, (40.0, 100.0), goal, calibrated=True)
        assert rel.phase == "To start" and pid.neutral_tilt() == measured
        rel.step(t0 + 0.02, (40.0, 100.0), (40.0, 100.0), (0, 0), 0.02)
        assert rel.phase == "To goal"

    def finish(t0, level):
        assert rel.begin(t0, spot, maze, 200, spot, goal, calibrated=True)
        rng = np.random.default_rng(int(t0))
        for samples, true in zip(rel.estimator.samples, level):
            for plate in rng.uniform(-4, 4, 300):
                way = rng.choice((-1.0, 1.0))
                samples.append((plate, 175 * (plate - true) - 30 * way + rng.normal(0, 40), way, 1.0))
        rel.step(t0 + 0.02, spot, spot, (0, 0), 0.02)
        rel.step(t0 + 0.04, goal, goal, (0, 0), 0.02)
        assert rel.phase == "Goal reached"

    assert rel.runs_used == 0, "Interrupted runs must not be learned"
    for t0 in (400.0, 500.0, 600.0):
        finish(t0, (level[0] + 0.4, level[1]))
    learned = rel.calibration
    assert rel.runs_used == 3 and not rel.message and pid.neutral_tilt() == learned[0]
    assert np.allclose(learned[0], (level[0] + 0.4, level[1]), atol=0.12), learned
    finish(700.0, (level[0] + 2.5, level[1]))
    assert rel.calibration == learned and rel.runs_used == 3 and "roll" in rel.message, "A moved base is reported"
    calibrate(800.0, 175.0, level)
    assert rel.phase == "Level calibrated" and rel.runs_used == 0, "Calibrating discards the earlier runs"

    est = LevelEstimator(cfg, (1.0, -1.0))
    est.sent(0.0, (1.0, -1.0))
    assert np.allclose(est.predict_velocity(1.0, (20, -30), (1.0, -1.0), (175, 175)), (20, -30)), "Level plate"
    est._commands.append((0.9, (3.0, -1.0)))  # +2 deg of roll sent 0.1 s ago, inside the 0.18 s delay
    expected = [20.0, -30.0]
    expected[est.axes[0]] += est.signs[0] * 175 * 2 * 0.1
    assert np.allclose(est.predict_velocity(1.0, (20, -30), (1.0, -1.0), (175, 175)), expected)
    expected[est.axes[0]] += est.signs[0] * 175 * 2 * 0.08
    assert np.allclose(est.predict_velocity(1.4, (20, -30), (1.0, -1.0), (175, 175)), expected), "Capped at the delay"

    calibrate(900.0, 175.0, level)
    pushes = []
    for cfg.relative_predict in (False, True):
        assert rel.begin(1000.0, spot, maze, 200, (40.0, 100.0), goal, calibrated=True)
        for i in range(12):  # the ball still looks motionless while the first push is in flight
            command = rel.step(1000 + i / 60, spot, spot, (0, 0), 1 / 60)
            rel.estimator.sent(1000 + i / 60, command)
        pushes.append(math.dist(command, pid.neutral_tilt()))
    assert pushes[1] < pushes[0] - 0.5, pushes
    print("[PASS] Level calibration: unknown gain recovered, failure keeps the old level, runs reuse and refine it")
    print("[PASS] Delay prediction: in-flight commands only, weaker push while the first one is not yet visible")


def test_relative_gui_smoke() -> None:
    import tkinter as tk
    from tkinter import ttk
    from src import main as studio
    from src.ui_tk import CapturedFrame

    actuator = MockActuator()
    state = {"frame": True, "ball_x": 250, "reconnects": 0}
    cfg = SystemConfig.load(ROOT / "config/phone_config.json")
    cfg.board.cached_homography = np.eye(3).tolist()
    cfg.board.dynamic_homography = False
    cfg.maze.wall_mode = "otsu"
    cfg.control.failsafe_timeout_ms = 80
    cfg.planner.goal_xy_mm = [155, 110]

    class SyntheticCamera:
        def __init__(self, _source):
            state["reconnects"] += 1
            self.seq = -1
            self.last_t = -math.inf

        def get_latest(self, _last_seq):
            now = time.perf_counter()
            if not state["frame"] or now - self.last_t < 1 / 60:
                return None
            self.seq += 1
            self.last_t = now
            frame = np.full((500, 500, 3), 255, np.uint8)
            cv2.rectangle(frame, (0, 0), (499, 499), (0, 0, 0), 3)
            if state["ball_x"] is not None:
                cv2.circle(frame, (state["ball_x"], 250), 22, (255, 0, 0), -1)
            return CapturedFrame(self.seq, frame, now, now)

        def stop_and_release(self):
            pass

    errors = []
    completed = []

    def widgets(parent):
        for child in parent.winfo_children():
            yield child
            yield from widgets(child)

    def setup(root):
        root.deiconify()
        root.report_callback_exception = lambda _cls, exc, _trace: (errors.append(exc), root.quit())
        elements = list(widgets(root))
        notebook = next(w for w in elements if isinstance(w, ttk.Notebook))
        board = next(w for w in elements if isinstance(w, studio.VideoPane) and w._on_click is not None
                     and w.canvas.bind("<Button-3>"))

        def click(label):
            next(w for w in elements if isinstance(w, (tk.Button, tk.Checkbutton))
                 and w.cget("text") == label).invoke()

        def actions():
            click("Relative mode")
            yield
            click("ARM / PAUSE (r)")
            trim = cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg
            click("Calibrate level")  # needs no start point
            yield
            assert actuator.enabled and actuator.last_cmd != trim
            click("STOP PWM (d / SPACE)")
            yield
            assert not actuator.enabled
            board.canvas.event_generate("<Button-3>", x=board._canvas_w // 2, y=board._canvas_h // 2)
            click("ARM / PAUSE (r)")
            click("Start run")
            yield
            assert actuator.last_cmd == trim, "A run without a calibrated level must not move the plate"
            click("Auto-level")
            yield
            assert actuator.enabled and actuator.last_cmd != (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            click("ARM / PAUSE (r)")
            yield
            assert actuator.enabled and actuator.last_cmd == (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            click("Auto-level")
            yield
            click("STOP PWM (d / SPACE)")
            yield
            assert not actuator.enabled
            click("ARM / PAUSE (r)")
            click("Auto-level")
            yield
            notebook.select(0)
            yield
            assert not actuator.enabled
            notebook.select(1)
            yield
            click("ARM / PAUSE (r)")
            click("Auto-level")
            yield
            assert actuator.last_cmd != (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            click("Apply / Reconnect Cam")
            yield
            assert not actuator.enabled and state["reconnects"] == 2
            click("ARM / PAUSE (r)")
            click("Auto-level")
            yield
            state["ball_x"] = None
            yield
            assert actuator.enabled and actuator.last_cmd == (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            state["ball_x"] = 250
            yield
            assert actuator.last_cmd == (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            click("Auto-level")
            yield
            assert actuator.last_cmd != (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            state["ball_x"] = 6
            yield
            assert actuator.last_cmd == (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            state["ball_x"] = 250
            yield
            click("Auto-level")
            yield
            assert actuator.last_cmd != (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            state["frame"] = False
            yield
            assert actuator.last_cmd == (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
            completed.append(True)

        steps = actions()

        def advance():
            try:
                next(steps)
            except StopIteration:
                root.quit()
            else:
                root.after(180, advance)

        root.after(300, advance)

    with tempfile.TemporaryDirectory() as tmp:
        preset = Path(tmp) / "config" / "test.json"
        cfg.save(preset)
        with patch.object(sys, "argv", ["studio", "--config", str(preset), "--dry-run"]), \
                patch.object(studio, "ThreadedCamera", SyntheticCamera), \
                patch.object(studio, "open_video_source", return_value=None), \
                patch.object(studio, "create_actuator", return_value=actuator), \
                patch.object(studio, "present_window", side_effect=setup):
            studio.main()
        log = next((Path(tmp) / "logs").glob("closedloop_mock_*.csv"))
        with log.open(newline="", encoding="utf-8") as stream:
            relative_rows = [row for row in csv.DictReader(stream) if row["relative_phase"]]
        assert any(row["relative_phase"] == "Level X" and row["cmd_sent"] == "1" for row in relative_rows)
        assert any(row["relative_phase"] == "Failsafe" and row["failsafe"] == "1" for row in relative_rows)
    assert not errors, errors
    assert completed
    print("[PASS] Tk Studio smoke with synthetic frames and MockActuator: pause, PWM stop, tab, reconnect and failsafe")


if __name__ == "__main__":
    test_closed_form_ik()
    test_synthetic_vision_and_planner()
    test_lpf_and_pid()
    test_paper_maze_red_cyan_black_and_trim()
    test_ui_letterbox_mapping()
    test_threaded_camera()
    test_ball_reacquisition_no_velocity_spike()
    test_black_ball_with_black_otsu_walls()
    test_logger_csv_timing_columns()
    test_save_image_unicode()
    test_backlash_compensator()
    test_integral_deadband_and_backlash_failsafe_preserve()
    test_ball_jump_gate()
    test_unified_gui_helpers()
    test_dynamic_homography_roi_tracking()
    test_speckle_filter_and_segment_distance()
    test_carrot_tracker_and_backlash_hysteresis()
    test_smooth_ramp_pid_and_cascade_velocity()
    test_logger_self_describing_metadata()
    test_path_frame_control()
    test_stall_boost()
    test_path_rebound()
    test_goal_recovery()
    test_phone_config_and_camera_compat()
    test_steady_state_kalman()
    test_default_control_replay()
    test_delayed_tilt_feedback()
    test_tilt_feedback_auto_off()
    test_unstick_pulses()
    test_unstick_ball_simulation()
    test_integration_safety_and_bigball_preset()
    test_default_control_replay("426bb46")
    test_relative_level_estimator()
    test_relative_field_and_goal()
    test_level_calibration()
    test_relative_gui_smoke()
    print("\nALL UNIT TESTS PASSED.")
