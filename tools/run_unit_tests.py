"""Offline unit tests verifying IK, homography, Otsu maze segmentation,
100x100 EDT-weighted A*, 1st-order LPF, and dual-axis PID with zero hardware.

Usage:
    python tools/run_unit_tests.py
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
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
from src.ui_tk import ThreadedCamera, compute_letterbox, map_canvas_to_image_xy
from src.vision import FirstOrderLowPassFilter, VisionPipeline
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


if __name__ == "__main__":
    test_closed_form_ik()
    test_synthetic_vision_and_planner()
    test_lpf_and_pid()
    test_paper_maze_red_cyan_black_and_trim()
    test_ui_letterbox_mapping()
    test_threaded_camera()
    print("\nALL UNIT TESTS PASSED.")
