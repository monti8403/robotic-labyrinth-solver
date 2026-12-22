"""Offline unit tests verifying IK, homography, Otsu maze segmentation,
direction fields, Kalman tracking and calibrated driving with zero hardware.

Usage:
    python tools/run_unit_tests.py
"""

from __future__ import annotations

import csv
import json
import math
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
from src.control import BacklashCompensator, PlateDrive
from src.logger import CSV_COLUMNS, RunLogger
from src.level import GRAVITY_GAIN, LevelEstimator, ROLLING_FRICTION, play_step
from src.planner import DirectionField
from src.relative import RelativeController
from src.ui_vision import count_marker_candidates
from src.ui_tk import ThreadedCamera, compute_letterbox, map_canvas_to_image_xy
from src.vision import (
    BallDetection,
    BallJumpGate,
    MazeMap,
    SteadyStateKalmanFilter,
    VisionPipeline,
    save_image_unicode,
    step_ball_filter,
)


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

    field = DirectionField(maze.occupancy_grid, maze.edt_mm_grid, (175.0, 175.0), cfg.board.width_mm)
    target, _, _ = field.aim(ball.x_mm, ball.y_mm)
    assert field.visible((ball.x_mm, ball.y_mm), target)
    print(f"[PASS] Synthetic CV and direction field: corner error {corner_err:.2f} px")


def test_paper_maze_red_cyan_black_and_trim() -> None:
    cfg = SystemConfig.load(ROOT / "config" / "system_config.json")
    assert cfg.maze.wall_mode in ("hsv", "otsu", "adaptive", "manual_thresh")
    cfg.maze.wall_mode = "hsv"

    # Paper maze with four red markers, cyan walls and a black 14 mm ball.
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

    field = DirectionField(maze.occupancy_grid, maze.edt_mm_grid, (175.0, 165.0), cfg.board.width_mm)
    target, _, _ = field.aim(ball.x_mm, ball.y_mm)
    assert field.visible((ball.x_mm, ball.y_mm), target)

    # 3) Adaptive threshold smoke test on dark-wall synthetic board
    cfg_adapt = SystemConfig()
    cfg_adapt.maze.wall_mode = "adaptive"
    vis_adapt = VisionPipeline(cfg_adapt)
    dark_board = np.full((500, 500, 3), (235, 235, 235), dtype=np.uint8)
    cv2.rectangle(dark_board, (160, 10), (176, 340), (25, 25, 25), -1)
    maze_adapt = vis_adapt.segment_maze(dark_board, mask_out_ball=False)
    assert np.any(maze_adapt.occupancy_grid == 1) and np.any(maze_adapt.occupancy_grid == 0)

    # Software trim and clamp in the Relative command path.
    cfg.control.tilt_max_deg = 2.5
    cfg.control.roll_trim_deg = 0.85
    cfg.control.pitch_trim_deg = -0.60
    cfg.control.backlash_roll_deg = cfg.control.backlash_pitch_deg = 0.0
    drive = PlateDrive(cfg.control)
    rel = RelativeController(drive)
    assert drive.neutral_tilt() == (0.85, -0.60)
    assert rel._command(0.0, 0.0) == drive.neutral_tilt()
    assert all(abs(v) == 2.5 for v in rel._command(20.0, 20.0))
    print(f"[PASS] Paper maze (red/cyan/black), adaptive wall segmentation and trim: ball error {ball_err_mm:.2f} mm")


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
    kalman = SteadyStateKalmanFilter()
    dt = 0.048

    for x_mm in (50.0, 52.5, 55.0):
        _, _, vx, vy = step_ball_filter(kalman, True, x_mm, 50.0, dt)

    # Brief loss (< 500 ms failsafe timeout) for 4 frames while ball rolls 100 mm
    for _ in range(4):
        fx, fy, vx, vy = step_ball_filter(kalman, False, 0.0, 0.0, dt)
        assert vx == 0.0 and vy == 0.0

    # Re-acquire: must reset filter and emit zero velocity instead of ~2000+ mm/s spike
    fx, fy, vx, vy = step_ball_filter(kalman, True, 155.0, 50.0, dt)
    assert abs(fx - 155.0) < 1e-9 and abs(fy - 50.0) < 1e-9
    assert vx == 0.0 and vy == 0.0, f"Expected zero velocity on re-acquisition, got ({vx}, {vy})"

    # Subsequent consecutive frame produces normal finite velocity
    _, _, vx_next, vy_next = step_ball_filter(kalman, True, 157.0, 50.0, dt)
    assert 0.0 < vx_next < 200.0 and abs(vy_next) < 1e-6

    # Large frame gap (> 0.1 s) must also reset velocity
    _, _, vx_gap, vy_gap = step_ball_filter(kalman, True, 180.0, 50.0, 0.40)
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
    print("[PASS] RunLogger CSV timing columns verified")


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

    print("[PASS] BacklashCompensator peak/valley hysteresis")


def test_backlash_failsafe_preserve() -> None:
    cfg = SystemConfig().control
    cfg.backlash_roll_deg, cfg.backlash_pitch_deg = 3.2, 2.8
    cfg.backlash_hysteresis_deg = 0.2
    drive = PlateDrive(cfg)
    rel = RelativeController(drive)
    rel._command(4.0, -4.0)
    roll_dir = drive.backlash_roll.direction
    pitch_dir = drive.backlash_pitch.direction
    assert roll_dir != 0 and pitch_dir != 0
    drive.reset(reset_backlash=False)
    assert drive.backlash_roll.direction == roll_dir and drive.backlash_pitch.direction == pitch_dir
    drive.reset()
    assert drive.backlash_roll.direction == 0 and drive.backlash_pitch.direction == 0
    print("[PASS] Failsafe reset preserves backlash direction")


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
    cfg = SystemConfig()
    mask = np.zeros((300, 400), dtype=np.uint8)
    for cx, cy in ((50, 50), (350, 50), (350, 250), (50, 250)):
        cv2.circle(mask, (cx, cy), 12, 255, -1)
    assert count_marker_candidates(mask, cfg.marker_hsv) == 4
    mask_two = np.zeros((300, 400), dtype=np.uint8)
    for cx, cy in ((50, 50), (350, 250)):
        cv2.circle(mask_two, (cx, cy), 12, 255, -1)
    assert count_marker_candidates(mask_two, cfg.marker_hsv) == 2
    print("[PASS] Unified GUI helpers (marker count) verified")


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


def test_speckle_filter() -> None:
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

    print("[PASS] Wall speckle filter (<35 px^2) verified")


def test_smooth_ramp_backlash() -> None:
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

    print("[PASS] Continuous backlash ramp and jitter rejection")


def test_logger_self_describing_metadata() -> None:
    fields = {
        "backlash_roll_deg": 3.0, "backlash_pitch_deg": 3.1,
        "backlash_hysteresis_deg": 0.5, "backlash_ramp_deg": 3.0,
        "goal_reached": 0, "goal_x_mm": 90.0, "goal_y_mm": 102.0,
        "roll_trim_deg": 1.18, "pitch_trim_deg": 0.63,
        "filter_mode": "kalman", "unstick_state": 1, "unstick_amp_deg": 3.0, "cmd_sent": 1,
        "relative_phase": "To goal", "level_roll_deg": 1.3, "level_pitch_deg": 0.75,
        "level_sd_roll_deg": 0.16, "level_sd_pitch_deg": 0.17,
        "aim_x_mm": 87.0, "aim_y_mm": 99.0, "v_ref_mm_s": 60.0,
    }
    with tempfile.TemporaryDirectory() as tmp:
        logger = RunLogger(tmp, prefix="test_meta")
        logger.log(fields)
        logger.log({**fields, "goal_reached": 1, "relative_phase": "Goal reached"})
        logger.close_and_summarize()
        with logger.csv_path.open("r", encoding="utf-8", newline="") as fp:
            first, final = csv.DictReader(fp)
        assert all(first[key] == str(value) for key, value in fields.items())
        assert final["goal_reached"] == "1" and final["relative_phase"] == "Goal reached"
        arr = np.genfromtxt(str(logger.csv_path), delimiter=",", names=True)
        assert arr.shape == (2,) and float(arr["goal_x_mm"][1]) == 90.0
    print("[PASS] RunLogger metadata round-trip and NumPy CSV parsing")


def test_legacy_preset() -> None:
    path = ROOT / "config" / "bench_COM3_20261213_194149.json"
    old = json.loads(path.read_text(encoding="utf-8"))
    cfg = SystemConfig.load(path)
    assert cfg.control.roll_trim_deg == old["control"]["roll_trim_deg"]
    assert cfg.planner.goal_xy_mm == old["planner"]["goal_xy_mm"]
    saved = asdict(cfg)
    assert any(old[section].keys() - saved[section].keys() for section in saved)
    old["unknown"] = {}
    for section in saved:
        old.setdefault(section, {})["unknown"] = "unused"
    old["maze"].setdefault("wall_hsv", {})["unknown"] = 42
    with tempfile.TemporaryDirectory() as tmp:
        legacy = Path(tmp) / "legacy.json"
        legacy.write_text(json.dumps(old), encoding="utf-8")
        with patch("builtins.print") as output:
            reread = SystemConfig.load(legacy)
        assert asdict(reread) == saved
        output.assert_called_once()
        expected = 1 + sum(len(old[section].keys() - saved[section].keys()) for section in saved) + 1
        assert f"Ignored {expected} unknown config keys" in output.call_args.args[0]
    print("[PASS] Legacy preset loads and reports ignored keys once, including nested wall HSV")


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
    assert phone_cfg.maze.adaptive_c == 15
    bigball_cfg = SystemConfig.load(ROOT / "config" / "phone_bigball_config.json")
    assert bigball_cfg.camera.source == "phone_usb"
    assert bigball_cfg.maze.ball_radius_mm > phone_cfg.maze.ball_radius_mm
    assert phone_cfg.board.cached_homography is None
    assert phone_cfg.board.manual_corners_px is None
    for field_name in (
        "roll_trim_deg",
        "pitch_trim_deg",
        "backlash_roll_deg",
        "backlash_pitch_deg",
    ):
        assert getattr(phone_cfg.control, field_name) == getattr(sys_cfg.control, field_name), field_name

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
    print("[PASS] CameraConfig, phone_config.json, ball-shadow filter verified")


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

    def step(found, elapsed, dt):
        return step_ball_filter(kalman, found, 10 + 35 * elapsed, 3 - 25 * elapsed, dt)

    step(False, t + 0.05, 0.05)
    t += 0.10
    np.testing.assert_allclose(step(True, t, 0.05), (10 + 35 * t, 3 - 25 * t, 35, -25), atol=1e-8)
    for _ in range(2):
        t += 0.04
        step(False, t, 0.04)
    t += 0.04
    assert step(True, t, 0.04) == (10 + 35 * t, 3 - 25 * t, 0.0, 0.0)
    t += 0.12
    assert step(True, t, 0.12) == (10 + 35 * t, 3 - 25 * t, 0.0, 0.0)
    print("[PASS] Steady-state Kalman vs. Riccati at 60 Hz and 48 ms, unbiased ramps and gap handling")


def test_unstick_pulses() -> None:
    cfg = SystemConfig().control
    drive = PlateDrive(cfg)

    def step(x=100.0, y=50.0):
        return drive.update_unstick((x, y), (1.0, 0.0), 0.02)

    phases, amplitudes = [], []
    for frame in range(180):
        overriding = step(y=50.0 + (0.4 if frame % 2 else -0.4))
        state = drive.unstick_state
        assert overriding == bool(state)
        if state == 0:
            continue
        if not phases or phases[-1][0] != state:
            phases.append((state, 0))
            if state == 1:
                amplitudes.append(drive.unstick_amp_deg)
                if len(amplitudes) == 1:
                    assert frame == 15
        phases[-1] = (state, phases[-1][1] + 1)
        if state == 2:
            assert drive.unstick_amp_deg == cfg.unstick_observe_deg
        if len(amplitudes) >= 7:
            break
    assert amplitudes == [3.0, 4.0, 5.0, 5.0, 5.0, 5.0, 5.0]
    assert phases[:-1] == [(1, 10), (2, 15)] * 6 and drive.unstick_failures == 6, phases

    step(x=99.0, y=54.0)
    assert drive.unstick_state == 1, "Lateral and backward displacement cannot release the pulse"
    step(x=101.49)
    assert drive.unstick_state == 1
    assert step(x=101.5) and drive.unstick_state == drive.unstick_failures == 0
    for _ in range(14):
        assert not step(x=101.5)
    for _ in range(15):
        assert not step(x=102.51)
    assert step(x=102.51)
    drive.abort_unstick()
    assert drive.unstick_state == 0 and drive.unstick_amp_deg == 0
    print("[PASS] Unstick timing, 3/4/5 deg escalation, retries, directional release and anchor reset")


def test_unstick_ball_simulation() -> None:
    """Ball breakaway with 150 ms delay and 1 deg rolling resistance."""
    clock_hz = 600
    for update_ticks, command_ticks in ((6, 6), (10, 24)):
        for static_deg in (2.0, 3.0, 4.0):
            drive = PlateDrive(SystemConfig().control)
            commands = deque([0.0] * 90)
            x = v = sent = pending = 0.0
            sent_at = -command_ticks
            for tick in range(15 * clock_hz):
                actual_tilt = commands.popleft()
                pulse_edge = False
                if tick % update_ticks == 0:
                    previous_state = drive.unstick_state
                    overriding = drive.update_unstick((x, 0.0), (1.0, 0.0), update_ticks / clock_hz)
                    pending = drive.unstick_amp_deg if overriding else 2.4
                    pulse_edge = drive.unstick_state != previous_state
                if pulse_edge or tick - sent_at >= command_ticks:
                    sent = pending
                    sent_at = tick
                commands.append(sent)
                if v > 0.0 or actual_tilt > static_deg:
                    v = max(0.0, v + 122.3 * (actual_tilt - 1.0) / clock_hz)
                    x += v / clock_hz
                if x > 1.5:
                    break
            assert x > 1.5, (update_ticks, command_ticks, static_deg)
    print("[PASS] Unstick breaks away with delayed actuation at both command cadences")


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

    est.acquired = list(est.level)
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
    # In a corner drawn too thick the free cell can be more than 10 mm away: use it unless a wall is in between.
    corner = np.ones((50, 50), np.uint8)
    corner[11:40, 11:40] = 0
    corner_edt = cv2.distanceTransform(1 - corner, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * 2
    no_wall, wall = np.zeros((500, 500), np.uint8), np.zeros((500, 500), np.uint8)
    wall[90:95, :] = 255
    assert DirectionField(corner, corner_edt, goal, 100.0, no_wall).aim(14.0, 14.0) is not None
    assert DirectionField(corner, corner_edt, goal, 100.0, wall).aim(14.0, 14.0) is None, "Never across a wall"
    assert DirectionField(corner, corner_edt, goal, 100.0, no_wall).aim(4.0, 4.0) is None, "Too far"
    thick_maze = MazeMap(thick, thick, thick, thick_edt, 0.0)
    near = RelativeController(PlateDrive(SystemConfig().control))
    near.calibration = ((0.0, 0.0), (0.1, 0.1), (175.0, 175.0))
    assert near.begin(0, (25.0, 30.0), thick_maze, 100, (3.0, 30.0), (97.0, 30.0))
    closed = np.ones_like(grid)
    closed[5:20, 5:20] = closed[30:45, 30:45] = 0
    assert not near.begin(0, (25.0, 25.0), MazeMap(closed, closed, closed, closed * 0.0, 0.0), 100,
                          (25.0, 25.0), (75.0, 75.0)), "A goal in a separate area stays rejected"

    cfg = SystemConfig().control
    drive = PlateDrive(cfg)
    rel = RelativeController(drive)
    rel.calibration = ((1.25, 0.75), (0.1, 0.1), (175.0, 175.0))
    assert rel.begin(0, start, maze, 100, start, goal)
    assert rel.step(0.1, start, start, (0, 0), 0.02) != drive.neutral_tilt()
    roll, _ = rel.step(0.2, (25, 45), (25, 45), (0, 40), 0.02)
    assert roll > drive.neutral_tilt()[0]  # positive roll corrects positive Y drift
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
    assert rel.begin(5, start, maze, 100, start, goal, calibrate=True)
    phases = set()
    for i in range(1200):  # motionless ball: rocking must try both axes
        rel.step(5 + i * 0.02, start, start, (0, 0), 0.02)
        phases.add(rel.phase)
    assert phases == {"Level X", "Level Y"}
    rel.step(65, start, start, (0, 0), 0.02)
    assert not rel.active and rel.phase == "Calibration failed" and rel.message
    assert drive.neutral_tilt() == (1.25, 0.75)
    assert rel.begin(66, start, maze, 100, start, goal)
    rel.step(66.01, start, start, (0, 0), 0.02)

    stuck, pushes, idle = (75.0, 60.0), set(), 0
    for i in range(1500):
        command = rel.step(66.02 + i * 0.02, stuck, stuck, (0, 0), 0.02)
        idle += command == drive.neutral_tilt()
        if drive.unstick_state == 1:
            pushes.add(tuple(round(v) for v in drive.unstick_tangent))
    assert rel.active and idle == 0 and drive.unstick_failures > 40
    assert len(pushes) == 4, pushes
    assert rel._pulse_direction((97.0, 60.0), 0.0, -1.0) != (1.0, 0.0), "Never pulse into a wall"
    print("[PASS] Direction field around a corner and inside inflation, live speed, goal latch, dropout, calibration timeout and unlimited pulse retries")


def test_level_calibration() -> None:
    grid = np.zeros((100, 100), np.uint8)
    grid[[0, -1], :] = grid[:, [0, -1]] = 1
    edt = cv2.distanceTransform(1 - grid, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * 2
    maze, spot, goal = MazeMap(grid, grid, grid, edt, 0.0), (100.0, 100.0), (100.0, 160.0)
    cfg = SystemConfig().control
    cfg.backlash_roll_deg = cfg.backlash_pitch_deg = 3.0
    drive = PlateDrive(cfg)
    rel = RelativeController(drive)
    assert not rel.begin(0, spot, maze, 200, spot, goal) and rel.message

    def calibrate(t0, gain, level, stop_s=70.0):
        assert rel.begin(t0, spot, maze, 200, spot, spot, calibrate=True)
        pos, vel, plate, t = np.array(spot), np.zeros(2), drive.neutral_tilt(), t0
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
    assert drive.neutral_tilt() == measured and all(120 < g < 260 for g in gain)

    saved = rel.calibration
    for gain, reason in ((0.0, "Calibration failed"), (175.0, "Failsafe")):
        calibrate(100.0, gain, (-3.0, 3.0), 70.0 if gain == 0 else 4.0)
        if reason == "Failsafe":
            assert rel.active
            rel.step(105.0, spot, spot, (0, 0), 0.02, safe=False)
        assert rel.phase == reason and rel.calibration == saved and drive.neutral_tilt() == measured

    for t0 in (200.0, 300.0):  # every run starts from the saved level, without rocking
        drive.relative_level = (5.0, 5.0)
        assert rel.begin(t0, spot, maze, 200, (40.0, 100.0), goal)
        assert rel.phase == "To start" and drive.neutral_tilt() == measured
        rel.step(t0 + 0.02, (40.0, 100.0), (40.0, 100.0), (0, 0), 0.02)
        assert rel.phase == "To goal"

    def finish(t0, level):
        assert rel.begin(t0, spot, maze, 200, spot, goal)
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
    assert rel.runs_used == 3 and not rel.message and drive.neutral_tilt() == learned[0]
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
    assert rel.begin(1000.0, spot, maze, 200, (40.0, 100.0), goal)
    first = rel.step(1000.0, spot, spot, (0, 0), 1 / 60)
    rel.estimator.sent(1000.0, first)
    for i in range(1, 12):  # the first push has yet to appear in the measured velocity
        command = rel.step(1000 + i / 60, spot, spot, (0, 0), 1 / 60)
        rel.estimator.sent(1000 + i / 60, command)
    assert math.dist(command, drive.neutral_tilt()) < math.dist(first, drive.neutral_tilt()) - 0.5
    print("[PASS] Level calibration: unknown gain recovered, failure keeps the old level, runs reuse and refine it")
    print("[PASS] Delay prediction: in-flight commands only, weaker push while the first one is not yet visible")


def test_studio_window() -> None:
    import argparse
    import customtkinter as ctk
    from serial import SerialException
    from src import main as studio
    from src.ui_tk import CapturedFrame

    actuator = MockActuator()
    fake = {"frame": True, "x": 250, "opened": 0, "camera_error": RuntimeError("No iPhone on the USB cable")}
    cfg = SystemConfig.load(ROOT / "config/phone_config.json")
    cfg.board.cached_homography = np.eye(3).tolist()
    cfg.board.dynamic_homography = False
    cfg.maze.wall_mode = "otsu"
    cfg.planner.goal_xy_mm = [155, 110]
    cfg.control.relative_start_xy_mm = None

    class SyntheticCamera:
        def __init__(self, _source):
            self.seq, self.last_t = -1, -math.inf

        def get_latest(self, _last_seq):
            now = time.perf_counter()
            if not fake["frame"] or now - self.last_t < 1 / 60:
                return None
            self.seq += 1
            self.last_t = now
            frame = np.full((500, 500, 3), 255, np.uint8)
            cv2.rectangle(frame, (0, 0), (499, 499), (0, 0, 0), 3)
            if fake["x"] is not None:
                cv2.circle(frame, (fake["x"], 250), 22, (255, 0, 0), -1)
            return CapturedFrame(self.seq, frame, now, now)

        def stop_and_release(self):
            pass

    def open_source(*_args):
        fake["opened"] += 1
        if fake["camera_error"] is not None:
            raise fake["camera_error"]

    errors = []
    with tempfile.TemporaryDirectory() as tmp, \
            patch.object(studio, "ThreadedCamera", SyntheticCamera), \
            patch.object(studio, "open_video_source", open_source), \
            patch.object(studio, "connect_actuator", lambda *_a: actuator), \
            patch.object(studio, "EnricoESP32Actuator", MockActuator), \
            patch.object(actuator, "poll_ack", return_value=None):
        preset = Path(tmp) / "config" / "test.json"
        cfg.save(preset)
        root = ctk.CTk()
        root.report_callback_exception = lambda _cls, exc, _trace: errors.append(exc)
        app = studio.Studio(root, argparse.Namespace(config=str(preset), dry_run=True, backend=None, port=None,
                                                     camera=None, calibrate=False), cfg)
        root.geometry("+-6000+0")  # off the screen, away from whoever is using the computer
        run, relative, trim = app.run_screen, app.relative, (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
        root.after(1, app.tick)

        def wait(condition, what: str, timeout_s: float = 4.0) -> None:
            end = time.perf_counter() + timeout_s
            while not condition():
                root.update()
                assert not errors, errors
                assert time.perf_counter() < end, f"Timeout: {what} ({app.state})"

        def pause(seconds: float) -> None:
            end = time.perf_counter() + seconds
            wait(lambda: time.perf_counter() >= end, "pause")

        def usable(widget) -> bool:
            return widget.cget("state") == "normal"

        def calibrate() -> None:
            if not app.state.armed:
                run.arm.invoke()
            wait(lambda: usable(run.calibrate), "Calibrate enabled")
            run.calibrate.invoke()
            wait(lambda: actuator.last_cmd != trim, "the plate moves")

        # A missing camera keeps the window open and can be retried.
        wait(lambda: app.state.camera == "missing", "camera error")
        wait(lambda: "No iPhone" in run.detail.cget("text"), "camera error shown")
        assert not usable(run.calibrate) and not usable(run.run)
        fake["camera_error"] = None
        run.retry.invoke()
        wait(lambda: app.state.camera == "ok" and app.state.ball and usable(run.arm), "camera connected")

        # Calibrate needs no start point. Every way of stopping works.
        calibrate()
        run.stop._canvas.event_generate("<ButtonPress-1>")
        wait(lambda: not actuator.enabled and not relative.active, "STOP")
        calibrate()
        root.focus_force()
        root.event_generate("<KeyPress-space>")
        wait(lambda: not actuator.enabled, "SPACE")
        calibrate()
        run.calibrate.invoke()
        wait(lambda: actuator.last_cmd == trim and not relative.active, "cancel")
        assert actuator.enabled, "Cancel holds the plate level with the servos on"
        calibrate()
        app.tabs.set("Vision")
        app.show_screen("Vision")
        wait(lambda: not actuator.enabled, "Vision stops the servos")
        for step in ("Markers", "Top view", "Walls", "Ball"):
            app.vision_screen.select(step)
            with patch.object(app.vision_screen, "show", wraps=app.vision_screen.show) as shown:
                wait(lambda: shown.call_count >= 5, f"{step} is not live")
        app.show_screen("Run")
        calibrate()
        opened = fake["opened"]
        app.connect_camera()
        assert not actuator.enabled
        wait(lambda: fake["opened"] == opened + 1 and app.state.camera == "ok" and app.state.ball, "reconnect")

        # Safety: ball lost, ball at the border, no images.
        for name, value in (("x", None), ("x", 6), ("frame", False)):
            fake.update(frame=True, x=250)
            wait(lambda: app.state.ball and math.dist(app.ball, (110, 110)) < 2, "ball back")
            calibrate()
            fake[name] = value
            wait(lambda: actuator.last_cmd == trim, f"neutral at once with {name}={value}", 0.4)
            wait(lambda: relative.phase == "Failsafe", f"failsafe with {name}={value}")
            assert app.state.notice.startswith("Stopped")
        fake.update(frame=True, x=250)
        wait(lambda: app.state.ball and math.dist(app.ball, (110, 110)) < 2, "ball back")

        # Start run needs a level and a start point, then reaches the goal.
        assert not usable(run.run)
        app.place("start", 250, 250)
        assert SystemConfig.load(preset).control.relative_start_xy_mm == [110.0, 110.0]
        relative.calibration = trim, (0.1, 0.1), (122.0, 122.0)
        wait(lambda: usable(run.run), "Start run enabled")
        run.run.invoke()
        wait(lambda: relative.phase == "To goal", "goal phase")
        fake["x"] = 300  # below the jump gate limit
        pause(0.1)
        fake["x"] = 350
        wait(lambda: relative.phase == "Goal reached", "goal")
        wait(lambda: run.title.cget("text") == "Goal reached", "goal shown")

        # The ESP32 turns off or is unplugged.
        actuator.enabled = False
        wait(lambda: not app.state.armed and "ESP32" in app.state.notice, "disarmed by the board")
        run.arm.invoke()
        with patch.object(actuator, "send_tilt", side_effect=SerialException("unplugged")):
            wait(lambda: app.state.board == "missing" and not app.state.armed, "board lost")
        wait(lambda: run.retry.winfo_ismapped(), "Retry shown")
        run.retry.invoke()
        wait(lambda: app.state.board == "ok", "board back")

        app.close()
        root.destroy()
        log = next((Path(tmp) / "logs").glob("closedloop_mock_*.csv"))
        with log.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        leveling = [row for row in rows if row["relative_phase"] == "Level X"]
        assert {row["cmd_sent"] for row in leveling} == {"0", "1"}, "ACK pacing"
        lost = next(row for row in leveling if row["ball_found"] == "0")
        assert lost["cmd_sent"] == "1" and lost["failsafe"] == "0"
        assert (float(lost["roll_cmd_deg"]), float(lost["pitch_cmd_deg"])) == trim
        assert any(row["goal_reached"] == "1" for row in rows)
    print("[PASS] Studio window: connection errors, stops, failsafes, calibration, run and ESP32 loss")


def test_guide() -> None:
    from src.ui_run import RunState, guide

    ok = dict(camera="ok", board="ok", markers=4, located=True, ball=True, walls=True)
    ready = dict(ok, armed=True, level=(1.0, 0.5), start=True)
    for state, title, actions in (
        (RunState(), "Connecting to the camera", set()),
        (RunState(**dict(ok, camera="missing")), "Camera not connected", {"arm"}),
        (RunState(**dict(ok, located=False)), "Board not located", {"arm"}),
        (RunState(**dict(ok, board="missing")), "ESP32 not connected", set()),
        (RunState(**dict(ok, ball=False)), "Ball not found", {"arm"}),
        (RunState(**ok), "Ready", {"arm"}),
        (RunState(**dict(ready, level=None)), "Calibrate the level", {"arm", "calibrate"}),
        (RunState(**dict(ready, start=False)), "Choose the start", {"arm", "calibrate"}),
        (RunState(**ready), "Ready to run", {"arm", "calibrate", "run"}),
        (RunState(**dict(ready, phase="Level X")), "Calibrating level", {"arm", "calibrate"}),
        (RunState(**dict(ready, phase="To goal")), "Solving the maze", {"arm", "run"}),
    ):
        got = guide(state)
        assert (got[0], got[3]) == (title, actions), (state, got)
    print("[PASS] Run screen guidance for every state")


if __name__ == "__main__":
    test_closed_form_ik()
    test_synthetic_vision_and_planner()
    test_paper_maze_red_cyan_black_and_trim()
    test_ui_letterbox_mapping()
    test_threaded_camera()
    test_ball_reacquisition_no_velocity_spike()
    test_black_ball_with_black_otsu_walls()
    test_logger_csv_timing_columns()
    test_save_image_unicode()
    test_backlash_compensator()
    test_backlash_failsafe_preserve()
    test_ball_jump_gate()
    test_unified_gui_helpers()
    test_dynamic_homography_roi_tracking()
    test_speckle_filter()
    test_smooth_ramp_backlash()
    test_logger_self_describing_metadata()
    test_phone_config_and_camera_compat()
    test_steady_state_kalman()
    test_unstick_pulses()
    test_unstick_ball_simulation()
    test_legacy_preset()
    test_relative_level_estimator()
    test_relative_field_and_goal()
    test_level_calibration()
    test_guide()
    test_studio_window()
    print("\nALL UNIT TESTS PASSED.")
