"""Main real-time closed-loop labyrinth solver dashboard with debug overlays,
failsafe watchdog, operational controls, and experimental CSV latency profiling.

Usage:
    python -m src.main --camera 1 --dry-run
    python -m src.main --camera 1 --backend enrico --port COM7
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk
from typing import Any, List, Optional, Tuple

import cv2
import numpy as np

from .actuator import EnricoESP32Actuator, create_actuator
from .config import DEFAULT_CONFIG_PATH, SystemConfig
from .control import CarrotTracker, DecoupledDualPID, WaypointManager
from .logger import RunLogger
from .planner import PlanResult, plan_centerline_astar, point_to_segment_dist_mm
from .relative import GOAL_RADIUS_MM, RelativeController
from .tilt import TiltEstimator
from .ui_calibration import CalibrationTab, count_marker_candidates
from .ui_tk import (
    FONT_MONO,
    FONT_UI,
    THEME,
    Card,
    LegendCard,
    ScrollableSidePanel,
    StatusBanner,
    TelemetryGrid,
    ThreadedCamera,
    VideoPane,
    configure_notebook_style,
    configure_root,
    make_button,
    make_checkbutton,
    make_paned,
    present_window,
)
from .vision import (
    BallJumpGate,
    FirstOrderLowPassFilter,
    MazeMap,
    SteadyStateKalmanFilter,
    VisionPipeline,
    save_image_unicode,
    step_ball_filter,
)


def open_camera(cfg: SystemConfig, camera_override: Optional[int] = None) -> cv2.VideoCapture:
    idx = cfg.camera.index if camera_override is None else camera_override
    api = cv2.CAP_DSHOW if cfg.camera.use_dshow else cv2.CAP_ANY
    last_cap: Optional[cv2.VideoCapture] = None
    for attempt in range(2):
        cap = cv2.VideoCapture(idx, api)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(idx, cv2.CAP_ANY)
        if not cap.isOpened():
            raise RuntimeError(
                f"Could not open webcam at index {idx} (use_dshow={cfg.camera.use_dshow}). "
                "Check USB connection and close other camera apps."
            )
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.camera.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.camera.height)
        if not cfg.camera.auto_exposure:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
            cap.set(cv2.CAP_PROP_EXPOSURE, cfg.camera.exposure)
        for _ in range(5):
            ok, frame = cap.read()
            if ok and frame is not None and float(frame.mean()) >= 1.0:
                return cap
            time.sleep(0.05)
        last_cap = cap
        if attempt == 0:
            print("[WARN] Camera returned black warm-up frames; reopening DirectShow stream...")
            cap.release()
            time.sleep(0.5)
    assert last_cap is not None
    return last_cap


def open_video_source(cfg: SystemConfig, camera_override: Optional[int] = None) -> Any:
    """Open either the USB webcam or iMuninn iPhone stream according to config/CLI."""
    if camera_override is None and cfg.camera.source in ("phone_usb", "phone_wifi"):
        from tools.phone_camera import PhoneCapture

        target = "usb" if cfg.camera.source == "phone_usb" else cfg.camera.phone_address.strip()
        if not target:
            raise RuntimeError("camera.source is 'phone_wifi' but camera.phone_address is empty")
        return PhoneCapture(
            target=target,
            video_format=cfg.camera.phone_format,
            stabilization=cfg.camera.phone_stabilization,
            lens=cfg.camera.phone_lens or None,
        )
    return open_camera(cfg, camera_override)


def is_in_geofence(
    x_mm: float,
    y_mm: float,
    width_mm: float,
    margin_mm: float,
    height_mm: Optional[float] = None,
) -> bool:
    """Return True if (x_mm, y_mm) is strictly inside the safe border margin."""
    if margin_mm <= 0.0:
        return True
    h_mm = width_mm if height_mm is None else height_mm
    return (margin_mm <= x_mm <= (width_mm - margin_mm)) and (margin_mm <= y_mm <= (h_mm - margin_mm))


def main() -> None:
    parser = argparse.ArgumentParser(description="Autonomous Robotic Labyrinth Solver (Closed-Loop)")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None)
    parser.add_argument("--phone", type=str, default=None, help="iMuninn phone target: 'usb' or IP address")
    parser.add_argument("--phone-format", type=str, default=None, help="iMuninn format WxH@fps, e.g. 1440x1080@60")
    parser.add_argument("--backend", type=str, default=None, choices=["enrico", "zephyr", "mock"])
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--dry-run", action="store_true", help="Force MockActuator (no serial hardware)")
    parser.add_argument("--open-plate", action="store_true", help="Start in open-plate PID mode (M3)")
    parser.add_argument("--calibrate", action="store_true", help="Open directly on Tab 1 (Vision & Maze Calibration)")
    parser.add_argument(
        "--geofence-mm",
        type=float,
        default=None,
        help="Geofence border margin in mm (0 disables; defaults to config in --open-plate, 5.0 in maze mode)",
    )
    args = parser.parse_args()

    cfg = SystemConfig.load(args.config)
    if args.camera is not None:
        cfg.camera.source = "webcam"
        cfg.camera.index = args.camera
    elif args.phone is not None:
        if args.phone.lower() == "usb":
            cfg.camera.source = "phone_usb"
        else:
            cfg.camera.source = "phone_wifi"
            cfg.camera.phone_address = args.phone
    if args.phone_format is not None:
        cfg.camera.phone_format = args.phone_format
    backend = "mock" if args.dry_run else (args.backend or cfg.actuator.backend)
    port = args.port or cfg.actuator.port

    vision = VisionPipeline(cfg)
    jump_gate = BallJumpGate(max_jump_mm=cfg.filter.max_jump_mm)

    def make_ball_filter(mode: str) -> FirstOrderLowPassFilter | SteadyStateKalmanFilter:
        if mode == "kalman":
            return SteadyStateKalmanFilter(cfg.filter.kalman_sigma_r_mm, cfg.filter.kalman_sigma_a_mm_s2)
        if mode != "ema":
            raise ValueError(f"Unknown filter mode: {mode}")
        return FirstOrderLowPassFilter(cutoff_hz=cfg.filter.lpf_cutoff_hz)

    lpf = make_ball_filter(cfg.filter.mode)
    tilt_estimator = TiltEstimator(cfg.board)
    pid = DecoupledDualPID(cfg.control)
    if args.open_plate:
        cfg.control.relative_mode = False
    relative = RelativeController(pid)
    wp_mgr = WaypointManager(acceptance_radius_mm=cfg.planner.acceptance_radius_mm)
    carrot = CarrotTracker(
        lookahead_mm=cfg.planner.lookahead_mm,
        acceptance_radius_mm=cfg.planner.acceptance_radius_mm,
    )
    actuator = create_actuator(backend=backend, port=port, baud=cfg.actuator.baud)

    logs_dir = Path(args.config).resolve().parent.parent / "logs"
    logger = RunLogger(logs_dir=logs_dir, prefix=f"closedloop_{backend}")

    if backend != "mock":
        print(f"[INFO] Connecting actuator '{backend}' on {port}...")
        actuator.connect()
        print("[INFO] Actuator connected (starts PWM OFF; press 'r' to arm, 'd'/SPACE to stop PWM).")

    print(f"[INFO] Opening camera source={cfg.camera.source} (backend={backend}, port={port})...")
    cam_holder: List[Optional[ThreadedCamera]] = [ThreadedCamera(open_video_source(cfg, args.camera))]

    maze_map: Optional[MazeMap] = None
    cached_wall_tint: Optional[np.ndarray] = None
    cached_edt_color: Optional[np.ndarray] = None
    plan: Optional[PlanResult] = None
    plan_lock = threading.Lock()
    plan_gen = 0
    plan_in_progress = False
    pending_plan: Optional[Tuple[int, PlanResult, float, Tuple[float, float], Tuple[float, float]]] = None
    vision_dirty = False

    pwm_active = False
    control_active = False
    geofence_mm = (
        float(args.geofence_mm)
        if args.geofence_mm is not None
        else (cfg.control.geofence_margin_mm if args.open_plate else 5.0)
    )
    last_ball_seen_t = time.perf_counter()
    seq_counter = 0
    goal_mm: Tuple[float, float] = (
        (cfg.board.width_mm * 0.5, cfg.board.height_mm * 0.5)
        if args.open_plate
        else (float(cfg.planner.goal_xy_mm[0]), float(cfg.planner.goal_xy_mm[1]))
    )
    latest_frame: Optional[np.ndarray] = None
    latest_rect: Optional[np.ndarray] = None
    last_frame_seq = -1
    ui_dirty = False

    last_ball_found = False
    prev_ball_found = False
    last_fx = 0.0
    last_fy = 0.0
    last_vx = 0.0
    last_vy = 0.0
    last_roll_cmd, last_pitch_cmd = pid.neutral_tilt()
    last_base_cmd: Optional[Tuple[float, float]] = None
    last_tilt_ref = (0.0, 0.0)
    tilt_measured: Optional[Tuple[float, float]] = None
    tilt_status = "Waiting for camera frame"
    last_cap_ms = 0.0
    last_proc_ms = 0.0
    last_ack_rtt_ms = -1.0
    last_fps = 0.0
    last_failsafe = 0
    last_geofence_tripped = False
    last_dyn_h_status = "STATIC"
    offpath_since_t: Optional[float] = None
    last_auto_replan_t = 0.0
    last_replan_pos: Optional[Tuple[float, float]] = None
    last_tracked_wp_idx = -1
    solver_toast_text = ""
    solver_toast_tone = "accent"
    solver_toast_until = 0.0

    root = tk.Tk()
    configure_root(root, f"Robotic Labyrinth Studio ({backend}:{port})", "1380x860", (920, 600), defer_show=True)
    configure_notebook_style(root)

    notebook = ttk.Notebook(root, style="Dark.TNotebook")
    notebook.pack(fill=tk.BOTH, expand=True)
    calib_frame = tk.Frame(notebook, bg=THEME["bg"])
    solver_frame = tk.Frame(notebook, bg=THEME["bg"])
    notebook.add(calib_frame, text="  1. Calibration (Vision & Maze)  ")
    notebook.add(solver_frame, text="  2. Solver (M3 Open-Plate / M4 Maze)  ")

    paned = make_paned(solver_frame, orient=tk.HORIZONTAL)
    paned.pack(fill=tk.BOTH, expand=True)

    open_plate_var = tk.BooleanVar(value=args.open_plate)
    dyn_h_var = tk.BooleanVar(value=cfg.board.dynamic_homography)
    carrot_var = tk.BooleanVar(value=cfg.planner.use_carrot)
    path_frame_var = tk.BooleanVar(value=cfg.control.path_frame_control)
    kalman_var = tk.BooleanVar(value=cfg.filter.mode == "kalman")
    tilt_feedback_var = tk.BooleanVar(value=False)
    unstick_var = tk.BooleanVar(value=cfg.control.unstick_pulses)
    relative_var = tk.BooleanVar(value=cfg.control.relative_mode)
    predict_var = tk.BooleanVar(value=cfg.control.relative_predict)
    relative_speed_var = tk.StringVar(value=str(cfg.control.relative_speed_mm_s))
    edt_var = tk.BooleanVar(value=False)
    gf_var = tk.BooleanVar(value=geofence_mm > 0.0)

    def _solver_toast(text: str, tone: str = "accent", duration_s: float = 3.0) -> None:
        nonlocal solver_toast_text, solver_toast_tone, solver_toast_until, ui_dirty
        solver_toast_text = text
        solver_toast_tone = tone
        solver_toast_until = time.perf_counter() + duration_s
        ui_dirty = True

    def _invalidate_maze_and_plan() -> None:
        nonlocal maze_map, cached_wall_tint, cached_edt_color, plan, plan_gen, plan_in_progress, pending_plan, ui_dirty, last_replan_pos
        cancel_relative()
        cancel_unstick()
        maze_map = None
        cached_wall_tint = None
        cached_edt_color = None
        plan_gen += 1
        plan = None
        plan_in_progress = False
        last_replan_pos = None
        with plan_lock:
            pending_plan = None
        wp_mgr.set_waypoints([])
        carrot.set_path([])
        ui_dirty = True

    def _on_calib_vision_changed() -> None:
        nonlocal vision_dirty
        vision_dirty = True

    def _save_all_config() -> None:
        cfg.save(args.config)
        print(f"[SAVED] Configuration saved to {args.config}")
        _solver_toast("CONFIG SAVED", "green", 2.5)

    def _cache_maze_overlays(m: MazeMap) -> None:
        nonlocal cached_wall_tint, cached_edt_color
        h_px, w_px = m.walls_bin_px.shape[:2]
        wall_tint = np.zeros((h_px, w_px, 3), dtype=np.uint8)
        wall_tint[m.walls_bin_px > 0] = (0, 0, 180)
        cached_wall_tint = wall_tint
        edt_norm = cv2.normalize(m.edt_mm_grid, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        cached_edt_color = cv2.applyColorMap(
            cv2.resize(edt_norm, (cfg.board.rectified_w_px, cfg.board.rectified_h_px)), cv2.COLORMAP_VIRIDIS
        )

    def _launch_astar_async(
        gen: int,
        m: MazeMap,
        start_mm: Tuple[float, float],
        target_mm: Tuple[float, float],
        rect_snapshot: np.ndarray,
    ) -> None:
        nonlocal plan_in_progress
        plan_in_progress = True

        def _worker() -> None:
            nonlocal pending_plan
            t_plan0 = time.perf_counter()
            res = plan_centerline_astar(
                m.occupancy_grid,
                m.edt_mm_grid,
                start_mm=start_mm,
                goal_mm=target_mm,
                board_mm=cfg.board.width_mm,
                edt_weight=cfg.planner.edt_weight,
                los_min_clearance_mm=cfg.planner.los_min_clearance_mm,
            )
            plan_ms = (time.perf_counter() - t_plan0) * 1000.0
            with plan_lock:
                pending_plan = (gen, res, plan_ms, start_mm, target_mm)
            if res.success:
                wps_rounded = [[round(wx, 2), round(wy, 2)] for wx, wy in res.waypoints_mm]
                try:
                    save_image_unicode(logs_dir / "last_rectified_clean.png", rect_snapshot)
                    save_image_unicode(logs_dir / "last_walls_bin.png", m.walls_bin_px)
                    (logs_dir / "last_maze_export.json").write_text(
                        json.dumps(
                            {
                                "board_width_mm": cfg.board.width_mm,
                                "board_height_mm": cfg.board.height_mm,
                                "grid_shape": list(m.occupancy_grid.shape),
                                "start_mm": [round(start_mm[0], 2), round(start_mm[1], 2)],
                                "goal_mm": [round(target_mm[0], 2), round(target_mm[1], 2)],
                                "waypoints_mm": wps_rounded,
                            },
                            indent=2,
                        ),
                        encoding="utf-8",
                    )
                except OSError as exc:
                    print(f"[WARN] Failed to export maze snapshot: {exc}")

        threading.Thread(target=_worker, name="AStarPlanner", daemon=True).start()

    def render_hud_and_ui() -> None:
        is_open_plate = open_plate_var.get()
        use_carrot_now = (not is_open_plate) and carrot_var.get()
        mode_tag = (
            f"OPEN-PLATE ({cfg.control.controller_mode})"
            if is_open_plate
            else f"MAZE ({'CARROT' if use_carrot_now else 'WP'} | {cfg.control.controller_mode})"
        )
        if cfg.control.relative_mode:
            mode_tag = f"RELATIVE | {relative.phase}"
        if latest_rect is not None:
            hud = latest_rect.copy()
            if (not is_open_plate) and edt_var.get() and cached_edt_color is not None:
                hud = cv2.addWeighted(hud, 0.55, cached_edt_color, 0.45, 0)
            elif (not is_open_plate) and cached_wall_tint is not None:
                hud = cv2.addWeighted(hud, 0.85, cached_wall_tint, 0.35, 0)

            ppm = cfg.board.px_per_mm
            if gf_var.get() and geofence_mm > 0.0:
                gm_px = int(round(geofence_mm * ppm))
                cv2.rectangle(
                    hud,
                    (gm_px, gm_px),
                    (cfg.board.rectified_w_px - 1 - gm_px, cfg.board.rectified_h_px - 1 - gm_px),
                    (0, 200, 255),
                    1,
                )
            if cfg.control.relative_mode:
                cv2.circle(hud, tuple(round(v * ppm) for v in goal_mm), round(GOAL_RADIUS_MM * ppm), (0, 255, 255), 1)
                if cfg.control.relative_start_xy_mm is not None:
                    cv2.drawMarker(hud, tuple(round(v * ppm) for v in cfg.control.relative_start_xy_mm), (255, 180, 0))
                if relative.aim_xy is not None:
                    cv2.line(hud, (round(last_fx * ppm), round(last_fy * ppm)),
                             tuple(round(v * ppm) for v in relative.aim_xy), (255, 200, 0), 2)
            elif plan is not None and plan.success:
                if use_carrot_now and carrot.path_mm:
                    dense_px = [(int(round(px * ppm)), int(round(py * ppm))) for px, py in carrot.path_mm]
                    for p1, p2 in zip(dense_px[:-1], dense_px[1:]):
                        cv2.line(hud, p1, p2, (255, 160, 0), 2)
                    g_end = dense_px[-1]
                    cv2.circle(hud, g_end, int(round(cfg.planner.acceptance_radius_mm * ppm)), (0, 255, 255), 1)
                    if carrot.active_target is not None:
                        cx_px = int(round(carrot.active_target[0] * ppm))
                        cy_px = int(round(carrot.active_target[1] * ppm))
                        if last_ball_found:
                            bx_px, by_px = int(round(last_fx * ppm)), int(round(last_fy * ppm))
                            line_col = (0, 255, 255) if carrot.has_path_los else (0, 0, 255)
                            cv2.line(hud, (bx_px, by_px), (cx_px, cy_px), line_col, 2 if not carrot.has_path_los else 1)
                        cv2.circle(hud, (cx_px, cy_px), 6, (0, 255, 255), -1)
                        cv2.circle(hud, (cx_px, cy_px), 9, (0, 200, 255), 1)
                else:
                    pts_px = [(int(round(wx * ppm)), int(round(wy * ppm))) for wx, wy in plan.waypoints_mm]
                    for p1, p2 in zip(pts_px[:-1], pts_px[1:]):
                        cv2.line(hud, p1, p2, (255, 160, 0), 2)
                    for i, pt in enumerate(pts_px):
                        col = (0, 255, 255) if i == wp_mgr.idx else (0, 120, 255)
                        cv2.circle(hud, pt, 5, col, -1)
                        if i == wp_mgr.idx:
                            cv2.circle(hud, pt, int(round(cfg.planner.acceptance_radius_mm * ppm)), (0, 255, 255), 1)

            gx, gy = int(round(goal_mm[0] * ppm)), int(round(goal_mm[1] * ppm))
            cv2.drawMarker(hud, (gx, gy), (255, 0, 255), cv2.MARKER_STAR, 14, 2)
            if last_ball_found:
                bx, by = int(round(last_fx * ppm)), int(round(last_fy * ppm))
                cv2.circle(hud, (bx, by), 7, (0, 255, 0), 2)
                cv2.arrowedLine(hud, (bx, by), (int(bx + last_vx * 0.15), int(by + last_vy * 0.15)), (0, 255, 0), 2)

            video_pane.set_subtitle(f"{cfg.board.width_mm:.0f}x{cfg.board.height_mm:.0f} mm | {last_fps:.1f} FPS")
            video_pane.update_frame(hud)

        now = time.perf_counter()
        goal_reached_now = carrot.goal_reached if use_carrot_now else wp_mgr.goal_reached
        status = "PWM OFF" if not pwm_active else ("ACTIVE" if control_active else "HOLD")
        if last_geofence_tripped:
            status += " [GEOFENCE]"
        elif last_failsafe:
            status += " [FAILSAFE]"
        elif plan_in_progress:
            status += " [PLANNING]"
        elif goal_reached_now and not is_open_plate:
            status += " [GOAL]"

        if now < solver_toast_until and solver_toast_text:
            banner.set(f"{status} | {solver_toast_text}", solver_toast_tone)
        else:
            tone = "muted" if not pwm_active else ("red" if last_failsafe else ("green" if control_active else "accent"))
            banner.set(status, tone)

        telemetry.set("FPS", f"{last_fps:.1f}")
        telemetry.set("Capture Wait", f"{last_cap_ms:.1f} ms")
        telemetry.set("PC Processing", f"{last_proc_ms:.2f} ms")
        telemetry.set("ACK RTT", f"{last_ack_rtt_ms:.1f} ms" if last_ack_rtt_ms >= 0 else "--")
        telemetry.set("Command (R / P)", f"{last_roll_cmd:+.2f}° / {last_pitch_cmd:+.2f}°")
        telemetry.set("Trim (R / P)", f"{cfg.control.roll_trim_deg:+.2f}° / {cfg.control.pitch_trim_deg:+.2f}°")
        telemetry.set("Ball (x, y)", f"{last_fx:.1f}, {last_fy:.1f} mm" if last_ball_found else "NOT FOUND")
        telemetry.set("Velocity", f"{last_vx:+.1f}, {last_vy:+.1f} mm/s" if last_ball_found else "--")
        if use_carrot_now:
            wp_txt = (
                f"{carrot.progress_pct:.0f}% (L={cfg.planner.lookahead_mm:.0f}mm, e={carrot.cross_track_err_mm:.0f}mm)"
                if carrot.path_mm
                else "--"
            )
        else:
            wp_txt = f"{wp_mgr.idx}/{max(0, len(wp_mgr.waypoints) - 1)}" if wp_mgr.waypoints else "--"
        telemetry.set("Waypoint", wp_txt)
        telemetry.set("Dynamic H", last_dyn_h_status)
        telemetry.set("Tilt measured (R / P)", tilt_text(tilt_measured) if tilt_measured is not None else tilt_status)
        telemetry.set("Tilt reference", tilt_text(last_tilt_ref))
        telemetry.set("Tilt correction", tilt_text(pid.tilt_correction))
        pulse = ("Idle", "Pulse", "Observe")[pid.unstick_state]
        telemetry.set("Unstick", f"{pulse} {pid.unstick_amp_deg:.1f}°" if pid.unstick_state else pulse)
        telemetry.set("Solver Mode", mode_tag)
        est = relative.estimator if cfg.control.relative_mode and pid.relative_level is not None else None
        telemetry.set("Level / SD (R / P)", f"{tilt_text(pid.neutral_tilt())} / {tilt_text(est.sd)}" if est else "--")

    def tilt_text(angles: Tuple[float, float]) -> str:
        return f"{angles[0]:+.2f}° / {angles[1]:+.2f}°"

    def on_board_click(ix: int, iy: int) -> None:
        nonlocal goal_mm, plan, plan_gen, plan_in_progress, pending_plan, ui_dirty, last_replan_pos
        cancel_unstick()
        cancel_relative()
        is_open_plate = open_plate_var.get()
        gx_mm = ix * cfg.board.mm_per_px
        gy_mm = iy * cfg.board.mm_per_px
        if is_open_plate and gf_var.get() and geofence_mm > 0.0:
            m = geofence_mm
            gx_mm = max(m, min(cfg.board.width_mm - m, gx_mm))
            gy_mm = max(m, min(cfg.board.height_mm - m, gy_mm))
        goal_mm = (gx_mm, gy_mm)
        plan_gen += 1
        plan = None
        plan_in_progress = False
        last_replan_pos = None
        with plan_lock:
            pending_plan = None
        if is_open_plate and last_ball_found:
            plan = PlanResult(
                success=True,
                path_cells=[],
                waypoints_mm=[(last_fx, last_fy), goal_mm],
                expanded_nodes=0,
                path_mm=[(last_fx, last_fy), goal_mm],
            )
            wp_mgr.set_waypoints(plan.waypoints_mm)
            carrot.set_path(plan.path_mm)
            print(f"[INFO] Open-plate target set to ({goal_mm[0]:.1f}, {goal_mm[1]:.1f}) mm.")
        elif not cfg.control.relative_mode and (not is_open_plate) and maze_map is not None and last_ball_found and latest_rect is not None:
            _launch_astar_async(plan_gen, maze_map, (last_fx, last_fy), goal_mm, latest_rect.copy())
        ui_dirty = True
        if latest_rect is not None:
            render_hud_and_ui()

    def on_board_right_click(ix: int, iy: int) -> None:
        if cfg.control.relative_mode:
            cancel_relative()
            cfg.control.relative_start_xy_mm = [ix * cfg.board.mm_per_px, iy * cfg.board.mm_per_px]
            _solver_toast("START SET", "green")

    video_pane = VideoPane(
        paned,
        "Rectified Closed-Loop View",
        "Click board to set Goal",
        on_click=on_board_click,
        on_right_click=on_board_right_click,
    )
    side = ScrollableSidePanel(paned, width=390)
    paned.add(video_pane, stretch="always", minsize=460)
    paned.add(side, stretch="never", minsize=330)

    banner = StatusBanner(side.body, "PWM OFF")
    tel_card = Card(side.body, "Live Telemetry")
    telemetry = TelemetryGrid(
        tel_card.body,
        [
            "FPS",
            "Capture Wait",
            "PC Processing",
            "ACK RTT",
            "Command (R / P)",
            "Trim (R / P)",
            "Ball (x, y)",
            "Velocity",
            "Waypoint",
            "Dynamic H",
            "Tilt measured (R / P)",
            "Tilt reference",
            "Tilt correction",
            "Unstick",
            "Solver Mode",
            "Level / SD (R / P)",
        ],
    )

    def mark_dirty() -> None:
        nonlocal ui_dirty
        ui_dirty = True

    def cancel_unstick() -> None:
        nonlocal last_roll_cmd, last_pitch_cmd, last_base_cmd, last_tilt_ref
        if pid.abort_unstick():
            last_roll_cmd, last_pitch_cmd = pid.neutral_tilt()
            last_base_cmd, last_tilt_ref = None, (0.0, 0.0)
            send_tilt_command((last_roll_cmd, last_pitch_cmd), time.perf_counter(), urgent=True)

    def cancel_relative() -> None:
        if relative.active:
            relative.cancel()
            send_tilt_command(pid.neutral_tilt(), time.perf_counter(), urgent=True)
            mark_dirty()

    def stop_pwm() -> None:
        nonlocal pwm_active, control_active, prev_ball_found
        pwm_active = False
        control_active = False
        prev_ball_found = False
        if cfg.control.relative_mode and relative.active:
            relative.cancel()
        actuator.stop()
        pid.reset()
        if isinstance(lpf, SteadyStateKalmanFilter):
            lpf.reset()
        jump_gate.reset()
        mark_dirty()
        print("[STOP PWM] Servos stopped / disarmed.")

    def arm_or_pause() -> None:
        nonlocal pwm_active, control_active, prev_ball_found, last_sent_command
        if not pwm_active:
            if actuator.enable():
                pwm_active = True
                control_active = True
                last_sent_command = None
                prev_ball_found = False
                pid.reset()
                if isinstance(lpf, SteadyStateKalmanFilter):
                    lpf.reset()
                jump_gate.reset()
                mark_dirty()
                print("[INFO] PWM ARMED & closed-loop PID ACTIVE (press 'r' to pause in HOLD, 'd'/SPACE for PWM OFF).")
            else:
                _solver_toast("FAILED TO ENABLE ACTUATOR", "red", 3.0)
                print("[WARN] Failed to enable actuator.")
        elif control_active:
            control_active = False
            prev_ball_found = False
            cancel_relative()
            cancel_unstick()
            pid.reset()
            if isinstance(lpf, SteadyStateKalmanFilter):
                lpf.reset()
            jump_gate.reset()
            mark_dirty()
            print("[INFO] Closed-loop PID PAUSED (HOLDING level trim with PWM ON).")
        else:
            control_active = True
            prev_ball_found = False
            pid.reset()
            if isinstance(lpf, SteadyStateKalmanFilter):
                lpf.reset()
            jump_gate.reset()
            mark_dirty()
            print("[INFO] Closed-loop PID RESUMED.")

    def reconnect_camera() -> Tuple[bool, str]:
        nonlocal last_frame_seq, latest_frame, latest_rect, t_capture_prev
        nonlocal tilt_estimator, tilt_measured, tilt_status
        if pwm_active:
            stop_pwm()
        if cam_holder[0] is not None:
            cam_holder[0].stop_and_release()
            cam_holder[0] = None
        last_frame_seq = -1
        t_capture_prev = None
        latest_frame = None
        latest_rect = None
        if isinstance(lpf, SteadyStateKalmanFilter):
            lpf.reset()
        tilt_estimator = TiltEstimator(cfg.board)
        tilt_measured, tilt_status = None, "Waiting for camera frame"
        _invalidate_maze_and_plan()
        try:
            new_cap = open_video_source(cfg, None)
            cam_holder[0] = ThreadedCamera(new_cap)
            is_phone = cfg.camera.source != "webcam"
            calib_tab.sync_camera_ui(is_phone=is_phone, locked=False)
            mark_dirty()
            desc = f"{cfg.camera.source} {cfg.camera.phone_format if is_phone else cfg.camera.index}"
            print(f"[INFO] Camera reconnected cleanly ({desc}).")
            return True, f"CAM READY ({desc})"
        except Exception as exc:
            print(f"[WARN] Camera reconnect failed: {exc}")
            calib_tab.sync_camera_ui(is_phone=False, locked=False)
            mark_dirty()
            return False, f"CAM ERR: {exc}"

    def toggle_phone_locks(locked: bool) -> Tuple[bool, str]:
        cam = cam_holder[0]
        if cam is None or not hasattr(cam._cap, "set_camera_locks"):
            return False, "NO PHONE STREAM"
        try:
            return cam._cap.set_camera_locks(locked)
        except Exception as exc:
            return False, f"LOCK ERR: {exc}"

    def recalibrate_h() -> None:
        if latest_frame is None:
            _solver_toast("NO CAMERA FRAME YET", "amber", 3.0)
            return
        corners, mask = vision.detect_colored_markers(latest_frame)
        if corners is not None:
            vision.compute_homography(corners)
            cfg.save(args.config)
            _invalidate_maze_and_plan()
            _solver_toast("H UPDATED & SAVED", "green", 3.0)
            print("[INFO] Homography updated & saved.")
        else:
            n_found = count_marker_candidates(mask, cfg.marker_hsv)
            _solver_toast(f"H FAILED ({n_found}/4 markers) — use Calibration tab", "amber", 4.0)
            print(f"[WARN] Could not detect 4 valid colored markers ({n_found}/4 found). Use Tab 1 Calibration (4-Click H).")

    def resegment_maze() -> None:
        nonlocal maze_map, plan, plan_gen, plan_in_progress, pending_plan
        if open_plate_var.get() or latest_rect is None:
            return
        cancel_relative()
        cancel_unstick()
        maze_map = vision.segment_maze(latest_rect, mask_out_ball=True)
        _cache_maze_overlays(maze_map)
        plan_gen += 1
        plan = None
        plan_in_progress = False
        with plan_lock:
            pending_plan = None
        mark_dirty()
        _solver_toast(f"MAZE RE-SEGMENTED ({cfg.maze.wall_mode})", "accent", 2.5)
        print(f"[INFO] Maze re-segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")

    def toggle_geofence() -> None:
        nonlocal geofence_mm
        if gf_var.get() and geofence_mm <= 0.0:
            geofence_mm = cfg.control.geofence_margin_mm if cfg.control.geofence_margin_mm > 0.0 else 18.0
        mark_dirty()
        print(f"[INFO] Geofence {'ON' if gf_var.get() else 'OFF'} ({geofence_mm:.1f} mm).")

    def toggle_open_plate() -> None:
        nonlocal geofence_mm, goal_mm
        is_open = open_plate_var.get()
        if args.geofence_mm is None:
            geofence_mm = cfg.control.geofence_margin_mm if is_open else 5.0
            gf_var.set(geofence_mm > 0.0)
        if is_open:
            if cfg.control.relative_mode:
                relative_var.set(False)
                toggle_relative()
            goal_mm = (cfg.board.width_mm * 0.5, cfg.board.height_mm * 0.5)
            reseg_btn.configure(state=tk.DISABLED)
        else:
            goal_mm = (float(cfg.planner.goal_xy_mm[0]), float(cfg.planner.goal_xy_mm[1]))
            reseg_btn.configure(state=tk.NORMAL)
        _invalidate_maze_and_plan()
        _solver_toast("OPEN-PLATE MODE" if is_open else "MAZE SOLVER MODE", "accent", 2.5)

    def nudge_trim(axis: str, delta: float) -> None:
        if axis == "roll":
            cfg.control.roll_trim_deg = round(cfg.control.roll_trim_deg + delta, 2)
        else:
            cfg.control.pitch_trim_deg = round(cfg.control.pitch_trim_deg + delta, 2)
        mark_dirty()
        _solver_toast(
            f"TRIM R={cfg.control.roll_trim_deg:+.2f}° P={cfg.control.pitch_trim_deg:+.2f}°",
            "accent",
            2.5,
        )

    ctrl_card = Card(side.body, "Operational Controls")
    r1 = tk.Frame(ctrl_card.body, bg=THEME["card"])
    r1.pack(fill=tk.X, pady=(0, 4))
    make_button(r1, "ARM / PAUSE (r)", arm_or_pause, bg=THEME["green_dark"], fg="#ECFDF5").pack(
        side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
    )
    make_button(r1, "STOP PWM (d / SPACE)", stop_pwm, bg=THEME["red_dark"], fg="#FEF2F2").pack(
        side=tk.LEFT, fill=tk.X, expand=True
    )
    r2 = tk.Frame(ctrl_card.body, bg=THEME["card"])
    r2.pack(fill=tk.X, pady=(0, 4))
    make_button(r2, "Recalibrate H (c)", recalibrate_h).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    reseg_btn = make_button(r2, "Re-segment Maze (m)", resegment_maze)
    reseg_btn.pack(side=tk.LEFT, fill=tk.X, expand=True)
    if args.open_plate:
        reseg_btn.configure(state=tk.DISABLED)

    r3 = tk.Frame(ctrl_card.body, bg=THEME["card"])
    r3.pack(fill=tk.X, pady=(0, 4))
    make_button(r3, "Save Config (s)", _save_all_config, bg=THEME["accent"], fg="#0B1220").pack(
        side=tk.LEFT, fill=tk.X, expand=True
    )

    def toggle_dyn_h() -> None:
        cfg.board.dynamic_homography = bool(dyn_h_var.get())
        mark_dirty()
        _solver_toast("DYNAMIC H(t) ON" if cfg.board.dynamic_homography else "STATIC H0", "accent", 2.0)

    def toggle_carrot() -> None:
        cancel_unstick()
        cfg.planner.use_carrot = bool(carrot_var.get())
        if cfg.planner.use_carrot:
            carrot.resync_full_path()
        mark_dirty()
        _solver_toast("TRACKER: CARROT (dense A*)" if cfg.planner.use_carrot else "TRACKER: WAYPOINTS", "accent", 2.5)
        print(f"[INFO] Path tracker switched to {'CARROT (L=' + str(cfg.planner.lookahead_mm) + ' mm)' if cfg.planner.use_carrot else 'WAYPOINTS'}.")

    def toggle_path_frame() -> None:
        cancel_unstick()
        cfg.control.path_frame_control = bool(path_frame_var.get())
        pid.sync_from_config()
        pid.reset(reset_backlash=False)
        mark_dirty()
        _solver_toast(
            f"PATH-FRAME ON (v_min={cfg.control.v_min_mm_s:.0f}, RollFF={cfg.control.rolling_ff_deg:.1f}°)"
            if cfg.control.path_frame_control
            else "PATH-FRAME OFF (2D x/y cascade)",
            "accent",
            2.5,
        )
        print(
            f"[INFO] Path-frame control -> {cfg.control.path_frame_control} "
            f"(v_min={cfg.control.v_min_mm_s:.0f} mm/s, rolling_ff={cfg.control.rolling_ff_deg:.1f} deg, "
            f"cross_db={cfg.control.cross_deadband_mm:.1f} mm, brake_zone={cfg.control.goal_brake_zone_mm:.0f} mm)."
        )

    def toggle_kalman() -> None:
        nonlocal lpf
        mode = "kalman" if kalman_var.get() else "ema"
        try:
            lpf = make_ball_filter(mode)
        except ValueError as exc:
            kalman_var.set(cfg.filter.mode == "kalman")
            _solver_toast(str(exc), "amber")
            return
        cfg.filter.mode = mode
        mark_dirty()

    def toggle_tilt_feedback() -> None:
        if cfg.control.relative_mode:
            tilt_feedback_var.set(False)
            return
        if tilt_feedback_var.get():
            reason = "Waiting for camera frame" if latest_frame is None else tilt_estimator.status(
                (latest_frame.shape[1], latest_frame.shape[0])
            )
            if reason:
                tilt_feedback_var.set(False)
                _solver_toast(f"TILT FEEDBACK UNAVAILABLE | {reason}", "amber")
                return
        pid.tilt_feedback = tilt_feedback_var.get()
        mark_dirty()

    def toggle_unstick() -> None:
        if not cfg.control.relative_mode:
            cancel_unstick()
        cfg.control.unstick_pulses = unstick_var.get()
        mark_dirty()

    def toggle_relative() -> None:
        nonlocal control_active
        if relative_var.get() and open_plate_var.get():
            relative_var.set(False)
            _solver_toast("Relative mode requires Maze mode", "amber")
            return
        cancel_relative()
        if pwm_active:
            control_active = False
        cfg.control.relative_mode = relative_var.get()
        pid.tilt_feedback = False
        tilt_feedback_var.set(False)
        pid.reset()
        _invalidate_maze_and_plan()

    def start_relative(toast: str, *, calibrate: bool = False, calibrated: bool = False) -> None:
        nonlocal control_active
        if not cfg.control.relative_mode or not pwm_active or not last_ball_found or last_failsafe or maze_map is None:
            _solver_toast("Enable Relative mode, arm PWM and place the ball in the open area", "amber")
            return
        ball = (last_fx, last_fy)
        start = ball if calibrate else cfg.control.relative_start_xy_mm
        if start is None:
            _solver_toast("Right-click the board to set the start", "amber")
            return
        cancel_relative()
        if relative.begin(last_capture_started, ball, maze_map, cfg.board.width_mm,
                          tuple(start), ball if calibrate else goal_mm, last_sent_command,
                          calibrate=calibrate, calibrated=calibrated):
            control_active = True
            _solver_toast(toast, "green")
        else:
            _solver_toast(relative.message, "amber")

    def toggle_predict() -> None:
        cfg.control.relative_predict = predict_var.get()
        mark_dirty()

    def apply_relative_speed(*_args) -> None:
        try:
            speed = float(relative_speed_var.get())
        except ValueError:
            return
        if math.isfinite(speed) and speed > 0:
            cfg.control.relative_speed_mm_s = speed

    make_checkbutton(ctrl_card.body, "Dynamic H(t) per-frame tracking", dyn_h_var, toggle_dyn_h).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Carrot Pure Pursuit (dense A*)", carrot_var, toggle_carrot).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Path-Frame Control (v_min + quiet cross)", path_frame_var, toggle_path_frame).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Open-Plate Mode (M3, ignore walls)", open_plate_var, toggle_open_plate).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Show EDT Clearance Heatmap (e)", edt_var, mark_dirty).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Enable Border Geofence (g)", gf_var, toggle_geofence).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Kalman filter", kalman_var, toggle_kalman).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Tilt feedback", tilt_feedback_var, toggle_tilt_feedback).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Unstick pulses", unstick_var, toggle_unstick).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Relative mode", relative_var, toggle_relative).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Delay prediction (Start run)", predict_var, toggle_predict).pack(fill=tk.X)
    rel_row = tk.Frame(ctrl_card.body, bg=THEME["card"])
    rel_row.pack(fill=tk.X)
    make_button(rel_row, "Calibrate level",
                lambda: start_relative("CALIBRATING LEVEL", calibrate=True)).pack(side=tk.LEFT)
    make_button(rel_row, "Start run", lambda: start_relative("RUN STARTED", calibrated=True)).pack(side=tk.LEFT)
    make_button(rel_row, "Auto-level", lambda: start_relative("AUTO-LEVEL STARTED")).pack(side=tk.LEFT)
    rel_row = tk.Frame(ctrl_card.body, bg=THEME["card"])
    rel_row.pack(fill=tk.X)
    tk.Label(rel_row, text="Speed (mm/s)", bg=THEME["card"], fg=THEME["fg"]).pack(side=tk.LEFT)
    tk.Entry(rel_row, textvariable=relative_speed_var, width=6).pack(side=tk.LEFT)
    relative_speed_var.trace_add("write", apply_relative_speed)

    # Quick Bench Tuning Card (trim +/-0.1 deg + live acceptance radius, backlash & integral limit)
    tune_card = Card(side.body, "Quick Bench Tuning")
    tr1 = tk.Frame(tune_card.body, bg=THEME["card"])
    tr1.pack(fill=tk.X, pady=(0, 4))
    make_button(tr1, "Roll -0.1°", lambda: nudge_trim("roll", -0.1)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
    make_button(tr1, "Roll +0.1°", lambda: nudge_trim("roll", +0.1)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))
    make_button(tr1, "Pitch -0.1°", lambda: nudge_trim("pitch", -0.1)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
    make_button(tr1, "Pitch +0.1°", lambda: nudge_trim("pitch", +0.1)).pack(side=tk.LEFT, fill=tk.X, expand=True)

    # Controller mode selector (3 live-selectable control laws for A/B/C bench testing)
    ctrl_mode_row = tk.Frame(tune_card.body, bg=THEME["card"])
    ctrl_mode_row.pack(fill=tk.X, pady=(0, 5))
    ctrl_mode_btns: dict[str, tk.Button] = {}

    def set_controller_mode(mode_key: str) -> None:
        cancel_unstick()
        cfg.control.controller_mode = mode_key
        pid.sync_from_config()
        pid.reset(reset_backlash=False)
        for k, btn in ctrl_mode_btns.items():
            if k == mode_key:
                btn.configure(bg=THEME["accent"], fg="#0B1220")
            else:
                btn.configure(bg=THEME["card_hover"], fg=THEME["fg"])
        mark_dirty()
        _solver_toast(f"CTRL: {mode_key.upper()}", "accent", 2.5)
        print(
            f"[INFO] Controller mode -> {mode_key} "
            f"(ramp={pid.backlash_roll.ramp_deg:.2f} deg, hyst={cfg.control.backlash_hysteresis_deg:.2f} deg, "
            f"v_max={cfg.control.cascade_v_max_mm_s:.0f} mm/s)."
        )

    for key, label in (
        ("classic_pid", "Classic PID"),
        ("smooth_pid", "Smooth PID"),
        ("cascade_vel", "Cascade Vel"),
    ):
        b = make_button(ctrl_mode_row, label, lambda k=key: set_controller_mode(k))
        b.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        ctrl_mode_btns[key] = b
    for k, btn in ctrl_mode_btns.items():
        if k == cfg.control.controller_mode:
            btn.configure(bg=THEME["accent"], fg="#0B1220")

    accept_var = tk.StringVar(value=f"{cfg.planner.acceptance_radius_mm:.1f}")
    lookahead_var = tk.StringVar(value=f"{cfg.planner.lookahead_mm:.1f}")
    backlash_r_var = tk.StringVar(value=f"{cfg.control.backlash_roll_deg:.2f}")
    backlash_p_var = tk.StringVar(value=f"{cfg.control.backlash_pitch_deg:.2f}")
    hyst_var = tk.StringVar(value=f"{cfg.control.backlash_hysteresis_deg:.2f}")
    ramp_var = tk.StringVar(value=f"{cfg.control.backlash_ramp_deg:.2f}")
    vmax_var = tk.StringVar(value=f"{cfg.control.cascade_v_max_mm_s:.0f}")
    roll_ff_var = tk.StringVar(value=f"{cfg.control.rolling_ff_deg:.1f}")
    int_lim_var = tk.StringVar(value=f"{cfg.control.integral_limit:.0f}")

    for row_fields in (
        (("Accept[mm]", accept_var), ("Carrot L[mm]", lookahead_var), ("IntLim", int_lim_var)),
        (("BkR[°]", backlash_r_var), ("BkP[°]", backlash_p_var), ("BkHyst[°]", hyst_var)),
        (("BkRamp[°]", ramp_var), ("Vmax[mm/s]", vmax_var), ("RollFF[°]", roll_ff_var)),
    ):
        er = tk.Frame(tune_card.body, bg=THEME["card"])
        er.pack(fill=tk.X, pady=(2, 3))
        for lbl_txt, var in row_fields:
            cell = tk.Frame(er, bg=THEME["card"])
            cell.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
            tk.Label(cell, text=lbl_txt, bg=THEME["card"], fg=THEME["muted"], font=FONT_UI).pack(anchor="w")
            tk.Entry(
                cell,
                textvariable=var,
                width=6,
                bg=THEME["panel"],
                fg=THEME["fg"],
                insertbackground=THEME["fg"],
                relief="flat",
                font=FONT_MONO,
            ).pack(fill=tk.X)

    def apply_bench_tuning() -> None:
        try:
            acc = max(1.0, float(accept_var.get().strip()))
            look = max(5.0, float(lookahead_var.get().strip()))
            bkr = max(0.0, float(backlash_r_var.get().strip()))
            bkp = max(0.0, float(backlash_p_var.get().strip()))
            hyst = max(0.05, float(hyst_var.get().strip()))
            ramp = max(0.0, float(ramp_var.get().strip()))
            vmax = max(10.0, float(vmax_var.get().strip()))
            rff = max(0.0, float(roll_ff_var.get().strip()))
            ilim = max(0.0, float(int_lim_var.get().strip()))
        except ValueError:
            _solver_toast("INVALID NUMBER", "red", 2.5)
            return
        cfg.planner.acceptance_radius_mm = round(acc, 2)
        cfg.planner.lookahead_mm = round(look, 1)
        cfg.control.backlash_roll_deg = round(bkr, 2)
        cfg.control.backlash_pitch_deg = round(bkp, 2)
        cfg.control.backlash_hysteresis_deg = round(hyst, 2)
        cfg.control.backlash_ramp_deg = round(ramp, 2)
        cfg.control.cascade_v_max_mm_s = round(vmax, 1)
        cfg.control.rolling_ff_deg = round(rff, 2)
        cfg.control.integral_limit = round(ilim, 1)
        wp_mgr.acceptance_radius_mm = cfg.planner.acceptance_radius_mm
        carrot.acceptance_radius_mm = cfg.planner.acceptance_radius_mm
        carrot.lookahead_mm = cfg.planner.lookahead_mm
        pid.sync_from_config()
        accept_var.set(f"{cfg.planner.acceptance_radius_mm:.1f}")
        lookahead_var.set(f"{cfg.planner.lookahead_mm:.1f}")
        backlash_r_var.set(f"{cfg.control.backlash_roll_deg:.2f}")
        backlash_p_var.set(f"{cfg.control.backlash_pitch_deg:.2f}")
        hyst_var.set(f"{cfg.control.backlash_hysteresis_deg:.2f}")
        ramp_var.set(f"{cfg.control.backlash_ramp_deg:.2f}")
        vmax_var.set(f"{cfg.control.cascade_v_max_mm_s:.0f}")
        roll_ff_var.set(f"{cfg.control.rolling_ff_deg:.1f}")
        int_lim_var.set(f"{cfg.control.integral_limit:.0f}")
        mark_dirty()
        _solver_toast(f"APPLIED ({cfg.control.controller_mode} Rmp={ramp:.1f} V={vmax:.0f} RFF={rff:.1f})", "green", 3.0)
        print(
            f"[INFO] Applied live tuning ({cfg.control.controller_mode}, path_frame={cfg.control.path_frame_control}): "
            f"accept={acc:.1f} mm, lookahead={look:.1f} mm, backlash=({bkr:.2f}, {bkp:.2f}) deg, "
            f"hyst={hyst:.2f}, ramp={ramp:.2f}, v_max={vmax:.0f}, roll_ff={rff:.2f}, int_lim={ilim:.0f}."
        )

    make_button(tune_card.body, "Apply Live Tuning", apply_bench_tuning, bg=THEME["card_hover"]).pack(fill=tk.X)

    LegendCard(
        side.body,
        color_items=(
            (THEME["green"], "Filtered ball centroid & velocity vector"),
            (THEME["accent"], "Cost-weighted A* centerline path"),
            ("#FACC15", "Active waypoint & acceptance radius / Geofence"),
            ("#FB923C", "Pruned path inflection waypoints"),
            (THEME["magenta"], "Goal target (Click anywhere on board to move)"),
            (THEME["red"], "Segmented walls (or Viridis EDT when 'e' is ON)"),
        ),
        shortcut_items=(
            ("r", "Arm PWM / Pause PID (HOLD trim)"),
            ("d / SPACE", "Emergency STOP PWM"),
            ("Click", "Set Goal & replan A*"),
            ("c / m / s", "Recalibrate H / Re-segment / Save"),
            ("e / g", "Toggle EDT heatmap / Geofence"),
            ("q / ESC", "Quit & save CSV benchmark"),
        ),
    )

    calib_tab = CalibrationTab(
        calib_frame,
        cfg=cfg,
        vision=vision,
        on_save=_save_all_config,
        on_vision_changed=_on_calib_vision_changed,
        on_reconnect_cam=reconnect_camera,
        on_toggle_phone_locks=toggle_phone_locks,
    )
    calib_tab.sync_camera_ui(is_phone=(cfg.camera.source != "webcam"), locked=False)

    # Start on Tab 1 (Calibration) if --calibrate or no H yet, else Tab 2 (Solver)
    initial_tab = 0 if (args.calibrate or vision.H is None) else 1
    notebook.select(initial_tab)

    def active_tab_index() -> int:
        try:
            return int(notebook.index(notebook.select()))
        except Exception:
            return 1

    def on_tab_changed(_event: tk.Event) -> None:  # type: ignore[type-arg]
        nonlocal vision_dirty
        idx = active_tab_index()
        if idx == 0:
            if pwm_active:
                stop_pwm()
            calib_tab.ui_dirty = True
        else:
            if vision_dirty:
                vision_dirty = False
                _invalidate_maze_and_plan()
            mark_dirty()

    notebook.bind("<<NotebookTabChanged>>", on_tab_changed)

    running = True
    t_start = time.perf_counter()
    t_prev = t_start
    last_capture_started = t_start
    t_capture_prev: Optional[float] = None

    def on_close() -> None:
        nonlocal running
        running = False
        root.quit()

    def on_key(event: tk.Event) -> Optional[str]:  # type: ignore[type-arg]
        if event.keysym == "space":
            stop_pwm()
            return "break"
        focused = root.focus_get()
        if isinstance(focused, (tk.Entry, tk.Spinbox)):
            if event.keysym == "Escape":
                root.focus_set()
                return "break"
            if event.keysym == "Return":
                apply_bench_tuning()
                root.focus_set()
                return "break"
            return None
        if event.keysym == "Escape" or event.char == "q":
            on_close()
            return "break"
        ch = event.char
        if active_tab_index() == 0:
            if calib_tab.handle_key(ch):
                return "break"
            return None
        if ch == "d":
            stop_pwm()
        elif ch == "r":
            arm_or_pause()
        elif ch == "c":
            recalibrate_h()
        elif ch == "m":
            resegment_maze()
        elif ch == "s":
            _save_all_config()
        elif ch == "e":
            edt_var.set(not edt_var.get())
            mark_dirty()
        elif ch == "g":
            gf_var.set(not gf_var.get())
            toggle_geofence()
        return None

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.bind("<KeyPress>", on_key)

    HUD_MIN_INTERVAL_S = 1.0 / 30.0
    UART_INFLIGHT_TIMEOUT_S = 0.060
    last_hud_render_t = 0.0
    last_calib_render_t = 0.0
    pending_ack_rtt_ms = -1.0
    in_flight_seq: Optional[int] = None
    last_uart_send_t = 0.0
    last_sent_command: Optional[Tuple[float, float]] = None

    def send_tilt_command(command: Tuple[float, float], now: float, *, urgent: bool = False) -> bool:
        nonlocal seq_counter, in_flight_seq, last_uart_send_t, last_sent_command
        if not pwm_active:
            return False
        use_pacing = isinstance(actuator, EnricoESP32Actuator) and cfg.actuator.use_seq_ack
        if use_pacing and not urgent and in_flight_seq is not None and now - last_uart_send_t < UART_INFLIGHT_TIMEOUT_S:
            return False
        seq = None
        if cfg.actuator.use_seq_ack:
            seq_counter += 1
            seq = seq_counter
        actuator.send_tilt(*command, seq=seq)
        if cfg.control.relative_mode:
            last_sent_command = tuple(round(v, 2) for v in command) if isinstance(actuator, EnricoESP32Actuator) else command
        last_uart_send_t = time.perf_counter()
        if use_pacing:
            in_flight_seq = seq
        return True

    def apply_tilt_feedback(
        reference: Optional[Tuple[float, float]], command: Tuple[float, float], dt_s: float, *, integrate: bool
    ) -> Tuple[float, float]:
        was_enabled = pid.tilt_feedback
        command = pid.apply_tilt_feedback(reference, command, tilt_measured, dt_s, integrate=integrate)
        if was_enabled and not pid.tilt_feedback:
            tilt_feedback_var.set(False)
            _solver_toast(f"TILT FEEDBACK OFF | {pid.tilt_feedback_fault}", "amber")
        return command

    def tick() -> None:
        nonlocal t_prev, t_capture_prev, last_capture_started, maze_map, plan, plan_in_progress, pending_plan, plan_gen
        nonlocal last_ball_seen_t, latest_frame, latest_rect
        nonlocal last_frame_seq, ui_dirty, last_ball_found, prev_ball_found, last_fx, last_fy, last_vx, last_vy
        nonlocal last_roll_cmd, last_pitch_cmd, last_cap_ms, last_proc_ms, last_ack_rtt_ms, last_fps
        nonlocal last_base_cmd, last_tilt_ref, tilt_measured, tilt_status
        nonlocal last_failsafe, last_geofence_tripped, last_dyn_h_status
        nonlocal offpath_since_t, last_auto_replan_t, last_replan_pos, last_tracked_wp_idx
        nonlocal last_hud_render_t, last_calib_render_t, pending_ack_rtt_ms, in_flight_seq

        if not running:
            return

        if pwm_active:
            ack = actuator.poll_ack()
            if ack is not None:
                pending_ack_rtt_ms = ack.rtt_ms
                last_ack_rtt_ms = ack.rtt_ms
                if in_flight_seq is not None and ack.seq >= in_flight_seq:
                    in_flight_seq = None
        else:
            in_flight_seq = None

        tab_idx = active_tab_index()
        is_open_plate = open_plate_var.get()

        done_plan = None
        with plan_lock:
            if pending_plan is not None:
                done_plan = pending_plan
                pending_plan = None
        if done_plan is not None:
            gen, res, plan_ms, _s_mm, target_mm = done_plan
            plan_in_progress = False
            if gen == plan_gen:
                plan = res
                if res.success:
                    wp_mgr.set_waypoints(res.waypoints_mm)
                    carrot.set_path(res.path_mm if res.path_mm else res.waypoints_mm)
                    wps_rounded = [(round(wx, 2), round(wy, 2)) for wx, wy in res.waypoints_mm]
                    print(
                        f"[INFO] A* solved in {plan_ms:.2f} ms ({res.expanded_nodes} nodes, "
                        f"{len(res.path_mm)} dense pts, {len(res.waypoints_mm)} wps)."
                    )
                    print(f"[INFO] Waypoints (mm): {wps_rounded}")
                else:
                    _solver_toast("A* NO PATH — adjust Goal or Wall Mode", "amber", 3.5)
                    print(f"[WARN] A* found no path to goal {target_mm} ({plan_ms:.2f} ms).")
                ui_dirty = True

        captured = cam_holder[0].get_latest(last_frame_seq) if cam_holder[0] is not None else None
        if captured is None:
            now_idle = time.perf_counter()
            if now_idle - t_prev > 0.1 and relative.active:
                relative.cancel("Failsafe")
                send_tilt_command(pid.neutral_tilt(), now_idle, urgent=True)
                ui_dirty = True
            if now_idle - t_prev > 0.1 and pid.unstick_state:
                cancel_unstick()
                ui_dirty = True
            if pid.tilt_feedback and pid.tilt_missing_s + now_idle - t_prev > 0.5 + 1e-12:
                tilt_measured, tilt_status = None, "Camera frame missing"
                apply_tilt_feedback(None, pid.neutral_tilt(), now_idle - t_prev, integrate=False)
            if tab_idx == 0 and calib_tab.ui_dirty:
                calib_tab.ui_dirty = False
                last_calib_render_t = now_idle
                calib_tab.render(None, last_fps)
            elif tab_idx == 1 and ui_dirty:
                ui_dirty = False
                last_hud_render_t = now_idle
                render_hud_and_ui()
            if running:
                root.after(1, tick)
            return

        if relative.active and captured.seq != last_frame_seq + 1 and relative.estimator is not None:
            relative.estimator.interrupt()
        last_frame_seq = captured.seq
        last_capture_started = captured.t_start
        interval = captured.t_end - t_prev
        if captured.capture_time_s is not None and t_capture_prev is not None:
            interval = captured.capture_time_s - t_capture_prev
        dt_s = max(1e-4, interval)
        t_prev = captured.t_end
        t_capture_prev = captured.capture_time_s
        last_fps = 1.0 / dt_s

        frame = vision.undistort(captured.frame)
        latest_frame = frame

        if tab_idx == 0:
            now_calib = time.perf_counter()
            if calib_tab.ui_dirty or (now_calib - last_calib_render_t) >= HUD_MIN_INTERVAL_S:
                calib_tab.ui_dirty = False
                last_calib_render_t = now_calib
                calib_tab.render(frame, last_fps)
            else:
                calib_tab.latest_frame = frame
            if running:
                root.after(1, tick)
            return

        was_ui_dirty = ui_dirty
        ui_dirty = False
        t1 = time.perf_counter()
        cap_ms = captured.capture_ms

        h_updated = False
        if dyn_h_var.get():
            h_updated, h_n = vision.update_dynamic_homography(frame)
            last_dyn_h_status = f"LOCKED ({h_n}/4)" if h_updated else f"HOLD ({h_n}/4)"
        else:
            last_dyn_h_status = "STATIC"

        tilt_measured = None
        calibration_issue = tilt_estimator.status((frame.shape[1], frame.shape[0]))
        if calibration_issue is None and h_updated:
            tilt_measured = tilt_estimator.measure(vision._last_corners_px)
        tilt_status = calibration_issue or ("Need 4 fresh markers" if dyn_h_var.get() else "Dynamic H is off")

        if vision.H is None:
            corners, _ = vision.detect_colored_markers(frame)
            if corners is not None:
                vision.compute_homography(corners)
                print("[INFO] Homography calibrated automatically from 4 colored markers.")
            else:
                cancel_relative()
                cancel_unstick()
                if pid.tilt_feedback or any(pid.tilt_correction):
                    apply_tilt_feedback(None, pid.neutral_tilt(), dt_s, integrate=False)
                telemetry.set("Tilt measured (R / P)", tilt_status)
                vis = frame.copy()
                cv2.putText(
                    vis,
                    "No Homography! Switch to Tab 1 (Calibration) for 4-Click H",
                    (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 0, 255),
                    2,
                )
                video_pane.update_frame(vis)
                banner.set("NO HOMOGRAPHY — USE CALIBRATION TAB", "red")
                if running:
                    root.after(1, tick)
                return

        rect = vision.rectify(frame)
        latest_rect = rect
        t2 = time.perf_counter()

        if (not is_open_plate) and maze_map is None:
            maze_map = vision.segment_maze(rect, mask_out_ball=True)
            _cache_maze_overlays(maze_map)
            print(f"[INFO] Maze segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")

        t_ball_start = time.perf_counter()
        raw_det, _ = vision.detect_ball(rect)
        det = jump_gate.filter(raw_det)
        t3 = time.perf_counter()

        unstick_before = pid.unstick_state
        failures_before = pid.unstick_failures
        unstick_limit_before = pid.unstick_limit_hit
        pulse_interrupted = False
        dropout_command = (last_roll_cmd, last_pitch_cmd)
        if det.found:
            last_ball_seen_t = t3
        else:
            dropout_command = pid.ball_dropout_tilt(dropout_command)
            pulse_interrupted = bool(unstick_before)
        fx, fy, vx, vy = step_ball_filter(lpf, det.found, det.x_mm, det.y_mm, dt_s, prev_ball_found)
        prev_ball_found = det.found
        t4 = time.perf_counter()

        if not cfg.control.relative_mode and plan is None and det.found and not plan_in_progress:
            if is_open_plate:
                plan = PlanResult(
                    success=True,
                    path_cells=[],
                    waypoints_mm=[(fx, fy), goal_mm],
                    expanded_nodes=0,
                    path_mm=[(fx, fy), goal_mm],
                )
                wp_mgr.set_waypoints(plan.waypoints_mm)
                carrot.set_path(plan.path_mm)
                print(f"[INFO] Open-plate target set to ({goal_mm[0]:.1f}, {goal_mm[1]:.1f}) mm.")
            elif maze_map is not None:
                _launch_astar_async(plan_gen, maze_map, (fx, fy), goal_mm, rect.copy())

        use_carrot_now = (not cfg.control.relative_mode) and (not is_open_plate) and carrot_var.get()
        tracker_goal_reached = carrot.goal_reached if use_carrot_now else wp_mgr.goal_reached
        tracker_has_target = (carrot.active_target is not None) if use_carrot_now else (wp_mgr.active_waypoint is not None)

        # Smart Maze Auto-Replan: rescue ball if it overshoots off-path (>25 mm) OR is separated from
        # the active path by a wall (has_path_los=False, e.g. dead-end pocket) for 1.2 s.
        # Never wipe the integral while the ball has clean LOS on-path overcoming static friction.
        replan_event = 0
        wall_blocked = False
        if (
            not cfg.control.relative_mode
            and pwm_active
            and control_active
            and (not is_open_plate)
            and det.found
            and (not tracker_goal_reached)
            and (not plan_in_progress)
            and maze_map is not None
            and tracker_has_target
        ):
            if use_carrot_now:
                seg_dist = carrot.cross_track_err_mm if carrot._initialized else 0.0
                wall_blocked = carrot._initialized and (not carrot.has_path_los)
            else:
                if wp_mgr.idx != last_tracked_wp_idx:
                    last_tracked_wp_idx = wp_mgr.idx
                    offpath_since_t = None
                awx, awy = wp_mgr.active_waypoint  # type: ignore[misc]
                prev_wp = wp_mgr.waypoints[max(0, wp_mgr.idx - 1)]
                seg_dist = point_to_segment_dist_mm(fx, fy, prev_wp[0], prev_wp[1], awx, awy)
                wall_blocked = not CarrotTracker._has_free_los_mm(
                    fx, fy, awx, awy, maze_map.occupancy_grid, cfg.board.width_mm
                )

            if seg_dist > 25.0 or wall_blocked:
                if offpath_since_t is None:
                    offpath_since_t = t4
            elif (not use_carrot_now) or carrot._initialized:
                offpath_since_t = None
                last_replan_pos = None

            already_replanned_here = (
                last_replan_pos is not None
                and math.hypot(fx - last_replan_pos[0], fy - last_replan_pos[1]) < 15.0
                and seg_dist <= 25.0
            )
            if (
                offpath_since_t is not None
                and (not already_replanned_here)
                and (t4 - offpath_since_t) >= 1.2
                and (t4 - last_auto_replan_t) >= 2.5
            ):
                last_auto_replan_t = t4
                last_replan_pos = (fx, fy)
                offpath_since_t = None
                plan_gen += 1
                replan_event = 1
                pulse_interrupted = pid.abort_unstick()
                if seg_dist > 25.0:
                    pid.reset(reset_backlash=False)
                _launch_astar_async(plan_gen, maze_map, (fx, fy), goal_mm, rect.copy())
                reason = "wall-blocked" if wall_blocked else f"off-path {seg_dist:.0f} mm"
                _solver_toast(f"AUTO-REPLAN ({reason})", "amber", 2.5)
                print(f"[INFO] Auto-replanning A* from ({fx:.1f}, {fy:.1f}) mm: {reason}.")
        else:
            offpath_since_t = None

        failsafe = 0
        geofence_tripped = False
        roll_cmd, pitch_cmd = pid.neutral_tilt()
        base_cmd = None
        tilt_ref = (0.0, 0.0)
        u_along_deg, u_cross_deg = 0.0, 0.0
        stall_boost = False
        active_wp = carrot.active_target if use_carrot_now else wp_mgr.active_waypoint
        lost_ms = (t4 - last_ball_seen_t) * 1000.0
        active_margin = geofence_mm if gf_var.get() else 0.0
        in_safe_zone = (not det.found) or is_in_geofence(fx, fy, cfg.board.width_mm, active_margin, cfg.board.height_mm)
        relative_phase_before = relative.phase

        if lost_ms > cfg.control.failsafe_timeout_ms:
            failsafe = 1
            if relative.active:
                relative.cancel("Failsafe")
            pid.reset(reset_backlash=False)
            lpf.reset()
            jump_gate.reset()
            prev_ball_found = False
            roll_cmd, pitch_cmd = pid.neutral_tilt()
        elif not in_safe_zone:
            failsafe = 1
            geofence_tripped = True
            if relative.active:
                relative.cancel("Failsafe")
            pid.reset(reset_backlash=False)
            if isinstance(lpf, SteadyStateKalmanFilter):
                lpf.reset()
            jump_gate.reset()
            prev_ball_found = False
            roll_cmd, pitch_cmd = pid.neutral_tilt()
        elif cfg.control.relative_mode:
            if pwm_active and control_active:
                roll_cmd, pitch_cmd = relative.step(
                    captured.t_start, (det.x_mm, det.y_mm), (det.x_mm, det.y_mm), (vx, vy), dt_s, det.found,
                )
                if relative.phase != relative_phase_before or relative.message and relative.message != solver_toast_text:
                    if relative.message:
                        _solver_toast(relative.message, "amber", 5.0)
                        if relative.phase != relative_phase_before:
                            print(f"[WARN] {relative.message}")
                    elif relative.phase == "Goal reached":
                        learned = ""
                        if relative.runs_used:
                            level, sd, _gain = relative.calibration
                            learned = f" | level {tilt_text(level)} from {relative.runs_used} runs"
                            print(f"[INFO] Level learned from {relative.runs_used} runs: roll/pitch {tilt_text(level)}, "
                                  f"SD {tilt_text(sd)}.")
                        _solver_toast("GOAL REACHED" + learned, "green", 3.5)
                    elif relative.phase == "Level calibrated":
                        level, sd, gain = relative.calibration
                        _solver_toast(f"LEVEL SAVED {tilt_text(level)} | press Start run", "green", 5.0)
                        print(f"[INFO] Level calibrated in {relative.acquire_time:.1f} s: roll/pitch {tilt_text(level)}, "
                              f"SD {tilt_text(sd)}, gain {gain[0]:.0f}/{gain[1]:.0f} mm/s2 per deg.")
            active_wp = relative.aim_xy
        elif det.found and active_wp is not None:
            if use_carrot_now:
                was_goal_reached = carrot.goal_reached
                occ = maze_map.occupancy_grid if maze_map is not None else None
                active_wp = carrot.update(fx, fy, occupancy_grid=occ, board_width_mm=cfg.board.width_mm)
                now_goal_reached = carrot.goal_reached
            else:
                was_goal_reached = wp_mgr.goal_reached
                active_wp = wp_mgr.update(fx, fy)
                now_goal_reached = wp_mgr.goal_reached
            if (not was_goal_reached) and now_goal_reached and (not is_open_plate):
                _solver_toast("GOAL REACHED — holding with PID", "green", 3.5)
                print(f"[INFO] GOAL REACHED at ({fx:.1f}, {fy:.1f}) mm — holding goal with PID.")
            elif was_goal_reached and not now_goal_reached and use_carrot_now:
                _solver_toast("GOAL LOST — tracking path", "amber", 2.5)
            if active_wp is not None:
                park_v = float(getattr(cfg.control, "goal_park_speed_mm_s", 25.0))
                if now_goal_reached and (not is_open_plate) and park_v > 0.0 and math.hypot(vx, vy) < park_v:
                    pid.abort_unstick()
                    roll_cmd, pitch_cmd = pid.neutral_tilt()
                    tilt_ref, base_cmd = (0.0, 0.0), None
                    u_along_deg, u_cross_deg = 0.0, 0.0
                else:
                    path_tan = carrot.tangent_at(carrot.progress_s) if use_carrot_now else None
                    rem_mm = carrot.remaining_length_mm if use_carrot_now else None
                    straight_ok = carrot.is_straight_ahead(20.0) if use_carrot_now else False
                    los_ok = carrot.has_path_los if use_carrot_now else (not wall_blocked)
                    out = pid.update(
                        active_wp,
                        (fx, fy),
                        (vx, vy),
                        dt_s,
                        path_tangent=path_tan,
                        remaining_path_mm=rem_mm,
                        straight_corridor=straight_ok,
                        has_path_los=los_ok,
                        allow_unstick=pwm_active and control_active and not plan_in_progress and not now_goal_reached,
                    )
                    roll_cmd, pitch_cmd = out.roll_deg, out.pitch_deg
                    tilt_ref = (out.roll_ref_deg, out.pitch_ref_deg)
                    base_cmd = (out.base_roll_deg, out.base_pitch_deg)
                    pulse_interrupted = pulse_interrupted or out.unstick_cancelled
                    u_along_deg, u_cross_deg = out.u_along_deg, out.u_cross_deg
                    stall_boost = out.stall_boost
        elif (not det.found) and control_active:
            roll_cmd, pitch_cmd = dropout_command
            tilt_ref, base_cmd = last_tilt_ref, last_base_cmd

        if not cfg.control.relative_mode and det.found and active_wp is None:
            pulse_interrupted = pid.abort_unstick() or pulse_interrupted
        if (not unstick_limit_before) and pid.unstick_limit_hit:
            _solver_toast("UNSTICK LIMIT_STOP | max attempts at same spot", "amber", 3.5)
            print(f"[WARN] Unstick LIMIT_STOP at ({fx:.1f}, {fy:.1f}) mm after {pid.unstick_failures} failed attempts.")
        elif failures_before < 6 <= pid.unstick_failures and not pid.unstick_limit_hit:
            _solver_toast("UNSTICK | 6 attempts failed, still trying", "amber")
        if pulse_interrupted and not cfg.control.relative_mode:
            roll_cmd, pitch_cmd = pid.neutral_tilt()
            tilt_ref, base_cmd = (0.0, 0.0), None
            u_along_deg, u_cross_deg = 0.0, 0.0
        if failsafe and pid.tilt_feedback:
            pid.tilt_feedback = False
            tilt_feedback_var.set(False)
            _solver_toast("TILT FEEDBACK OFF | failsafe", "amber")
        if not failsafe and not cfg.control.relative_mode:
            has_reference = pwm_active and control_active and base_cmd is not None
            corrected_cmd = apply_tilt_feedback(
                tilt_ref if has_reference else None, (roll_cmd, pitch_cmd) if base_cmd is None else base_cmd, dt_s,
                integrate=det.found,
            )
            if base_cmd is not None:
                roll_cmd, pitch_cmd = corrected_cmd
        t5 = time.perf_counter()

        # A pulse edge must reach the UART immediately, even while the preceding command awaits ACK.
        safety_override = (not control_active) or bool(failsafe)
        cmd_sent = send_tilt_command(
            pid.neutral_tilt() if safety_override else (roll_cmd, pitch_cmd), t5,
            urgent=safety_override or unstick_before != pid.unstick_state or (
                cfg.control.relative_mode and (relative_phase_before != relative.phase or not det.found)
            ),
        )
        if cmd_sent and relative.active and relative.estimator is not None:
            relative.estimator.sent(captured.t_start, last_sent_command)
        t6 = time.perf_counter()

        if pwm_active:
            ack = actuator.poll_ack()
            if ack is not None:
                pending_ack_rtt_ms = ack.rtt_ms
                last_ack_rtt_ms = ack.rtt_ms
                if in_flight_seq is not None and ack.seq >= in_flight_seq:
                    in_flight_seq = None
        ack_rtt_ms = pending_ack_rtt_ms
        pending_ack_rtt_ms = -1.0

        proc_ms = (t6 - t1) * 1000.0
        queue_ms = max(0.0, (t1 - captured.t_end) * 1000.0)
        frame_to_cmd_ms = max(0.0, (t6 - captured.t_end) * 1000.0)
        total_pc_ms = max(0.0, (t6 - captured.t_start) * 1000.0)
        goal_reached_now = carrot.goal_reached if use_carrot_now else wp_mgr.goal_reached
        if cfg.control.relative_mode:
            goal_reached_now = relative.phase == "Goal reached"
        rel_level = pid.relative_level if cfg.control.relative_mode else None
        rel_sd = relative.estimator.sd if rel_level is not None and relative.estimator is not None else ("", "")
        rel_aim = relative.aim_xy if cfg.control.relative_mode else None
        has_path_los_now = carrot.has_path_los if use_carrot_now else (not wall_blocked)
        logger.log(
            {
                "t_s": round(captured.t_start - t_start, 4),
                "dt_ms": round(dt_s * 1000.0, 3),
                "t_capture_ms": round(cap_ms, 3),
                "t_queue_ms": round(queue_ms, 3),
                "t_rectify_ms": round((t2 - t1) * 1000.0, 3),
                "t_ball_ms": round((t3 - t_ball_start) * 1000.0, 3),
                "t_filter_ms": round((t4 - t3) * 1000.0, 3),
                "t_control_ms": round((t5 - t4) * 1000.0, 3),
                "t_uart_write_ms": round((t6 - t5) * 1000.0, 3),
                "t_proc_ms": round(proc_ms, 3),
                "t_frame_to_cmd_ms": round(frame_to_cmd_ms, 3),
                "t_total_pc_ms": round(total_pc_ms, 3),
                "uart_ack_rtt_ms": round(ack_rtt_ms, 3),
                "ball_found": int(det.found),
                "x_raw_mm": round(det.x_mm, 2),
                "y_raw_mm": round(det.y_mm, 2),
                "x_filt_mm": round(fx, 2),
                "y_filt_mm": round(fy, 2),
                "vx_mm_s": round(vx, 2),
                "vy_mm_s": round(vy, 2),
                "wp_idx": int(round(carrot.progress_pct)) if use_carrot_now else wp_mgr.idx,
                "wp_x_mm": round(active_wp[0], 2) if active_wp else -1.0,
                "wp_y_mm": round(active_wp[1], 2) if active_wp else -1.0,
                "roll_cmd_deg": round(roll_cmd, 2),
                "pitch_cmd_deg": round(pitch_cmd, 2),
                "failsafe": failsafe,
                "controller_mode": cfg.control.controller_mode,
                "use_carrot": int(use_carrot_now),
                "kp": round(cfg.control.kp, 5),
                "ki": round(cfg.control.ki, 5),
                "kd": round(cfg.control.kd, 5),
                "integral_limit": round(cfg.control.integral_limit, 2),
                "backlash_roll_deg": round(cfg.control.backlash_roll_deg, 3),
                "backlash_pitch_deg": round(cfg.control.backlash_pitch_deg, 3),
                "backlash_hysteresis_deg": round(cfg.control.backlash_hysteresis_deg, 3),
                "backlash_ramp_deg": 0.0
                if cfg.control.controller_mode == "classic_pid"
                else round(cfg.control.backlash_ramp_deg, 3),
                "cascade_v_max_mm_s": round(cfg.control.cascade_v_max_mm_s, 2),
                "lookahead_mm": round(cfg.planner.lookahead_mm, 2),
                "goal_reached": int(goal_reached_now),
                "has_path_los": int(has_path_los_now),
                "replan_event": int(replan_event),
                "goal_x_mm": round(goal_mm[0], 2) if goal_mm is not None else -1.0,
                "goal_y_mm": round(goal_mm[1], 2) if goal_mm is not None else -1.0,
                "roll_trim_deg": round(cfg.control.roll_trim_deg, 3),
                "pitch_trim_deg": round(cfg.control.pitch_trim_deg, 3),
                "stiction_ff_deg": 0.0
                if cfg.control.path_frame_control
                else (round(cfg.control.stiction_ff_deg, 3) if cfg.control.controller_mode == "cascade_vel" else 0.0),
                "path_frame_control": int(cfg.control.path_frame_control and use_carrot_now and cfg.control.controller_mode == "cascade_vel"),
                "rolling_ff_deg": round(cfg.control.rolling_ff_deg, 3) if cfg.control.path_frame_control else 0.0,
                "u_along": round(u_along_deg, 3),
                "u_cross": round(u_cross_deg, 3),
                "stall_boost": int(stall_boost and pwm_active and control_active),
                "filter_mode": cfg.filter.mode,
                "t_optical_ms": round(captured.optical_ms, 3),
                "tilt_valid": int(tilt_measured is not None),
                "roll_meas_deg": round(tilt_measured[0], 3) if tilt_measured is not None else "",
                "pitch_meas_deg": round(tilt_measured[1], 3) if tilt_measured is not None else "",
                "roll_ref_deg": round(tilt_ref[0], 3),
                "pitch_ref_deg": round(tilt_ref[1], 3),
                "tilt_corr_roll_deg": round(pid.tilt_correction[0], 3),
                "tilt_corr_pitch_deg": round(pid.tilt_correction[1], 3),
                "tilt_feedback": int(pid.tilt_feedback),
                "unstick_state": pid.unstick_state,
                "unstick_amp_deg": round(pid.unstick_amp_deg, 3),
                "cmd_sent": int(cmd_sent),
                "relative_phase": relative.phase if cfg.control.relative_mode else "",
                "level_roll_deg": rel_level[0] if rel_level else "",
                "level_pitch_deg": rel_level[1] if rel_level else "",
                "level_sd_roll_deg": rel_sd[0],
                "level_sd_pitch_deg": rel_sd[1],
                "aim_x_mm": rel_aim[0] if rel_aim else "",
                "aim_y_mm": rel_aim[1] if rel_aim else "",
                "v_ref_mm_s": relative.v_ref if relative.v_ref is not None else "",
                "relative_predict": int(cfg.control.relative_predict) if cfg.control.relative_mode else "",
            }
        )

        last_ball_found = det.found
        last_fx = fx
        last_fy = fy
        last_vx = vx
        last_vy = vy
        last_roll_cmd = roll_cmd
        last_pitch_cmd = pitch_cmd
        last_tilt_ref, last_base_cmd = tilt_ref, base_cmd
        last_cap_ms = cap_ms
        last_proc_ms = proc_ms
        last_ack_rtt_ms = ack_rtt_ms
        last_failsafe = failsafe
        last_geofence_tripped = geofence_tripped

        if was_ui_dirty or (t6 - last_hud_render_t) >= HUD_MIN_INTERVAL_S:
            last_hud_render_t = t6
            render_hud_and_ui()

        if running:
            root.after(1, tick)

    present_window(root)
    root.after(1, tick)
    try:
        root.mainloop()
    finally:
        running = False
        actuator.close()
        if cam_holder[0] is not None:
            cam_holder[0].stop_and_release()
        logger.close_and_summarize()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
