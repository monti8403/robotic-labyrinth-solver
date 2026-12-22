"""Main real-time closed-loop labyrinth solver dashboard with debug overlays,
failsafe watchdog, operational controls, and experimental CSV latency profiling.

Usage:
    python -m src.main --camera 1 --dry-run
    python -m src.main --camera 1 --backend enrico --port COM7
"""

from __future__ import annotations

import argparse
import math
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk
from typing import Any, List, Optional, Tuple

import cv2
import numpy as np

from .actuator import EnricoESP32Actuator, create_actuator
from .config import DEFAULT_CONFIG_PATH, SystemConfig
from .control import PlateDrive
from .logger import RunLogger
from .relative import GOAL_RADIUS_MM, RelativeController
from .ui_calibration import CalibrationTab, count_marker_candidates
from .ui_tk import (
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
    MazeMap,
    SteadyStateKalmanFilter,
    VisionPipeline,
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


BORDER_MARGIN_MM = 5.0


def is_in_geofence(x_mm: float, y_mm: float, width_mm: float, height_mm: float) -> bool:
    """Return whether the ball is inside the board's safe border."""
    return (BORDER_MARGIN_MM <= x_mm <= width_mm - BORDER_MARGIN_MM
            and BORDER_MARGIN_MM <= y_mm <= height_mm - BORDER_MARGIN_MM)


def main() -> None:
    parser = argparse.ArgumentParser(description="Autonomous Robotic Labyrinth Solver (Closed-Loop)")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None)
    parser.add_argument("--phone", type=str, default=None, help="iMuninn phone target: 'usb' or IP address")
    parser.add_argument("--phone-format", type=str, default=None, help="iMuninn format WxH@fps, e.g. 1440x1080@60")
    parser.add_argument("--backend", type=str, default=None, choices=["enrico", "zephyr", "mock"])
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--dry-run", action="store_true", help="Force MockActuator (no serial hardware)")
    parser.add_argument("--calibrate", action="store_true", help="Open directly on Tab 1 (Vision & Maze Calibration)")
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

    kalman = SteadyStateKalmanFilter(cfg.filter.kalman_sigma_r_mm, cfg.filter.kalman_sigma_a_mm_s2)
    drive = PlateDrive(cfg.control)
    relative = RelativeController(drive)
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
    vision_dirty = False

    pwm_active = False
    control_active = False
    last_ball_seen_t = time.perf_counter()
    seq_counter = 0
    goal_mm = float(cfg.planner.goal_xy_mm[0]), float(cfg.planner.goal_xy_mm[1])
    latest_frame: Optional[np.ndarray] = None
    latest_rect: Optional[np.ndarray] = None
    last_frame_seq = -1
    ui_dirty = False

    last_ball_found = False
    last_fx = 0.0
    last_fy = 0.0
    last_vx = 0.0
    last_vy = 0.0
    last_roll_cmd, last_pitch_cmd = drive.neutral_tilt()
    last_cap_ms = 0.0
    last_proc_ms = 0.0
    last_ack_rtt_ms = -1.0
    last_fps = 0.0
    last_failsafe = 0
    last_geofence_tripped = False
    last_dyn_h_status = "STATIC"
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
    notebook.add(solver_frame, text="  2. Solver (M4 Maze)  ")

    paned = make_paned(solver_frame, orient=tk.HORIZONTAL)
    paned.pack(fill=tk.BOTH, expand=True)

    dyn_h_var = tk.BooleanVar(value=cfg.board.dynamic_homography)
    relative_speed_var = tk.StringVar(value=str(cfg.control.relative_speed_mm_s))

    def _solver_toast(text: str, tone: str = "accent", duration_s: float = 3.0) -> None:
        nonlocal solver_toast_text, solver_toast_tone, solver_toast_until, ui_dirty
        solver_toast_text = text
        solver_toast_tone = tone
        solver_toast_until = time.perf_counter() + duration_s
        ui_dirty = True

    def _invalidate_maze() -> None:
        nonlocal maze_map, cached_wall_tint, ui_dirty
        cancel_relative()
        maze_map = None
        cached_wall_tint = None
        ui_dirty = True

    def _on_calib_vision_changed() -> None:
        nonlocal vision_dirty
        vision_dirty = True

    def _save_all_config() -> None:
        cfg.save(args.config)
        print(f"[SAVED] Configuration saved to {args.config}")
        _solver_toast("CONFIG SAVED", "green", 2.5)

    def _cache_wall_overlay(m: MazeMap) -> None:
        nonlocal cached_wall_tint
        h_px, w_px = m.walls_bin_px.shape[:2]
        wall_tint = np.zeros((h_px, w_px, 3), dtype=np.uint8)
        wall_tint[m.walls_bin_px > 0] = (0, 0, 180)
        cached_wall_tint = wall_tint

    def render_hud_and_ui() -> None:
        mode_tag = f"RELATIVE | {relative.phase}"
        if latest_rect is not None:
            hud = latest_rect.copy()
            if cached_wall_tint is not None:
                hud = cv2.addWeighted(hud, 0.85, cached_wall_tint, 0.35, 0)

            ppm = cfg.board.px_per_mm
            gm_px = int(round(BORDER_MARGIN_MM * ppm))
            cv2.rectangle(
                hud,
                (gm_px, gm_px),
                (cfg.board.rectified_w_px - 1 - gm_px, cfg.board.rectified_h_px - 1 - gm_px),
                (0, 200, 255),
                1,
            )
            cv2.circle(hud, tuple(round(v * ppm) for v in goal_mm), round(GOAL_RADIUS_MM * ppm), (0, 255, 255), 1)
            if cfg.control.relative_start_xy_mm is not None:
                cv2.drawMarker(hud, tuple(round(v * ppm) for v in cfg.control.relative_start_xy_mm), (255, 180, 0))
            if relative.aim_xy is not None:
                cv2.line(hud, (round(last_fx * ppm), round(last_fy * ppm)),
                         tuple(round(v * ppm) for v in relative.aim_xy), (255, 200, 0), 2)

            gx, gy = int(round(goal_mm[0] * ppm)), int(round(goal_mm[1] * ppm))
            cv2.drawMarker(hud, (gx, gy), (255, 0, 255), cv2.MARKER_STAR, 14, 2)
            if last_ball_found:
                bx, by = int(round(last_fx * ppm)), int(round(last_fy * ppm))
                cv2.circle(hud, (bx, by), 7, (0, 255, 0), 2)
                cv2.arrowedLine(hud, (bx, by), (int(bx + last_vx * 0.15), int(by + last_vy * 0.15)), (0, 255, 0), 2)

            video_pane.set_subtitle(f"{cfg.board.width_mm:.0f}x{cfg.board.height_mm:.0f} mm | {last_fps:.1f} FPS")
            video_pane.update_frame(hud)

        now = time.perf_counter()
        status = "PWM OFF" if not pwm_active else ("ACTIVE" if control_active else "HOLD")
        if last_geofence_tripped:
            status += " [GEOFENCE]"
        elif last_failsafe:
            status += " [FAILSAFE]"
        elif relative.phase == "Goal reached":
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
        telemetry.set("Dynamic H", last_dyn_h_status)
        pulse = ("Idle", "Pulse", "Observe")[drive.unstick_state]
        telemetry.set("Unstick", f"{pulse} {drive.unstick_amp_deg:.1f}°" if drive.unstick_state else pulse)
        telemetry.set("Solver Mode", mode_tag)
        est = relative.estimator if drive.relative_level is not None else None
        telemetry.set("Level / SD (R / P)", f"{tilt_text(drive.neutral_tilt())} / {tilt_text(est.sd)}" if est else "--")

    def tilt_text(angles: Tuple[float, float]) -> str:
        return f"{angles[0]:+.2f}° / {angles[1]:+.2f}°"

    def on_board_click(ix: int, iy: int) -> None:
        nonlocal goal_mm, ui_dirty
        cancel_relative()
        goal_mm = ix * cfg.board.mm_per_px, iy * cfg.board.mm_per_px
        ui_dirty = True
        if latest_rect is not None:
            render_hud_and_ui()

    def on_board_right_click(ix: int, iy: int) -> None:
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
            "Dynamic H",
            "Unstick",
            "Solver Mode",
            "Level / SD (R / P)",
        ],
    )

    def mark_dirty() -> None:
        nonlocal ui_dirty
        ui_dirty = True

    def cancel_relative() -> None:
        if relative.active:
            relative.cancel()
            send_tilt_command(drive.neutral_tilt(), time.perf_counter(), urgent=True)
            mark_dirty()

    def stop_pwm() -> None:
        nonlocal pwm_active, control_active
        pwm_active = False
        control_active = False
        if relative.active:
            relative.cancel()
        actuator.stop()
        drive.reset()
        kalman.reset()
        jump_gate.reset()
        mark_dirty()
        print("[STOP PWM] Servos stopped / disarmed.")

    def arm_or_pause() -> None:
        nonlocal pwm_active, control_active, last_sent_command
        if not pwm_active:
            if actuator.enable():
                pwm_active = True
                control_active = True
                last_sent_command = None
                drive.reset()
                kalman.reset()
                jump_gate.reset()
                mark_dirty()
                print("[INFO] PWM ARMED & closed-loop control ACTIVE (press 'r' to pause in HOLD, 'd'/SPACE for PWM OFF).")
            else:
                _solver_toast("FAILED TO ENABLE ACTUATOR", "red", 3.0)
                print("[WARN] Failed to enable actuator.")
        elif control_active:
            control_active = False
            cancel_relative()
            drive.reset()
            kalman.reset()
            jump_gate.reset()
            mark_dirty()
            print("[INFO] Closed-loop control PAUSED (HOLDING level trim with PWM ON).")
        else:
            control_active = True
            drive.reset()
            kalman.reset()
            jump_gate.reset()
            mark_dirty()
            print("[INFO] Closed-loop control RESUMED.")

    def reconnect_camera() -> Tuple[bool, str]:
        nonlocal last_frame_seq, latest_frame, latest_rect, t_capture_prev
        if pwm_active:
            stop_pwm()
        if cam_holder[0] is not None:
            cam_holder[0].stop_and_release()
            cam_holder[0] = None
        last_frame_seq = -1
        t_capture_prev = None
        latest_frame = None
        latest_rect = None
        kalman.reset()
        _invalidate_maze()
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
            _invalidate_maze()
            _solver_toast("H UPDATED & SAVED", "green", 3.0)
            print("[INFO] Homography updated & saved.")
        else:
            n_found = count_marker_candidates(mask, cfg.marker_hsv)
            _solver_toast(f"H FAILED ({n_found}/4 markers) — use Calibration tab", "amber", 4.0)
            print(f"[WARN] Could not detect 4 valid colored markers ({n_found}/4 found). Use Tab 1 Calibration (4-Click H).")

    def resegment_maze() -> None:
        nonlocal maze_map
        if latest_rect is None:
            return
        cancel_relative()
        maze_map = vision.segment_maze(latest_rect, mask_out_ball=True)
        _cache_wall_overlay(maze_map)
        mark_dirty()
        _solver_toast(f"MAZE RE-SEGMENTED ({cfg.maze.wall_mode})", "accent", 2.5)
        print(f"[INFO] Maze re-segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")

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

    r3 = tk.Frame(ctrl_card.body, bg=THEME["card"])
    r3.pack(fill=tk.X, pady=(0, 4))
    make_button(r3, "Save Config (s)", _save_all_config, bg=THEME["accent"], fg="#0B1220").pack(
        side=tk.LEFT, fill=tk.X, expand=True
    )

    def toggle_dyn_h() -> None:
        cfg.board.dynamic_homography = bool(dyn_h_var.get())
        mark_dirty()
        _solver_toast("DYNAMIC H(t) ON" if cfg.board.dynamic_homography else "STATIC H0", "accent", 2.0)

    def start_relative(toast: str, *, calibrate: bool = False) -> None:
        nonlocal control_active
        if not pwm_active or not last_ball_found or last_failsafe or maze_map is None:
            _solver_toast("Arm PWM and place the ball in the open area", "amber")
            return
        ball = (last_fx, last_fy)
        start = ball if calibrate else cfg.control.relative_start_xy_mm
        if start is None:
            _solver_toast("Right-click the board to set the start", "amber")
            return
        cancel_relative()
        if relative.begin(last_capture_started, ball, maze_map, cfg.board.width_mm,
                          tuple(start), ball if calibrate else goal_mm, last_sent_command,
                          calibrate=calibrate):
            control_active = True
            _solver_toast(toast, "green")
        else:
            _solver_toast(relative.message, "amber")

    def apply_relative_speed(*_args) -> None:
        try:
            speed = float(relative_speed_var.get())
        except ValueError:
            return
        if math.isfinite(speed) and speed > 0:
            cfg.control.relative_speed_mm_s = speed

    make_checkbutton(ctrl_card.body, "Dynamic H(t) per-frame tracking", dyn_h_var, toggle_dyn_h).pack(fill=tk.X)
    rel_row = tk.Frame(ctrl_card.body, bg=THEME["card"])
    rel_row.pack(fill=tk.X)
    make_button(rel_row, "Calibrate level",
                lambda: start_relative("CALIBRATING LEVEL", calibrate=True)).pack(side=tk.LEFT)
    make_button(rel_row, "Start run", lambda: start_relative("RUN STARTED")).pack(side=tk.LEFT)
    rel_row = tk.Frame(ctrl_card.body, bg=THEME["card"])
    rel_row.pack(fill=tk.X)
    tk.Label(rel_row, text="Speed (mm/s)", bg=THEME["card"], fg=THEME["fg"]).pack(side=tk.LEFT)
    tk.Entry(rel_row, textvariable=relative_speed_var, width=6).pack(side=tk.LEFT)
    relative_speed_var.trace_add("write", apply_relative_speed)

    LegendCard(
        side.body,
        color_items=(
            (THEME["green"], "Filtered ball centroid & velocity vector"),
            ("#FACC15", "Goal radius / Geofence"),
            (THEME["magenta"], "Goal target (Click anywhere on board to move)"),
            (THEME["red"], "Segmented walls"),
        ),
        shortcut_items=(
            ("r", "Arm PWM / Pause (HOLD level)"),
            ("d / SPACE", "Emergency STOP PWM"),
            ("Click", "Set Goal"),
            ("c / m / s", "Recalibrate H / Re-segment / Save"),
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
                _invalidate_maze()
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
        last_sent_command = tuple(round(v, 2) for v in command) if isinstance(actuator, EnricoESP32Actuator) else command
        last_uart_send_t = time.perf_counter()
        if use_pacing:
            in_flight_seq = seq
        return True

    def tick() -> None:
        nonlocal t_prev, t_capture_prev, last_capture_started, maze_map
        nonlocal last_ball_seen_t, latest_frame, latest_rect
        nonlocal last_frame_seq, ui_dirty, last_ball_found, last_fx, last_fy, last_vx, last_vy
        nonlocal last_roll_cmd, last_pitch_cmd, last_cap_ms, last_proc_ms, last_ack_rtt_ms, last_fps
        nonlocal last_failsafe, last_geofence_tripped, last_dyn_h_status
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
        captured = cam_holder[0].get_latest(last_frame_seq) if cam_holder[0] is not None else None
        if captured is None:
            now_idle = time.perf_counter()
            if now_idle - t_prev > 0.1 and relative.active:
                relative.cancel("Failsafe")
                send_tilt_command(drive.neutral_tilt(), now_idle, urgent=True)
                ui_dirty = True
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

        if dyn_h_var.get():
            h_updated, h_n = vision.update_dynamic_homography(frame)
            last_dyn_h_status = f"LOCKED ({h_n}/4)" if h_updated else f"HOLD ({h_n}/4)"
        else:
            last_dyn_h_status = "STATIC"

        if vision.H is None:
            corners, _ = vision.detect_colored_markers(frame)
            if corners is not None:
                vision.compute_homography(corners)
                print("[INFO] Homography calibrated automatically from 4 colored markers.")
            else:
                cancel_relative()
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

        if maze_map is None:
            maze_map = vision.segment_maze(rect, mask_out_ball=True)
            _cache_wall_overlay(maze_map)
            print(f"[INFO] Maze segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")

        t_ball_start = time.perf_counter()
        raw_det, _ = vision.detect_ball(rect)
        det = jump_gate.filter(raw_det)
        t3 = time.perf_counter()

        unstick_before = drive.unstick_state
        failures_before = drive.unstick_failures
        if det.found:
            last_ball_seen_t = t3
        else:
            drive.abort_unstick()
        fx, fy, vx, vy = step_ball_filter(kalman, det.found, det.x_mm, det.y_mm, dt_s)
        t4 = time.perf_counter()

        failsafe = 0
        geofence_tripped = False
        roll_cmd, pitch_cmd = drive.neutral_tilt()
        lost_ms = (t4 - last_ball_seen_t) * 1000.0
        in_safe_zone = (not det.found) or is_in_geofence(fx, fy, cfg.board.width_mm, cfg.board.height_mm)
        relative_phase_before = relative.phase

        if lost_ms > cfg.control.failsafe_timeout_ms or not in_safe_zone:
            failsafe = 1
            geofence_tripped = lost_ms <= cfg.control.failsafe_timeout_ms and not in_safe_zone
            if relative.active:
                relative.cancel("Failsafe")
            drive.reset(reset_backlash=False)
            kalman.reset()
            jump_gate.reset()
            roll_cmd, pitch_cmd = drive.neutral_tilt()
        elif pwm_active and control_active:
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
        if failures_before < 6 <= drive.unstick_failures:
            _solver_toast("UNSTICK | 6 attempts failed, still trying", "amber")
        t5 = time.perf_counter()

        # A pulse edge must reach the UART immediately, even while the preceding command awaits ACK.
        safety_override = (not control_active) or bool(failsafe)
        cmd_sent = send_tilt_command(
            drive.neutral_tilt() if safety_override else (roll_cmd, pitch_cmd), t5,
            urgent=safety_override or unstick_before != drive.unstick_state
            or relative_phase_before != relative.phase or not det.found,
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
        goal_reached_now = relative.phase == "Goal reached"
        rel_level = drive.relative_level
        rel_sd = relative.estimator.sd if rel_level is not None and relative.estimator is not None else ("", "")
        rel_aim = relative.aim_xy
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
                "roll_cmd_deg": round(roll_cmd, 2),
                "pitch_cmd_deg": round(pitch_cmd, 2),
                "failsafe": failsafe,
                "backlash_roll_deg": round(cfg.control.backlash_roll_deg, 3),
                "backlash_pitch_deg": round(cfg.control.backlash_pitch_deg, 3),
                "backlash_hysteresis_deg": round(cfg.control.backlash_hysteresis_deg, 3),
                "backlash_ramp_deg": round(drive.backlash_roll.ramp_deg, 3),
                "goal_reached": int(goal_reached_now),
                "goal_x_mm": round(goal_mm[0], 2) if goal_mm is not None else -1.0,
                "goal_y_mm": round(goal_mm[1], 2) if goal_mm is not None else -1.0,
                "roll_trim_deg": round(cfg.control.roll_trim_deg, 3),
                "pitch_trim_deg": round(cfg.control.pitch_trim_deg, 3),
                "filter_mode": "kalman",
                "t_optical_ms": round(captured.optical_ms, 3),
                "unstick_state": drive.unstick_state,
                "unstick_amp_deg": round(drive.unstick_amp_deg, 3),
                "cmd_sent": int(cmd_sent),
                "relative_phase": relative.phase,
                "level_roll_deg": rel_level[0] if rel_level else "",
                "level_pitch_deg": rel_level[1] if rel_level else "",
                "level_sd_roll_deg": rel_sd[0],
                "level_sd_pitch_deg": rel_sd[1],
                "aim_x_mm": rel_aim[0] if rel_aim else "",
                "aim_y_mm": rel_aim[1] if rel_aim else "",
                "v_ref_mm_s": relative.v_ref if relative.v_ref is not None else "",
            }
        )

        last_ball_found = det.found
        last_fx = fx
        last_fy = fy
        last_vx = vx
        last_vy = vy
        last_roll_cmd = roll_cmd
        last_pitch_cmd = pitch_cmd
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
