"""Main real-time closed-loop labyrinth solver dashboard with debug overlays,
failsafe watchdog, operational controls, and experimental CSV latency profiling.

Usage:
    python -m src.main --camera 1 --dry-run
    python -m src.main --camera 1 --backend enrico --port COM7
"""

from __future__ import annotations

import argparse
import json
import threading
import time
import tkinter as tk
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np

from .actuator import EnricoESP32Actuator, create_actuator
from .config import DEFAULT_CONFIG_PATH, SystemConfig
from .control import DecoupledDualPID, WaypointManager
from .logger import RunLogger
from .planner import PlanResult, plan_centerline_astar
from .ui_tk import (
    THEME,
    Card,
    LegendCard,
    ScrollableSidePanel,
    StatusBanner,
    TelemetryGrid,
    ThreadedCamera,
    VideoPane,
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
    VisionPipeline,
    save_image_unicode,
    step_ball_filter,
)


def open_camera(cfg: SystemConfig, camera_override: Optional[int] = None) -> cv2.VideoCapture:
    idx = cfg.camera.index if camera_override is None else camera_override
    api = cv2.CAP_DSHOW if cfg.camera.use_dshow else cv2.CAP_ANY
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
    cap.set(cv2.CAP_PROP_FPS, cfg.camera.fps)
    if not cfg.camera.auto_exposure:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
        cap.set(cv2.CAP_PROP_EXPOSURE, cfg.camera.exposure)
    return cap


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
    parser.add_argument("--backend", type=str, default=None, choices=["enrico", "zephyr", "mock"])
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--dry-run", action="store_true", help="Force MockActuator (no serial hardware)")
    parser.add_argument("--open-plate", action="store_true", help="Ignore maze walls for blank-sheet PID verification (M3)")
    parser.add_argument(
        "--geofence-mm",
        type=float,
        default=None,
        help="Geofence border margin in mm (0 disables; defaults to config in --open-plate, 5.0 in maze mode)",
    )
    args = parser.parse_args()

    cfg = SystemConfig.load(args.config)
    backend = "mock" if args.dry_run else (args.backend or cfg.actuator.backend)
    port = args.port or cfg.actuator.port

    vision = VisionPipeline(cfg)
    jump_gate = BallJumpGate(max_jump_mm=cfg.filter.max_jump_mm)
    lpf = FirstOrderLowPassFilter(cutoff_hz=cfg.filter.lpf_cutoff_hz)
    pid = DecoupledDualPID(cfg.control)
    wp_mgr = WaypointManager(acceptance_radius_mm=cfg.planner.acceptance_radius_mm)
    actuator = create_actuator(backend=backend, port=port, baud=cfg.actuator.baud)

    logs_dir = Path(args.config).resolve().parent.parent / "logs"
    logger = RunLogger(logs_dir=logs_dir, prefix=f"closedloop_{backend}")

    print(f"[INFO] Opening webcam (backend={backend}, port={port})...")
    cam = ThreadedCamera(open_camera(cfg, args.camera))

    if backend != "mock":
        print(f"[INFO] Connecting actuator '{backend}' on {port}...")
        actuator.connect()
        print("[INFO] Actuator connected (starts PWM OFF; press 'r' to arm, 'd'/SPACE to stop PWM).")

    maze_map: Optional[MazeMap] = None
    cached_wall_tint: Optional[np.ndarray] = None
    cached_edt_color: Optional[np.ndarray] = None
    plan: Optional[PlanResult] = None
    plan_lock = threading.Lock()
    plan_gen = 0
    plan_in_progress = False
    pending_plan: Optional[Tuple[int, PlanResult, float, Tuple[float, float], Tuple[float, float]]] = None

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
    last_cap_ms = 0.0
    last_proc_ms = 0.0
    last_ack_rtt_ms = -1.0
    last_fps = 0.0
    last_failsafe = 0
    last_geofence_tripped = False

    root = tk.Tk()
    mode_tag = "OPEN-PLATE" if args.open_plate else "MAZE SOLVER"
    configure_root(root, f"Robotic Labyrinth — {mode_tag} ({backend}:{port})", "1340x840", (900, 560), defer_show=True)

    paned = make_paned(root, orient=tk.HORIZONTAL)
    paned.pack(fill=tk.BOTH, expand=True)

    edt_var = tk.BooleanVar(value=False)
    gf_var = tk.BooleanVar(value=geofence_mm > 0.0)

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
        if latest_rect is not None:
            hud = latest_rect.copy()
            if edt_var.get() and cached_edt_color is not None:
                hud = cv2.addWeighted(hud, 0.55, cached_edt_color, 0.45, 0)
            elif cached_wall_tint is not None:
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
            if plan is not None and plan.success:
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

        status = "PWM OFF" if not pwm_active else ("ACTIVE" if control_active else "HOLD")
        if last_geofence_tripped:
            status += " [GEOFENCE]"
        elif last_failsafe:
            status += " [FAILSAFE]"
        elif plan_in_progress:
            status += " [PLANNING]"
        elif wp_mgr.goal_reached and not args.open_plate:
            status += " [GOAL]"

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
        telemetry.set("Waypoint", f"{wp_mgr.idx}/{max(0, len(wp_mgr.waypoints) - 1)}" if wp_mgr.waypoints else "--")
        telemetry.set("Solver Mode", mode_tag)

    def on_board_click(ix: int, iy: int) -> None:
        nonlocal goal_mm, plan, plan_gen, plan_in_progress, pending_plan, ui_dirty
        gx_mm = ix * cfg.board.mm_per_px
        gy_mm = iy * cfg.board.mm_per_px
        if args.open_plate and gf_var.get() and geofence_mm > 0.0:
            m = geofence_mm
            gx_mm = max(m, min(cfg.board.width_mm - m, gx_mm))
            gy_mm = max(m, min(cfg.board.height_mm - m, gy_mm))
        goal_mm = (gx_mm, gy_mm)
        plan_gen += 1
        plan = None
        plan_in_progress = False
        with plan_lock:
            pending_plan = None
        if args.open_plate and last_ball_found:
            plan = PlanResult(success=True, path_cells=[], waypoints_mm=[(last_fx, last_fy), goal_mm], expanded_nodes=0)
            wp_mgr.set_waypoints(plan.waypoints_mm)
            print(f"[INFO] Open-plate target set to ({goal_mm[0]:.1f}, {goal_mm[1]:.1f}) mm.")
        elif (not args.open_plate) and maze_map is not None and last_ball_found and latest_rect is not None:
            _launch_astar_async(plan_gen, maze_map, (last_fx, last_fy), goal_mm, latest_rect.copy())
        ui_dirty = True
        if latest_rect is not None:
            render_hud_and_ui()

    video_pane = VideoPane(
        paned,
        "Rectified Closed-Loop View",
        "Click board to set Goal",
        on_click=on_board_click,
    )
    side = ScrollableSidePanel(paned, width=385)
    paned.add(video_pane, stretch="always", minsize=460)
    paned.add(side, stretch="never", minsize=320)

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
            "Solver Mode",
        ],
    )

    def mark_dirty() -> None:
        nonlocal ui_dirty
        ui_dirty = True

    def stop_pwm() -> None:
        nonlocal pwm_active, control_active, prev_ball_found
        pwm_active = False
        control_active = False
        prev_ball_found = False
        actuator.stop()
        pid.reset()
        jump_gate.reset()
        mark_dirty()
        print("[STOP PWM] Servos stopped / disarmed.")

    def arm_or_pause() -> None:
        nonlocal pwm_active, control_active, prev_ball_found
        if not pwm_active:
            if actuator.enable():
                pwm_active = True
                control_active = True
                prev_ball_found = False
                pid.reset()
                jump_gate.reset()
                mark_dirty()
                print("[INFO] PWM ARMED & closed-loop PID ACTIVE (press 'r' to pause in HOLD, 'd'/SPACE for PWM OFF).")
            else:
                print("[WARN] Failed to enable actuator.")
        elif control_active:
            control_active = False
            prev_ball_found = False
            pid.reset()
            jump_gate.reset()
            mark_dirty()
            print("[INFO] Closed-loop PID PAUSED (HOLDING level trim with PWM ON).")
        else:
            control_active = True
            prev_ball_found = False
            pid.reset()
            jump_gate.reset()
            mark_dirty()
            print("[INFO] Closed-loop PID RESUMED.")

    def recalibrate_h() -> None:
        nonlocal maze_map, cached_wall_tint, cached_edt_color, plan, plan_gen, plan_in_progress, pending_plan
        if latest_frame is None:
            return
        corners, _ = vision.detect_colored_markers(latest_frame)
        if corners is not None:
            vision.compute_homography(corners)
            cfg.save(args.config)
            maze_map = None
            cached_wall_tint = None
            cached_edt_color = None
            plan_gen += 1
            plan = None
            plan_in_progress = False
            with plan_lock:
                pending_plan = None
            mark_dirty()
            print("[INFO] Homography updated & saved.")
        else:
            print("[WARN] Could not detect 4 valid colored markers.")

    def resegment_maze() -> None:
        nonlocal maze_map, plan, plan_gen, plan_in_progress, pending_plan
        if args.open_plate or latest_rect is None:
            return
        maze_map = vision.segment_maze(latest_rect, mask_out_ball=True)
        _cache_maze_overlays(maze_map)
        plan_gen += 1
        plan = None
        plan_in_progress = False
        with plan_lock:
            pending_plan = None
        mark_dirty()
        print(f"[INFO] Maze re-segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")

    def toggle_geofence() -> None:
        nonlocal geofence_mm
        if gf_var.get() and geofence_mm <= 0.0:
            geofence_mm = cfg.control.geofence_margin_mm if cfg.control.geofence_margin_mm > 0.0 else 18.0
        mark_dirty()
        print(f"[INFO] Geofence {'ON' if gf_var.get() else 'OFF'} ({geofence_mm:.1f} mm).")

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
    make_checkbutton(ctrl_card.body, "Show EDT Clearance Heatmap (e)", edt_var, mark_dirty).pack(fill=tk.X)
    make_checkbutton(ctrl_card.body, "Enable Border Geofence (g)", gf_var, toggle_geofence).pack(fill=tk.X)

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
            ("c / m", "Recalibrate H / Re-segment maze"),
            ("e / g", "Toggle EDT heatmap / Geofence"),
            ("q / ESC", "Quit & save CSV benchmark"),
        ),
    )

    running = True
    t_start = time.perf_counter()
    t_prev = t_start

    def on_close() -> None:
        nonlocal running
        running = False
        root.quit()

    def on_key(event: tk.Event) -> Optional[str]:  # type: ignore[type-arg]
        if event.keysym == "space":
            stop_pwm()
            return "break"
        if event.keysym == "Escape" or event.char == "q":
            on_close()
            return "break"
        ch = event.char
        if ch == "d":
            stop_pwm()
        elif ch == "r":
            arm_or_pause()
        elif ch == "c":
            recalibrate_h()
        elif ch == "m":
            resegment_maze()
        elif ch == "e":
            edt_var.set(not edt_var.get())
            mark_dirty()
        elif ch == "g":
            gf_var.set(not gf_var.get())
            toggle_geofence()
        return None

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.bind("<KeyPress>", on_key)

    def tick() -> None:
        nonlocal t_prev, maze_map, plan, plan_in_progress, pending_plan
        nonlocal last_ball_seen_t, seq_counter, latest_frame, latest_rect
        nonlocal last_frame_seq, ui_dirty, last_ball_found, prev_ball_found, last_fx, last_fy, last_vx, last_vy
        nonlocal last_roll_cmd, last_pitch_cmd, last_cap_ms, last_proc_ms, last_ack_rtt_ms, last_fps
        nonlocal last_failsafe, last_geofence_tripped

        if not running:
            return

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
                    wps_rounded = [(round(wx, 2), round(wy, 2)) for wx, wy in res.waypoints_mm]
                    print(f"[INFO] A* solved in {plan_ms:.2f} ms ({res.expanded_nodes} nodes, {len(res.waypoints_mm)} wps).")
                    print(f"[INFO] Waypoints (mm): {wps_rounded}")
                else:
                    print(f"[WARN] A* found no path to goal {target_mm} ({plan_ms:.2f} ms).")
                ui_dirty = True

        captured = cam.get_latest(last_frame_seq)
        if captured is None:
            if ui_dirty:
                ui_dirty = False
                render_hud_and_ui()
            if running:
                root.after(8, tick)
            return

        last_frame_seq = captured.seq
        ui_dirty = False
        t1 = time.perf_counter()
        cap_ms = captured.capture_ms

        frame = vision.undistort(captured.frame)
        latest_frame = frame
        if vision.H is None:
            corners, _ = vision.detect_colored_markers(frame)
            if corners is not None:
                vision.compute_homography(corners)
                print("[INFO] Homography calibrated automatically from 4 colored markers.")
            else:
                vis = frame.copy()
                cv2.putText(vis, "No Homography! Run calibrate_vision.py or show 4 markers", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
                video_pane.update_frame(vis)
                banner.set("NO HOMOGRAPHY", "red")
                if running:
                    root.after(8, tick)
                return

        rect = vision.rectify(frame)
        latest_rect = rect
        t2 = time.perf_counter()

        if not args.open_plate and maze_map is None:
            maze_map = vision.segment_maze(rect, mask_out_ball=True)
            _cache_maze_overlays(maze_map)
            print(f"[INFO] Maze segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")

        t_ball_start = time.perf_counter()
        raw_det, _ = vision.detect_ball(rect)
        det = jump_gate.filter(raw_det)
        t3 = time.perf_counter()

        dt_s = max(1e-4, captured.t_end - t_prev)
        t_prev = captured.t_end

        if det.found:
            last_ball_seen_t = t3
        fx, fy, vx, vy = step_ball_filter(lpf, det.found, det.x_mm, det.y_mm, dt_s, prev_ball_found)
        prev_ball_found = det.found
        t4 = time.perf_counter()

        if plan is None and det.found and not plan_in_progress:
            if args.open_plate:
                plan = PlanResult(success=True, path_cells=[], waypoints_mm=[(fx, fy), goal_mm], expanded_nodes=0)
                wp_mgr.set_waypoints(plan.waypoints_mm)
                print(f"[INFO] Open-plate target set to ({goal_mm[0]:.1f}, {goal_mm[1]:.1f}) mm.")
            elif maze_map is not None:
                _launch_astar_async(plan_gen, maze_map, (fx, fy), goal_mm, rect.copy())

        failsafe = 0
        geofence_tripped = False
        roll_cmd, pitch_cmd = pid.neutral_tilt()
        active_wp = wp_mgr.active_waypoint
        lost_ms = (t4 - last_ball_seen_t) * 1000.0
        active_margin = geofence_mm if gf_var.get() else 0.0
        in_safe_zone = (not det.found) or is_in_geofence(fx, fy, cfg.board.width_mm, active_margin, cfg.board.height_mm)

        if lost_ms > cfg.control.failsafe_timeout_ms:
            failsafe = 1
            pid.reset(reset_backlash=False)
            lpf.reset()
            jump_gate.reset()
            prev_ball_found = False
            roll_cmd, pitch_cmd = pid.neutral_tilt()
        elif not in_safe_zone:
            failsafe = 1
            geofence_tripped = True
            pid.reset(reset_backlash=False)
            jump_gate.reset()
            prev_ball_found = False
            roll_cmd, pitch_cmd = pid.neutral_tilt()
        elif det.found and active_wp is not None:
            active_wp = wp_mgr.update(fx, fy)
            if wp_mgr.goal_reached and not args.open_plate:
                roll_cmd, pitch_cmd = pid.neutral_tilt()
            elif active_wp is not None:
                out = pid.update(active_wp, (fx, fy), (vx, vy), dt_s)
                roll_cmd, pitch_cmd = out.roll_deg, out.pitch_deg
        elif (not det.found) and control_active:
            # Hold last braking/tilt command across brief (<failsafe_timeout_ms) blur dropouts
            roll_cmd, pitch_cmd = last_roll_cmd, last_pitch_cmd
        t5 = time.perf_counter()

        seq: Optional[int] = None
        if pwm_active:
            if cfg.actuator.use_seq_ack:
                seq_counter += 1
                seq = seq_counter
            if (not control_active) or failsafe or (wp_mgr.goal_reached and not args.open_plate):
                nr, np_ = pid.neutral_tilt()
                actuator.send_tilt(nr, np_, seq=seq)
            else:
                actuator.send_tilt(roll_cmd, pitch_cmd, seq=seq)
        t6 = time.perf_counter()

        ack_rtt_ms = -1.0
        if pwm_active:
            if isinstance(actuator, EnricoESP32Actuator) and seq is not None:
                t_ack_end = t6 + 0.010
                last_ack = None
                while time.perf_counter() < t_ack_end:
                    ack = actuator.poll_ack()
                    if ack is not None:
                        last_ack = ack
                        if ack.seq == seq:
                            ack_rtt_ms = ack.rtt_ms
                            break
                    time.sleep(0.0005)
                if ack_rtt_ms < 0.0 and last_ack is not None:
                    ack_rtt_ms = last_ack.rtt_ms
            else:
                ack = actuator.poll_ack()
                if ack is not None:
                    ack_rtt_ms = ack.rtt_ms

        proc_ms = (t6 - t1) * 1000.0
        queue_ms = max(0.0, (t1 - captured.t_end) * 1000.0)
        frame_to_cmd_ms = max(0.0, (t6 - captured.t_end) * 1000.0)
        total_pc_ms = max(0.0, (t6 - captured.t_start) * 1000.0)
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
                "wp_idx": wp_mgr.idx,
                "wp_x_mm": round(active_wp[0], 2) if active_wp else -1.0,
                "wp_y_mm": round(active_wp[1], 2) if active_wp else -1.0,
                "roll_cmd_deg": round(roll_cmd, 2),
                "pitch_cmd_deg": round(pitch_cmd, 2),
                "failsafe": failsafe,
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
        last_fps = 1.0 / dt_s
        last_failsafe = failsafe
        last_geofence_tripped = geofence_tripped

        render_hud_and_ui()

        if running:
            root.after(8, tick)

    present_window(root)
    root.after(8, tick)
    try:
        root.mainloop()
    finally:
        running = False
        actuator.close()
        cam.stop_and_release()
        logger.close_and_summarize()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
