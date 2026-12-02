"""Main real-time 30 Hz closed-loop labyrinth solver with debug HUD, failsafe watchdog,
and experimental CSV latency profiling.

Usage:
    python -m src.main --camera 0 --dry-run
    python -m src.main --camera 0 --backend enrico --port COM3
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np

from .actuator import create_actuator
from .config import DEFAULT_CONFIG_PATH, SystemConfig
from .control import DecoupledDualPID, WaypointManager
from .logger import RunLogger
from .planner import PlanResult, plan_centerline_astar
from .vision import FirstOrderLowPassFilter, MazeMap, VisionPipeline


def open_camera(cfg: SystemConfig, camera_override: Optional[int] = None) -> cv2.VideoCapture:
    idx = cfg.camera.index if camera_override is None else camera_override
    api = cv2.CAP_DSHOW if cfg.camera.use_dshow else cv2.CAP_ANY
    cap = cv2.VideoCapture(idx, api)
    if not cap.isOpened() and not cfg.camera.use_dshow:
        cap = cv2.VideoCapture(idx)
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
    parser.add_argument(
        "--open-plate",
        action="store_true",
        help="Ignore maze walls for blank-sheet PID verification (M3)",
    )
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
    lpf = FirstOrderLowPassFilter(cutoff_hz=cfg.filter.lpf_cutoff_hz)
    pid = DecoupledDualPID(cfg.control)
    wp_mgr = WaypointManager(acceptance_radius_mm=cfg.planner.acceptance_radius_mm)
    actuator = create_actuator(backend=backend, port=port, baud=cfg.actuator.baud)

    logs_dir = Path(args.config).resolve().parent.parent / "logs"
    logger = RunLogger(logs_dir=logs_dir, prefix=f"closedloop_{backend}")

    print(f"[INFO] Opening webcam (backend={backend}, port={port})...")
    cap = open_camera(cfg, args.camera)

    if backend != "mock":
        print(f"[INFO] Connecting actuator '{backend}' on {port}...")
        actuator.connect()
        print("[INFO] Actuator connected (starts DISARMED; press 'r' to arm, SPACE to stop).")

    maze_map: Optional[MazeMap] = None
    plan: Optional[PlanResult] = None
    pwm_active = False
    control_active = False
    show_edt = False
    geofence_mm = (
        float(args.geofence_mm)
        if args.geofence_mm is not None
        else (cfg.control.geofence_margin_mm if args.open_plate else 5.0)
    )
    geofence_enabled = geofence_mm > 0.0
    last_ball_seen_t = time.perf_counter()
    seq_counter = 0
    if args.open_plate:
        goal_mm: Tuple[float, float] = (cfg.board.width_mm * 0.5, cfg.board.height_mm * 0.5)
    else:
        goal_mm = (float(cfg.planner.goal_xy_mm[0]), float(cfg.planner.goal_xy_mm[1]))
    clicked_goal_mm: Optional[Tuple[float, float]] = None

    def on_mouse(event: int, x: int, y: int, _flags: int, _param: object) -> None:
        nonlocal clicked_goal_mm
        if event == cv2.EVENT_LBUTTONDOWN:
            gx_mm = x * cfg.board.mm_per_px
            gy_mm = y * cfg.board.mm_per_px
            if args.open_plate and geofence_enabled and geofence_mm > 0.0:
                m = geofence_mm
                gx_mm = max(m, min(cfg.board.width_mm - m, gx_mm))
                gy_mm = max(m, min(cfg.board.height_mm - m, gy_mm))
            clicked_goal_mm = (gx_mm, gy_mm)

    win_name = "Labyrinth Solver - Rectified Closed-Loop"
    cv2.namedWindow(win_name)
    cv2.setMouseCallback(win_name, on_mouse)

    t_start = time.perf_counter()
    t_prev = t_start

    print(
        "\nControls:\n"
        "  c     : Recalibrate homography from 4 colored markers\n"
        "  m     : Segment maze (Otsu) + compute EDT + replan A*\n"
        "  Click : Set Goal position & replan A*\n"
        "  e     : Toggle EDT heatmap overlay\n"
        "  g     : Toggle geofence ON/OFF\n"
        "  r     : ARM / PAUSE closed-loop PID (keeps PWM ON at level trim)\n"
        "  d/SPC : STOP PWM (emergency stop / disarm servos)\n"
        "  q/ESC : Quit & print experimental latency benchmark\n"
    )

    try:
        while True:
            t0 = time.perf_counter()
            ok, raw_frame = cap.read()
            t1 = time.perf_counter()
            if not ok or raw_frame is None:
                continue

            frame = vision.undistort(raw_frame)
            if vision.H is None:
                corners, _ = vision.detect_colored_markers(frame)
                if corners is not None:
                    vision.compute_homography(corners)
                    print("[INFO] Homography calibrated automatically from 4 colored markers.")
                else:
                    vis = frame.copy()
                    cv2.putText(
                        vis,
                        "No Homography! Run tools/calibrate_vision.py or show 4 colored markers",
                        (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 0, 255),
                        2,
                    )
                    cv2.imshow(win_name, vis)
                    if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                        break
                    continue

            rect = vision.rectify(frame)
            t2 = time.perf_counter()

            # Segment maze automatically once upon first rectified frame (unless --open-plate)
            if not args.open_plate and maze_map is None:
                maze_map = vision.segment_maze(rect, mask_out_ball=True)
                print(f"[INFO] Maze segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")

            det, _ = vision.detect_ball(rect)
            t3 = time.perf_counter()

            dt_s = max(1e-4, t0 - t_prev)
            t_prev = t0

            if det.found:
                last_ball_seen_t = t3
                fx, fy, vx, vy = lpf.update(det.x_mm, det.y_mm, dt_s)
            else:
                fx, fy, vx, vy = (lpf._pos[0], lpf._pos[1], 0.0, 0.0) if lpf._pos else (0.0, 0.0, 0.0, 0.0)
            t4 = time.perf_counter()

            # Replan on goal click or initial detection
            if clicked_goal_mm is not None:
                goal_mm = clicked_goal_mm
                clicked_goal_mm = None
                plan = None

            if plan is None and det.found:
                if args.open_plate:
                    plan = PlanResult(
                        success=True,
                        path_cells=[],
                        waypoints_mm=[(fx, fy), goal_mm],
                        expanded_nodes=0,
                    )
                    wp_mgr.set_waypoints(plan.waypoints_mm)
                    print(f"[INFO] Open-plate target set to ({goal_mm[0]:.1f}, {goal_mm[1]:.1f}) mm.")
                elif maze_map is not None:
                    t_plan0 = time.perf_counter()
                    plan = plan_centerline_astar(
                        maze_map.occupancy_grid,
                        maze_map.edt_mm_grid,
                        start_mm=(fx, fy),
                        goal_mm=goal_mm,
                        board_mm=cfg.board.width_mm,
                        edt_weight=cfg.planner.edt_weight,
                        los_min_clearance_mm=cfg.planner.los_min_clearance_mm,
                    )
                    plan_ms = (time.perf_counter() - t_plan0) * 1000.0
                    if plan.success:
                        wp_mgr.set_waypoints(plan.waypoints_mm)
                        wps_rounded = [[round(wx, 2), round(wy, 2)] for wx, wy in plan.waypoints_mm]
                        print(
                            f"[INFO] A* solved in {plan_ms:.2f} ms "
                            f"({plan.expanded_nodes} nodes, {len(plan.waypoints_mm)} waypoints)."
                        )
                        print(f"[INFO] Waypoints (mm): {[tuple(p) for p in wps_rounded]}")
                        cv2.imwrite(str(logs_dir / "last_rectified_clean.png"), rect)
                        cv2.imwrite(str(logs_dir / "last_walls_bin.png"), maze_map.walls_bin_px)
                        (logs_dir / "last_maze_export.json").write_text(
                            json.dumps(
                                {
                                    "board_width_mm": cfg.board.width_mm,
                                    "board_height_mm": cfg.board.height_mm,
                                    "grid_shape": list(maze_map.occupancy_grid.shape),
                                    "start_mm": [round(fx, 2), round(fy, 2)],
                                    "goal_mm": [round(goal_mm[0], 2), round(goal_mm[1], 2)],
                                    "waypoints_mm": wps_rounded,
                                },
                                indent=2,
                            ),
                            encoding="utf-8",
                        )
                    else:
                        print(f"[WARN] A* found no path to goal {goal_mm} ({plan_ms:.2f} ms).")

            # Failsafe, geofence & PID regulation
            failsafe = 0
            geofence_tripped = False
            roll_cmd, pitch_cmd = pid.neutral_tilt()
            active_wp = wp_mgr.active_waypoint
            lost_ms = (t4 - last_ball_seen_t) * 1000.0
            active_margin = geofence_mm if geofence_enabled else 0.0
            in_safe_zone = (not det.found) or is_in_geofence(
                fx, fy, cfg.board.width_mm, active_margin, cfg.board.height_mm
            )

            if lost_ms > cfg.control.failsafe_timeout_ms:
                failsafe = 1
                pid.reset()
                lpf.reset()
                roll_cmd, pitch_cmd = pid.neutral_tilt()
            elif not in_safe_zone:
                failsafe = 1
                geofence_tripped = True
                pid.reset()
                roll_cmd, pitch_cmd = pid.neutral_tilt()
            elif det.found and active_wp is not None:
                active_wp = wp_mgr.update(fx, fy)
                if wp_mgr.goal_reached and not args.open_plate:
                    roll_cmd, pitch_cmd = pid.neutral_tilt()
                elif active_wp is not None:
                    out = pid.update(active_wp, (fx, fy), (vx, vy), dt_s)
                    roll_cmd, pitch_cmd = out.roll_deg, out.pitch_deg
            t5 = time.perf_counter()

            # Actuator transmission
            ack_rtt_ms = -1.0
            if pwm_active:
                seq = None
                if cfg.actuator.use_seq_ack:
                    seq_counter += 1
                    seq = seq_counter
                if (not control_active) or failsafe or (wp_mgr.goal_reached and not args.open_plate):
                    neutral_r, neutral_p = pid.neutral_tilt()
                    actuator.send_tilt(neutral_r, neutral_p, seq=seq)
                else:
                    actuator.send_tilt(roll_cmd, pitch_cmd, seq=seq)
                ack = actuator.poll_ack()
                if ack is not None:
                    ack_rtt_ms = ack.rtt_ms
            t6 = time.perf_counter()

            # Log real experimental timings
            logger.log(
                {
                    "t_s": round(t0 - t_start, 4),
                    "dt_ms": round(dt_s * 1000.0, 3),
                    "t_capture_ms": round((t1 - t0) * 1000.0, 3),
                    "t_rectify_ms": round((t2 - t1) * 1000.0, 3),
                    "t_ball_ms": round((t3 - t2) * 1000.0, 3),
                    "t_filter_ms": round((t4 - t3) * 1000.0, 3),
                    "t_control_ms": round((t5 - t4) * 1000.0, 3),
                    "t_uart_write_ms": round((t6 - t5) * 1000.0, 3),
                    "t_total_pc_ms": round((t6 - t0) * 1000.0, 3),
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

            # Debug HUD rendering
            hud = rect.copy()
            if show_edt and maze_map is not None:
                edt_norm = cv2.normalize(maze_map.edt_mm_grid, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
                edt_color = cv2.applyColorMap(
                    cv2.resize(edt_norm, (cfg.board.rectified_w_px, cfg.board.rectified_h_px)), cv2.COLORMAP_VIRIDIS
                )
                hud = cv2.addWeighted(hud, 0.55, edt_color, 0.45, 0)
            elif maze_map is not None:
                wall_tint = np.zeros_like(hud)
                wall_tint[maze_map.walls_bin_px > 0] = (0, 0, 180)
                hud = cv2.addWeighted(hud, 0.85, wall_tint, 0.35, 0)

            ppm = cfg.board.px_per_mm
            if geofence_enabled and geofence_mm > 0.0:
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

            if det.found:
                bx, by = int(round(fx * ppm)), int(round(fy * ppm))
                cv2.circle(hud, (bx, by), 7, (0, 255, 0), 2)
                cv2.arrowedLine(hud, (bx, by), (int(bx + vx * 0.15), int(by + vy * 0.15)), (0, 255, 0), 2)

            if not pwm_active:
                status = "PWM OFF"
            elif control_active:
                status = "ACTIVE"
            else:
                status = "HOLD"
            if geofence_tripped:
                status += " [GEOFENCE]"
            elif failsafe:
                status += " [FAILSAFE]"
            elif wp_mgr.goal_reached and not args.open_plate:
                status += " [GOAL]"
            cv2.putText(
                hud,
                f"{status} | FPS:{1.0/dt_s:4.1f} | PC:{(t6-t0)*1000:4.1f}ms | R:{roll_cmd:+.1f} P:{pitch_cmd:+.1f}",
                (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0) if (pwm_active and control_active and not failsafe) else (0, 180, 255),
                2,
            )
            cv2.imshow(win_name, hud)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key in (ord(" "), ord("d")):
                pwm_active = False
                control_active = False
                actuator.stop()
                pid.reset()
                print("[STOP PWM] Servos stopped / disarmed.")
            elif key == ord("r"):
                if not pwm_active:
                    if actuator.enable():
                        pwm_active = True
                        control_active = True
                        pid.reset()
                        print("[INFO] PWM ARMED & closed-loop PID ACTIVE (press 'r' to pause in HOLD, 'd'/SPACE for PWM OFF).")
                    else:
                        print("[WARN] Failed to enable actuator.")
                elif control_active:
                    control_active = False
                    pid.reset()
                    print("[INFO] Closed-loop PID PAUSED (HOLDING level trim with PWM ON).")
                else:
                    control_active = True
                    pid.reset()
                    print("[INFO] Closed-loop PID RESUMED.")
            elif key == ord("c"):
                corners, _ = vision.detect_colored_markers(frame)
                if corners is not None:
                    vision.compute_homography(corners)
                    cfg.save(args.config)
                    maze_map = None
                    plan = None
                    print("[INFO] Homography updated & saved.")
                else:
                    print("[WARN] Could not detect 4 colored markers.")
            elif key == ord("m") and not args.open_plate:
                maze_map = vision.segment_maze(rect, mask_out_ball=True)
                plan = None
                print(f"[INFO] Maze re-segmented (mode={cfg.maze.wall_mode}, Otsu={maze_map.otsu_threshold:.1f}).")
            elif key == ord("e"):
                show_edt = not show_edt
            elif key == ord("g"):
                geofence_enabled = not geofence_enabled
                if geofence_enabled and geofence_mm <= 0.0:
                    geofence_mm = cfg.control.geofence_margin_mm if cfg.control.geofence_margin_mm > 0.0 else 18.0
                print(f"[INFO] Geofence {'ON' if geofence_enabled else 'OFF'} ({geofence_mm:.1f} mm).")

    finally:
        actuator.close()
        cap.release()
        cv2.destroyAllWindows()
        logger.close_and_summarize()


if __name__ == "__main__":
    main()
