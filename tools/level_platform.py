"""Vision-Based Platform Leveling, Stiction & Axis-Sign Verification Dashboard (M2).

Single resizable dark-theme window with draggable splitter, live rectified view,
operational safety buttons, stiction sweep, manual trim pad, and English legend.

Usage:
    python tools/level_platform.py --camera 1 --port COM7
    python tools/level_platform.py --camera 1 --dry-run
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
import tkinter as tk
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.actuator import create_actuator
from src.config import DEFAULT_CONFIG_PATH, SystemConfig
from src.control import axes_to_tilt
from src.main import is_in_geofence, open_camera
from src.ui_tk import (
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
from src.vision import FirstOrderLowPassFilter, VisionPipeline


def _clamp(val: float, limit: float) -> float:
    return max(-limit, min(limit, val))


def infer_axis_signs(
    dx_roll: float,
    dy_roll: float,
    dx_pitch: float,
    dy_pitch: float,
) -> Tuple[bool, bool, bool]:
    """Infer (invert_x, invert_y, swap_xy) from +ROLL and +PITCH ball displacements (mm)."""
    if abs(dx_roll) > abs(dy_roll) and abs(dy_pitch) > abs(dx_pitch):
        swap_xy = True
        invert_x = dx_roll < 0.0
        invert_y = dy_pitch < 0.0
    else:
        swap_xy = False
        invert_x = dx_pitch < 0.0
        invert_y = dy_roll > 0.0
    return (invert_x, invert_y, swap_xy)


def main() -> None:
    parser = argparse.ArgumentParser(description="Vision-Based Platform Leveling Tool (M2)")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None)
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--backend", type=str, default=None, choices=["enrico", "zephyr", "mock"])
    parser.add_argument("--dry-run", action="store_true", help="Force MockActuator (no hardware)")
    parser.add_argument("--max-deg", type=float, default=6.0, help="Max tilt clamp during leveling (deg)")
    parser.add_argument("--geofence-mm", type=float, default=None, help="Border safety margin (mm)")
    args = parser.parse_args()

    cfg = SystemConfig.load(args.config)
    backend = "mock" if args.dry_run else (args.backend or cfg.actuator.backend)
    port = args.port or cfg.actuator.port
    max_deg = abs(float(args.max_deg))
    geofence_mm = cfg.control.geofence_margin_mm if args.geofence_mm is None else float(args.geofence_mm)

    vision = VisionPipeline(cfg)
    lpf = FirstOrderLowPassFilter(cutoff_hz=cfg.filter.lpf_cutoff_hz)
    actuator = create_actuator(backend=backend, port=port, baud=cfg.actuator.baud)

    print(f"[INFO] Opening webcam (backend={backend}, port={port}, max_deg=±{max_deg:.2f}°, geofence={geofence_mm:.1f} mm)...")
    cam = ThreadedCamera(open_camera(cfg, args.camera))

    if backend != "mock":
        print(f"[INFO] Connecting actuator '{backend}' on {port}...")
        actuator.connect()
        print("[INFO] Actuator connected (starts PWM OFF; press 'r' to arm, 'd'/SPACE to stop PWM).")

    root = tk.Tk()
    configure_root(
        root,
        f"Robotic Labyrinth — Leveling & Stiction ({backend}:{port})",
        "1320x840",
        (900, 560),
        defer_show=True,
    )

    paned = make_paned(root, orient=tk.HORIZONTAL)
    paned.pack(fill=tk.BOTH, expand=True)

    video_pane = VideoPane(paned, "Rectified Platform View (M2)", f"Clamp ±{max_deg:.1f}°")
    side = ScrollableSidePanel(paned, width=400)
    paned.add(video_pane, stretch="always", minsize=460)
    paned.add(side, stretch="never", minsize=330)

    armed = False
    mode = "HOLD"  # "HOLD" | "AUTO" | "VERIFY" | "STICTION"
    pause_reason = ""
    last_ball_seen_t = time.perf_counter()
    seq_counter = 0

    kp_lvl, kd_lvl, ki_lvl = 0.080, 0.050, 0.025
    vel_deadband_mm_s = 2.0
    roll_int = cfg.control.roll_trim_deg
    pitch_int = cfg.control.pitch_trim_deg

    stiction_steps: Tuple[Tuple[str, int, int], ...] = (
        ("+ROLL", 1, 0),
        ("-ROLL", -1, 0),
        ("+PITCH", 0, 1),
        ("-PITCH", 0, -1),
    )
    stiction_idx = 0
    stiction_results: Dict[str, Tuple[float, float, float]] = {}
    stiction_step_deg = 0.2
    stiction_step_period_s = 0.60
    stiction_move_thresh_mm = 6.0
    sweep_start_pos: Optional[Tuple[float, float]] = None
    sweep_last_step_t = 0.0
    sweep_mag_deg = 0.0

    settle_start_t: Optional[float] = None
    settle_samples: List[Tuple[float, float]] = []
    verify_start_t: Optional[float] = None
    verify_start_pos: Optional[Tuple[float, float]] = None
    verify_speeds: List[float] = []
    last_verify_summary = "--"

    center_mm = (cfg.board.width_mm * 0.5, cfg.board.height_mm * 0.5)
    t_prev = time.perf_counter()
    fps_ema = 20.0
    latest_frame = None
    latest_rect = None
    latest_ball = (False, 0.0, 0.0)
    last_frame_seq = -1
    ui_dirty = False
    last_roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
    last_pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)
    last_vel = (0.0, 0.0)
    last_det_found = False

    inv_x_var = tk.BooleanVar(value=cfg.control.invert_x)
    inv_y_var = tk.BooleanVar(value=cfg.control.invert_y)
    swap_xy_var = tk.BooleanVar(value=cfg.control.swap_xy)
    gf_var = tk.BooleanVar(value=geofence_mm > 0.0)

    banner = StatusBanner(side.body, "PWM OFF [HOLD]")
    tel_card = Card(side.body, "Live Telemetry")
    telemetry = TelemetryGrid(
        tel_card.body,
        ["FPS", "Trim (R / P)", "Command (R / P)", "Ball (x, y)", "Velocity", "Stiction / Drift"],
    )

    def mark_dirty() -> None:
        nonlocal ui_dirty
        ui_dirty = True

    def stop_pwm() -> None:
        nonlocal armed, mode, pause_reason, settle_start_t, verify_start_t, sweep_start_pos
        nonlocal last_roll_cmd, last_pitch_cmd
        armed = False
        mode = "HOLD"
        pause_reason = "PWM OFF"
        settle_start_t = None
        verify_start_t = None
        sweep_start_pos = None
        last_roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
        last_pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)
        actuator.stop()
        mark_dirty()
        print("[STOP PWM] Servos disarmed (PWM OFF).")

    def arm_or_pause() -> None:
        nonlocal armed, mode, pause_reason, settle_start_t, verify_start_t, sweep_start_pos
        nonlocal last_roll_cmd, last_pitch_cmd
        if not armed:
            if actuator.enable():
                armed = True
                mode = "HOLD"
                pause_reason = ""
                last_roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
                last_pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)
                mark_dirty()
                print("[INFO] PWM ARMED (HOLDING current trim; press 'd' or SPACE to cut PWM).")
            else:
                print("[WARN] Failed to enable actuator.")
        elif mode != "HOLD":
            mode = "HOLD"
            pause_reason = "PAUSED"
            settle_start_t = None
            settle_samples.clear()
            verify_start_t = None
            sweep_start_pos = None
            last_roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
            last_pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)
            mark_dirty()
            print("[INFO] Paused into HOLD (PWM stays ON at current trim).")

    def nudge_trim(d_roll: float, d_pitch: float) -> None:
        nonlocal mode, pause_reason, last_roll_cmd, last_pitch_cmd
        mode = "HOLD"
        pause_reason = ""
        if d_roll != 0.0:
            cfg.control.roll_trim_deg = round(_clamp(cfg.control.roll_trim_deg + d_roll, max_deg), 3)
        if d_pitch != 0.0:
            cfg.control.pitch_trim_deg = round(_clamp(cfg.control.pitch_trim_deg + d_pitch, max_deg), 3)
        last_roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
        last_pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)
        mark_dirty()

    def zero_trim() -> None:
        nonlocal mode, pause_reason, roll_int, pitch_int, last_roll_cmd, last_pitch_cmd
        mode = "HOLD"
        pause_reason = "RESET"
        cfg.control.roll_trim_deg = 0.0
        cfg.control.pitch_trim_deg = 0.0
        roll_int = 0.0
        pitch_int = 0.0
        last_roll_cmd = 0.0
        last_pitch_cmd = 0.0
        mark_dirty()

    def toggle_auto_level() -> None:
        nonlocal mode, pause_reason, roll_int, pitch_int, settle_start_t
        if not armed:
            print("[WARN] Arm PWM first ('r') before starting AUTO-LEVEL.")
            return
        if mode == "AUTO":
            mode = "HOLD"
            pause_reason = "PAUSED"
            settle_start_t = None
            settle_samples.clear()
        else:
            roll_int = _clamp(cfg.control.roll_trim_deg, max_deg)
            pitch_int = _clamp(cfg.control.pitch_trim_deg, max_deg)
            settle_start_t = None
            settle_samples.clear()
            pause_reason = ""
            mode = "AUTO"
            print("[INFO] AUTO-LEVEL started. Ensure axis signs were checked first!")
        mark_dirty()

    def start_stiction_step() -> None:
        nonlocal mode, pause_reason, stiction_idx, sweep_start_pos, sweep_mag_deg, sweep_last_step_t
        if not armed:
            print("[WARN] Arm PWM first ('r') before starting stiction sweep.")
            return
        if not latest_ball[0]:
            print("[WARN] Place ball inside view before starting stiction sweep.")
            return
        if mode == "STICTION":
            mode = "HOLD"
            sweep_start_pos = None
            pause_reason = "STICTION PAUSED"
            mark_dirty()
            return
        if stiction_idx >= 4:
            stiction_idx = 0
            stiction_results.clear()
        lbl = stiction_steps[stiction_idx][0]
        sweep_start_pos = (latest_ball[1], latest_ball[2])
        sweep_mag_deg = 0.0
        sweep_last_step_t = time.perf_counter()
        pause_reason = ""
        mode = "STICTION"
        mark_dirty()
        print(f"[STICTION] Starting step {stiction_idx + 1}/4: {lbl} (0.2 deg / 0.6 s)...")

    def reset_stiction() -> None:
        nonlocal mode, pause_reason, stiction_idx, sweep_start_pos
        mode = "HOLD"
        sweep_start_pos = None
        stiction_idx = 0
        stiction_results.clear()
        pause_reason = "STICTION RESET"
        mark_dirty()
        print("[STICTION] Sequence reset to step 1/4.")

    def start_verify() -> None:
        nonlocal mode, pause_reason, verify_start_t, verify_start_pos
        if not armed:
            print("[WARN] Arm PWM first ('r') before running drift verify.")
            return
        verify_start_t = None
        verify_start_pos = None
        verify_speeds.clear()
        pause_reason = ""
        mode = "VERIFY"
        mark_dirty()
        print("[INFO] Starting 5.0 s open-loop drift verification...")

    def sync_signs_from_vars() -> None:
        nonlocal mode
        mode = "HOLD"
        cfg.control.invert_x = bool(inv_x_var.get())
        cfg.control.invert_y = bool(inv_y_var.get())
        cfg.control.swap_xy = bool(swap_xy_var.get())
        mark_dirty()
        print(f"[SIGNS] invert_x={cfg.control.invert_x}, invert_y={cfg.control.invert_y}, swap_xy={cfg.control.swap_xy}")

    def recalibrate_h() -> None:
        nonlocal latest_rect
        if latest_frame is None:
            return
        corners, _ = vision.detect_colored_markers(latest_frame)
        if corners is not None:
            vision.compute_homography(corners)
            latest_rect = vision.rectify(latest_frame)
            mark_dirty()
            print("[INFO] Homography updated from 4 corner markers.")
        else:
            print("[WARN] Fewer than 4 valid corner markers detected.")

    def save_config() -> None:
        cfg.save(args.config)
        print(
            f"[SAVED] roll_trim={cfg.control.roll_trim_deg:+.3f}°, "
            f"pitch_trim={cfg.control.pitch_trim_deg:+.3f}°, "
            f"signs=({cfg.control.invert_x}, {cfg.control.invert_y}, {cfg.control.swap_xy}) -> {args.config}"
        )

    safe_card = Card(side.body, "Safety & Calibration Modes")
    r1 = tk.Frame(safe_card.body, bg=THEME["card"])
    r1.pack(fill=tk.X, pady=(0, 4))
    make_button(r1, "ARM / HOLD (r)", arm_or_pause, bg=THEME["green_dark"], fg="#ECFDF5").pack(
        side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
    )
    make_button(r1, "STOP PWM (d / SPACE)", stop_pwm, bg=THEME["red_dark"], fg="#FEF2F2").pack(
        side=tk.LEFT, fill=tk.X, expand=True
    )
    r2 = tk.Frame(safe_card.body, bg=THEME["card"])
    r2.pack(fill=tk.X, pady=(0, 4))
    make_button(r2, "4-Step STICTION (b)", start_stiction_step).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    make_button(r2, "Reset Sweep (B)", reset_stiction).pack(side=tk.LEFT, fill=tk.X, expand=True)
    r3 = tk.Frame(safe_card.body, bg=THEME["card"])
    r3.pack(fill=tk.X)
    make_button(r3, "AUTO-LEVEL (a)", toggle_auto_level).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    make_button(r3, "VERIFY 5s (v)", start_verify).pack(side=tk.LEFT, fill=tk.X, expand=True)

    trim_card = Card(side.body, "Manual Trim Pad")
    tr1 = tk.Frame(trim_card.body, bg=THEME["card"])
    tr1.pack(fill=tk.X, pady=(0, 4))
    make_button(tr1, "Pitch +0.5 (i)", lambda: nudge_trim(0.0, 0.50)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    make_button(tr1, "Pitch -0.5 (k)", lambda: nudge_trim(0.0, -0.50)).pack(side=tk.LEFT, fill=tk.X, expand=True)
    tr2 = tk.Frame(trim_card.body, bg=THEME["card"])
    tr2.pack(fill=tk.X, pady=(0, 4))
    make_button(tr2, "Roll -0.5 (j)", lambda: nudge_trim(-0.50, 0.0)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    make_button(tr2, "Roll +0.5 (l)", lambda: nudge_trim(0.50, 0.0)).pack(side=tk.LEFT, fill=tk.X, expand=True)
    tr3 = tk.Frame(trim_card.body, bg=THEME["card"])
    tr3.pack(fill=tk.X, pady=(0, 4))
    make_button(tr3, "P +0.1 (I)", lambda: nudge_trim(0.0, 0.10)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
    make_button(tr3, "P -0.1 (K)", lambda: nudge_trim(0.0, -0.10)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
    make_button(tr3, "R -0.1 (J)", lambda: nudge_trim(-0.10, 0.0)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
    make_button(tr3, "R +0.1 (L)", lambda: nudge_trim(0.10, 0.0)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))
    make_button(trim_card.body, "Zero Trim (0)", zero_trim).pack(fill=tk.X)

    cfg_card = Card(side.body, "Axis Signs & Configuration")
    sr = tk.Frame(cfg_card.body, bg=THEME["card"])
    sr.pack(fill=tk.X, pady=(0, 4))
    make_checkbutton(sr, "invert_x (x)", inv_x_var, sync_signs_from_vars).pack(side=tk.LEFT, expand=True)
    make_checkbutton(sr, "invert_y (y)", inv_y_var, sync_signs_from_vars).pack(side=tk.LEFT, expand=True)
    make_checkbutton(sr, "swap_xy (p)", swap_xy_var, sync_signs_from_vars).pack(side=tk.LEFT, expand=True)
    def toggle_geofence() -> None:
        nonlocal geofence_mm
        if gf_var.get() and geofence_mm <= 0.0:
            geofence_mm = cfg.control.geofence_margin_mm if cfg.control.geofence_margin_mm > 0.0 else 18.0
        mark_dirty()

    make_checkbutton(cfg_card.body, "Enable Border Geofence (g)", gf_var, toggle_geofence).pack(fill=tk.X, pady=(0, 4))
    cr = tk.Frame(cfg_card.body, bg=THEME["card"])
    cr.pack(fill=tk.X)
    make_button(cr, "Recalibrate H (c)", recalibrate_h).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    make_button(cr, "Save Config (s)", save_config, bg=THEME["green_dark"], fg="#ECFDF5").pack(
        side=tk.LEFT, fill=tk.X, expand=True
    )

    LegendCard(
        side.body,
        color_items=(
            (THEME["green"], "Tracked ball centroid & velocity arrow"),
            (THEME["accent"], "Board center target & 15 mm settle zone"),
            ("#FACC15", "Border safety geofence boundary"),
        ),
        shortcut_items=(
            ("r", "Arm PWM / Pause into HOLD"),
            ("d / SPACE", "Emergency STOP PWM"),
            ("b / B", "Next stiction sweep / Reset"),
            ("a / v", "Auto-level / 5s drift verify"),
            ("i k j l", "Trim ±0.50° (Shift: ±0.10°)"),
            ("x y p g", "Toggle signs / Geofence"),
            ("c / s / q", "Recalibrate H / Save / Quit"),
        ),
    )

    running = True

    def on_close() -> None:
        nonlocal running
        running = False
        root.quit()

    def on_key(event: tk.Event) -> Optional[str]:  # type: ignore[type-arg]
        nonlocal geofence_mm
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
        elif ch in ("i", "I"):
            nudge_trim(0.0, 0.10 if ch == "I" else 0.50)
        elif ch in ("k", "K"):
            nudge_trim(0.0, -0.10 if ch == "K" else -0.50)
        elif ch in ("j", "J"):
            nudge_trim(-0.10 if ch == "J" else -0.50, 0.0)
        elif ch in ("l", "L"):
            nudge_trim(0.10 if ch == "L" else 0.50, 0.0)
        elif ch == "x":
            inv_x_var.set(not inv_x_var.get())
            sync_signs_from_vars()
        elif ch == "y":
            inv_y_var.set(not inv_y_var.get())
            sync_signs_from_vars()
        elif ch == "p":
            swap_xy_var.set(not swap_xy_var.get())
            sync_signs_from_vars()
        elif ch == "g":
            gf_var.set(not gf_var.get())
            toggle_geofence()
        elif ch == "0":
            zero_trim()
        elif ch == "a":
            toggle_auto_level()
        elif ch == "b":
            start_stiction_step()
        elif ch == "B":
            reset_stiction()
        elif ch == "v":
            start_verify()
        elif ch == "c":
            recalibrate_h()
        elif ch == "s":
            save_config()
        return None

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.bind("<KeyPress>", on_key)

    def refresh_ui(
        now: float,
        roll_cmd: float,
        pitch_cmd: float,
        fx: float,
        fy: float,
        vx: float,
        vy: float,
        det_found: bool,
    ) -> None:
        if latest_rect is not None:
            hud = latest_rect.copy()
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
            cx_px, cy_px = int(round(center_mm[0] * ppm)), int(round(center_mm[1] * ppm))
            cv2.drawMarker(hud, (cx_px, cy_px), (255, 180, 0), cv2.MARKER_CROSS, 22, 1)
            cv2.circle(hud, (cx_px, cy_px), int(round(15.0 * ppm)), (255, 180, 0), 1)
            if det_found:
                bx, by = int(round(fx * ppm)), int(round(fy * ppm))
                cv2.circle(hud, (bx, by), 7, (0, 255, 0), 2)
                cv2.arrowedLine(hud, (bx, by), (int(bx + vx * 0.2), int(by + vy * 0.2)), (0, 255, 0), 2)

            video_pane.set_subtitle(f"{cfg.board.width_mm:.0f}x{cfg.board.height_mm:.0f} mm | FPS {fps_ema:.1f}")
            video_pane.update_frame(hud)

        state_txt = f"{'PWM ON' if armed else 'PWM OFF'} [{mode}]"
        if pause_reason:
            state_txt += f" ({pause_reason})"
        if mode == "AUTO" and settle_start_t is not None:
            state_txt += f" {now - settle_start_t:.1f}/2.0s"
        elif mode == "VERIFY" and verify_start_t is not None:
            state_txt += f" {now - verify_start_t:.1f}/5.0s"
        elif mode == "STICTION":
            cur_lbl = stiction_steps[min(stiction_idx, 3)][0]
            state_txt += f" {stiction_idx + 1}/4 {cur_lbl}:{sweep_mag_deg:.1f}°"

        tone = (
            "muted"
            if not armed
            else ("red" if pause_reason in ("GEOFENCE", "BALL LOST") else ("green" if mode in ("AUTO", "STICTION", "VERIFY") else "accent"))
        )
        banner.set(state_txt, tone)
        telemetry.set("FPS", f"{fps_ema:.1f}")
        telemetry.set("Trim (R / P)", f"{cfg.control.roll_trim_deg:+.2f}° / {cfg.control.pitch_trim_deg:+.2f}°")
        telemetry.set("Command (R / P)", f"{roll_cmd:+.2f}° / {pitch_cmd:+.2f}°")
        telemetry.set("Ball (x, y)", f"{fx:.1f}, {fy:.1f} mm" if det_found else "NOT FOUND")
        telemetry.set("Velocity", f"{vx:+.1f}, {vy:+.1f} mm/s" if det_found else "--")
        telemetry.set("Stiction / Drift", last_verify_summary)

    def tick() -> None:
        nonlocal t_prev, fps_ema, latest_frame, latest_rect, latest_ball, last_ball_seen_t, seq_counter
        nonlocal last_frame_seq, ui_dirty, last_roll_cmd, last_pitch_cmd, last_vel, last_det_found
        nonlocal mode, pause_reason, roll_int, pitch_int, settle_start_t
        nonlocal verify_start_t, verify_start_pos, last_verify_summary
        nonlocal stiction_idx, sweep_start_pos, sweep_last_step_t, sweep_mag_deg

        if not running:
            return

        captured = cam.get_latest(last_frame_seq)
        if captured is None:
            if ui_dirty:
                ui_dirty = False
                refresh_ui(
                    time.perf_counter(),
                    last_roll_cmd,
                    last_pitch_cmd,
                    latest_ball[1],
                    latest_ball[2],
                    last_vel[0],
                    last_vel[1],
                    last_det_found,
                )
            if running:
                root.after(10, tick)
            return

        last_frame_seq = captured.seq
        ui_dirty = False
        frame = vision.undistort(captured.frame)
        latest_frame = frame
        now = captured.t_end
        dt_s = max(1e-4, now - t_prev)
        t_prev = now
        fps_ema = 0.85 * fps_ema + 0.15 * (1.0 / dt_s)

        if vision.H is None:
            corners, _ = vision.detect_colored_markers(frame)
            if corners is not None:
                vision.compute_homography(corners)
                print("[INFO] Homography calibrated automatically from 4 markers.")
            else:
                vis = frame.copy()
                cv2.putText(vis, "No Homography! Press 'c' or run calibrate_vision.py", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
                video_pane.update_frame(vis)
                banner.set("NO HOMOGRAPHY", "red")
                if running:
                    root.after(10, tick)
                return

        rect = vision.rectify(frame)
        latest_rect = rect
        det, _ = vision.detect_ball(rect)
        if det.found:
            last_ball_seen_t = now
            fx, fy, vx, vy = lpf.update(det.x_mm, det.y_mm, dt_s)
        else:
            fx, fy, vx, vy = (lpf._pos[0], lpf._pos[1], 0.0, 0.0) if lpf._pos else (0.0, 0.0, 0.0, 0.0)
        latest_ball = (det.found, fx, fy)
        last_vel = (vx, vy)
        last_det_found = det.found

        lost_ms = (now - last_ball_seen_t) * 1000.0
        active_gf = geofence_mm if gf_var.get() else 0.0
        in_safe = (not det.found) or is_in_geofence(fx, fy, cfg.board.width_mm, active_gf, cfg.board.height_mm)

        roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
        pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)

        if armed and mode in ("AUTO", "VERIFY", "STICTION"):
            if lost_ms > 300.0:
                mode = "HOLD"
                pause_reason = "BALL LOST"
                settle_start_t = None
                settle_samples.clear()
                verify_start_t = None
                sweep_start_pos = None
                print(f"[SAFE] {pause_reason} (lost {lost_ms:.0f} ms). Holding trim.")
            elif not in_safe:
                mode = "HOLD"
                pause_reason = "GEOFENCE"
                settle_start_t = None
                settle_samples.clear()
                verify_start_t = None
                sweep_start_pos = None
                print(f"[SAFE] {pause_reason} at ({fx:.1f}, {fy:.1f}) mm. Holding trim.")

        if armed and mode == "AUTO" and det.found:
            ex = center_mm[0] - fx
            ey = center_mm[1] - fy
            vx_eff = 0.0 if abs(vx) < vel_deadband_mm_s else vx
            vy_eff = 0.0 if abs(vy) < vel_deadband_mm_s else vy
            ux_pd = kp_lvl * ex - kd_lvl * vx_eff
            uy_pd = kp_lvl * ey - kd_lvl * vy_eff
            roll_pd, pitch_pd = axes_to_tilt(ux_pd, uy_pd, cfg.control.invert_x, cfg.control.invert_y, cfg.control.swap_xy)
            d_roll_i, d_pitch_i = axes_to_tilt(
                ki_lvl * ex * dt_s, ki_lvl * ey * dt_s, cfg.control.invert_x, cfg.control.invert_y, cfg.control.swap_xy
            )
            prop_roll_i = _clamp(roll_int + d_roll_i, max_deg)
            prop_pitch_i = _clamp(pitch_int + d_pitch_i, max_deg)
            u_roll_unsat = roll_pd + prop_roll_i
            u_pitch_unsat = pitch_pd + prop_pitch_i
            if abs(u_roll_unsat) <= max_deg or (u_roll_unsat * d_roll_i < 0.0):
                roll_int = prop_roll_i
            if abs(u_pitch_unsat) <= max_deg or (u_pitch_unsat * d_pitch_i < 0.0):
                pitch_int = prop_pitch_i
            roll_cmd = _clamp(roll_pd + roll_int, max_deg)
            pitch_cmd = _clamp(pitch_pd + pitch_int, max_deg)

            if abs(vx) < 3.0 and abs(vy) < 3.0 and math.hypot(ex, ey) < 15.0:
                if settle_start_t is None:
                    settle_start_t = now
                    settle_samples.clear()
                settle_samples.append((roll_cmd, pitch_cmd))
                if (now - settle_start_t) >= 2.0 and len(settle_samples) >= 5:
                    mean_r = sum(s[0] for s in settle_samples) / len(settle_samples)
                    mean_p = sum(s[1] for s in settle_samples) / len(settle_samples)
                    cfg.control.roll_trim_deg = round(mean_r, 3)
                    cfg.control.pitch_trim_deg = round(mean_p, 3)
                    roll_int, pitch_int = cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg
                    roll_cmd, pitch_cmd = roll_int, pitch_int
                    mode = "HOLD"
                    pause_reason = "CONVERGED"
                    settle_start_t = None
                    settle_samples.clear()
                    print(f"[LEVEL] Converged! roll_trim={roll_int:+.3f}°, pitch_trim={pitch_int:+.3f}°.")
            else:
                settle_start_t = None
                settle_samples.clear()

        elif armed and mode == "VERIFY" and det.found:
            if verify_start_t is None:
                verify_start_t = now
                verify_start_pos = (fx, fy)
                verify_speeds.clear()
            verify_speeds.append(math.hypot(vx, vy))
            if (now - verify_start_t) >= 5.0 and verify_start_pos is not None:
                disp = math.hypot(fx - verify_start_pos[0], fy - verify_start_pos[1])
                mean_v = sum(verify_speeds) / max(1, len(verify_speeds))
                last_verify_summary = f"Drift 5s: {disp:.1f}mm ({mean_v:.2f}mm/s)"
                print(f"[VERIFY] {last_verify_summary}")
                mode = "HOLD"
                verify_start_t = None

        elif armed and mode == "STICTION" and det.found and sweep_start_pos is not None:
            label, r_dir, p_dir = stiction_steps[stiction_idx]
            dx = fx - sweep_start_pos[0]
            dy = fy - sweep_start_pos[1]
            if math.hypot(dx, dy) >= stiction_move_thresh_mm:
                signed_deg = round((r_dir if r_dir != 0 else p_dir) * sweep_mag_deg, 2)
                stiction_results[label] = (signed_deg, dx, dy)
                mode = "HOLD"
                sweep_start_pos = None
                roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
                pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)
                pause_reason = f"{label}={signed_deg:+.1f}°"
                stiction_idx += 1
                print(f"[STICTION] {label} breakaway at {signed_deg:+.2f} deg (dx={dx:+.1f} mm, dy={dy:+.1f} mm).")
                if stiction_idx == 4:
                    r_pos, r_neg = stiction_results["+ROLL"][0], stiction_results["-ROLL"][0]
                    p_pos, p_neg = stiction_results["+PITCH"][0], stiction_results["-PITCH"][0]
                    roll_trim = round((r_pos + r_neg) * 0.5, 3)
                    pitch_trim = round((p_pos + p_neg) * 0.5, 3)
                    stict_roll = round((r_pos - r_neg) * 0.5, 3)
                    stict_pitch = round((p_pos - p_neg) * 0.5, 3)
                    inv_x, inv_y, sw_xy = infer_axis_signs(
                        stiction_results["+ROLL"][1],
                        stiction_results["+ROLL"][2],
                        stiction_results["+PITCH"][1],
                        stiction_results["+PITCH"][2],
                    )
                    cfg.control.roll_trim_deg = roll_trim
                    cfg.control.pitch_trim_deg = pitch_trim
                    cfg.control.invert_x, cfg.control.invert_y, cfg.control.swap_xy = inv_x, inv_y, sw_xy
                    inv_x_var.set(inv_x)
                    inv_y_var.set(inv_y)
                    swap_xy_var.set(sw_xy)
                    roll_cmd, pitch_cmd = _clamp(roll_trim, max_deg), _clamp(pitch_trim, max_deg)
                    last_verify_summary = f"Stict R:{stict_roll:.2f} P:{stict_pitch:.2f}°"
                    summary_path = ROOT / "docs" / "bench_data" / "stiction_summary.json"
                    summary_path.parent.mkdir(parents=True, exist_ok=True)
                    summary_path.write_text(
                        json.dumps(
                            {
                                "breakaway_deg": {"+ROLL": r_pos, "-ROLL": r_neg, "+PITCH": p_pos, "-PITCH": p_neg},
                                "stiction_roll_deg": stict_roll,
                                "stiction_pitch_deg": stict_pitch,
                                "roll_trim_deg": roll_trim,
                                "pitch_trim_deg": pitch_trim,
                                "invert_x": inv_x,
                                "invert_y": inv_y,
                                "swap_xy": sw_xy,
                            },
                            indent=2,
                        ),
                        encoding="utf-8",
                    )
                    print(f"[SAVED] Stiction summary -> {summary_path}")
            else:
                if (now - sweep_last_step_t) >= stiction_step_period_s:
                    sweep_mag_deg = round(sweep_mag_deg + stiction_step_deg, 2)
                    sweep_last_step_t = now
                    if sweep_mag_deg > max_deg:
                        mode = "HOLD"
                        sweep_start_pos = None
                        pause_reason = "MAX REACHED"
                        print(f"[WARN] Reached max_deg={max_deg:.1f} without breakaway on {label}.")
                if mode == "STICTION":
                    roll_cmd = _clamp(r_dir * sweep_mag_deg, max_deg)
                    pitch_cmd = _clamp(p_dir * sweep_mag_deg, max_deg)

        last_roll_cmd = roll_cmd
        last_pitch_cmd = pitch_cmd

        if armed:
            seq = None
            if cfg.actuator.use_seq_ack:
                seq_counter += 1
                seq = seq_counter
            actuator.send_tilt(roll_cmd, pitch_cmd, seq=seq)
            actuator.poll_ack()

        refresh_ui(now, roll_cmd, pitch_cmd, fx, fy, vx, vy, det.found)

        if running:
            root.after(10, tick)

    present_window(root)
    root.after(10, tick)
    try:
        root.mainloop()
    finally:
        running = False
        actuator.close()
        cam.stop_and_release()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
