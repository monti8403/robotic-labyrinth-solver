"""Vision-Based Platform Leveling & Axis-Sign Verification Tool (Milestone M2).

Estimates static software leveling offsets (roll_trim_deg, pitch_trim_deg) using the
overhead webcam and rolling ball without reflashing ESP32 firmware, while enforcing
a tight software geofence and reduced tilt clamp for borderless flat plates.

Usage:
    python tools/level_platform.py --camera 1 --port COM7 --max-deg 2.5
    python tools/level_platform.py --camera 1 --dry-run
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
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
    geofence_enabled = geofence_mm > 0.0

    vision = VisionPipeline(cfg)
    lpf = FirstOrderLowPassFilter(cutoff_hz=cfg.filter.lpf_cutoff_hz)
    actuator = create_actuator(backend=backend, port=port, baud=cfg.actuator.baud)

    print(f"[INFO] Opening webcam (backend={backend}, port={port}, max_deg=±{max_deg:.2f}°, geofence={geofence_mm:.1f} mm)...")
    cap = open_camera(cfg, args.camera)

    if backend != "mock":
        print(f"[INFO] Connecting actuator '{backend}' on {port}...")
        actuator.connect()
        print("[INFO] Actuator connected (starts DISARMED; press 'r' to arm, SPACE for E-STOP).")

    win_name = "Platform Leveling (M2) - Rectified"
    cv2.namedWindow(win_name)

    armed = False
    mode = "HOLD"  # "HOLD" | "AUTO" | "VERIFY" | "STICTION"
    pause_reason = ""
    last_ball_seen_t = time.perf_counter()
    seq_counter = 0

    # Auto-level damped controller gains + velocity deadband to suppress camera-noise jitter
    kp_lvl = 0.080
    kd_lvl = 0.050
    ki_lvl = 0.025
    vel_deadband_mm_s = 2.0
    roll_int = cfg.control.roll_trim_deg
    pitch_int = cfg.control.pitch_trim_deg

    # Guided 4-direction breakaway / stiction sweep state (M2 + MATLAB validation)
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

    # Settling window state (|v| < 3 mm/s and |e| < 15 mm for 2.0 s)
    settle_start_t: Optional[float] = None
    settle_samples: List[Tuple[float, float]] = []

    # 5-second open-loop drift verification state
    verify_start_t: Optional[float] = None
    verify_start_pos: Optional[Tuple[float, float]] = None
    verify_speeds: List[float] = []
    last_verify_summary = ""

    center_mm = (cfg.board.width_mm * 0.5, cfg.board.height_mm * 0.5)
    t_prev = time.perf_counter()

    print(
        "\n=== Leveling Controls ===\n"
        "  r     : ARM PWM (or PAUSE AUTO/VERIFY into HOLD, keeping PWM ON)\n"
        "  d/SPC : STOP PWM (disarm servos completely)\n"
        "  i / k : pitch_trim +0.50 / -0.50 deg  (Shift I/K: +-0.10 deg)\n"
        "  j / l : roll_trim  -0.50 / +0.50 deg  (Shift J/L: +-0.10 deg)\n"
        "  x/y/p : Toggle invert_x / invert_y / swap_xy\n"
        "  a     : Toggle AUTO-LEVEL mode (damped center convergence)\n"
        "  b / B : Run guided 4-step STICTION sweep (1..4/4) / Reset sweep\n"
        "  v     : Start 5.0 s OPEN-LOOP DRIFT VERIFY at current trim\n"
        "  g     : Toggle geofence ON/OFF\n"
        "  0     : Reset trim to (0.00, 0.00) deg\n"
        "  c     : Recalibrate homography from 4 corner markers\n"
        "  s     : SAVE trim & axis signs to config/system_config.json\n"
        "  q/ESC : Quit\n"
    )

    try:
        while True:
            t0 = time.perf_counter()
            ok, raw_frame = cap.read()
            if not ok or raw_frame is None:
                continue

            frame = vision.undistort(raw_frame)
            if vision.H is None:
                corners, _ = vision.detect_colored_markers(frame)
                if corners is not None:
                    vision.compute_homography(corners)
                    print("[INFO] Homography calibrated automatically from 4 markers.")
                else:
                    vis = frame.copy()
                    cv2.putText(
                        vis,
                        "No Homography! Show 4 corner markers or run calibrate_vision.py",
                        (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 0, 255),
                        2,
                    )
                    cv2.imshow(win_name, vis)
                    if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                        break
                    continue

            rect = vision.rectify(frame)
            det, _ = vision.detect_ball(rect)
            now = time.perf_counter()
            dt_s = max(1e-4, now - t_prev)
            t_prev = now

            if det.found:
                last_ball_seen_t = now
                fx, fy, vx, vy = lpf.update(det.x_mm, det.y_mm, dt_s)
            else:
                fx, fy, vx, vy = (lpf._pos[0], lpf._pos[1], 0.0, 0.0) if lpf._pos else (0.0, 0.0, 0.0, 0.0)

            lost_ms = (now - last_ball_seen_t) * 1000.0
            active_gf = geofence_mm if geofence_enabled else 0.0
            in_safe = (not det.found) or is_in_geofence(
                fx, fy, cfg.board.width_mm, active_gf, cfg.board.height_mm
            )

            roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
            pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)

            # Safety guard for active AUTO, VERIFY, or STICTION modes
            if armed and mode in ("AUTO", "VERIFY", "STICTION"):
                if lost_ms > 300.0:
                    mode = "HOLD"
                    pause_reason = "BALL LOST - PAUSED"
                    settle_start_t = None
                    settle_samples.clear()
                    verify_start_t = None
                    sweep_start_pos = None
                    print(f"[SAFE] {pause_reason} (lost {lost_ms:.0f} ms). Holding trim.")
                elif not in_safe:
                    mode = "HOLD"
                    pause_reason = "GEOFENCE - PAUSED"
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
                roll_pd, pitch_pd = axes_to_tilt(
                    ux_pd, uy_pd, cfg.control.invert_x, cfg.control.invert_y, cfg.control.swap_xy
                )
                d_roll_i, d_pitch_i = axes_to_tilt(
                    ki_lvl * ex * dt_s,
                    ki_lvl * ey * dt_s,
                    cfg.control.invert_x,
                    cfg.control.invert_y,
                    cfg.control.swap_xy,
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
                        roll_int = cfg.control.roll_trim_deg
                        pitch_int = cfg.control.pitch_trim_deg
                        roll_cmd, pitch_cmd = roll_int, pitch_int
                        mode = "HOLD"
                        pause_reason = "CONVERGED"
                        settle_start_t = None
                        settle_samples.clear()
                        print(
                            f"[LEVEL] Converged! roll_trim={cfg.control.roll_trim_deg:+.3f}°, "
                            f"pitch_trim={cfg.control.pitch_trim_deg:+.3f}°. Press 'v' to verify, 's' to save."
                        )
                else:
                    settle_start_t = None
                    settle_samples.clear()

            elif armed and mode == "VERIFY" and det.found:
                if verify_start_t is None:
                    verify_start_t = now
                    verify_start_pos = (fx, fy)
                    verify_speeds.clear()
                verify_speeds.append(math.hypot(vx, vy))
                elapsed = now - verify_start_t
                if elapsed >= 5.0 and verify_start_pos is not None:
                    disp = math.hypot(fx - verify_start_pos[0], fy - verify_start_pos[1])
                    mean_v = sum(verify_speeds) / max(1, len(verify_speeds))
                    last_verify_summary = f"Drift 5s: {disp:.1f}mm ({mean_v:.2f}mm/s)"
                    print(f"[VERIFY] {last_verify_summary} at trim=({cfg.control.roll_trim_deg:+.3f}, {cfg.control.pitch_trim_deg:+.3f})")
                    mode = "HOLD"
                    verify_start_t = None

            elif armed and mode == "STICTION" and det.found and sweep_start_pos is not None:
                label, r_dir, p_dir = stiction_steps[stiction_idx]
                dx = fx - sweep_start_pos[0]
                dy = fy - sweep_start_pos[1]
                dist = math.hypot(dx, dy)
                if dist >= stiction_move_thresh_mm:
                    signed_deg = round((r_dir if r_dir != 0 else p_dir) * sweep_mag_deg, 2)
                    stiction_results[label] = (signed_deg, dx, dy)
                    mode = "HOLD"
                    sweep_start_pos = None
                    roll_cmd = _clamp(cfg.control.roll_trim_deg, max_deg)
                    pitch_cmd = _clamp(cfg.control.pitch_trim_deg, max_deg)
                    pause_reason = f"{label}={signed_deg:+.1f}deg"
                    stiction_idx += 1
                    print(f"[STICTION] {label} breakaway at {signed_deg:+.2f} deg (dx={dx:+.1f} mm, dy={dy:+.1f} mm).")
                    if stiction_idx == 4:
                        r_pos = stiction_results["+ROLL"][0]
                        r_neg = stiction_results["-ROLL"][0]
                        p_pos = stiction_results["+PITCH"][0]
                        p_neg = stiction_results["-PITCH"][0]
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
                        cfg.control.invert_x = inv_x
                        cfg.control.invert_y = inv_y
                        cfg.control.swap_xy = sw_xy
                        roll_cmd = _clamp(roll_trim, max_deg)
                        pitch_cmd = _clamp(pitch_trim, max_deg)
                        last_verify_summary = f"Stict R:{stict_roll:.2f} P:{stict_pitch:.2f}deg"
                        summary_payload = {
                            "breakaway_deg": {
                                "+ROLL": r_pos,
                                "-ROLL": r_neg,
                                "+PITCH": p_pos,
                                "-PITCH": p_neg,
                            },
                            "stiction_roll_deg": stict_roll,
                            "stiction_pitch_deg": stict_pitch,
                            "roll_trim_deg": roll_trim,
                            "pitch_trim_deg": pitch_trim,
                            "invert_x": inv_x,
                            "invert_y": inv_y,
                            "swap_xy": sw_xy,
                        }
                        summary_path = ROOT / "docs" / "bench_data" / "stiction_summary.json"
                        summary_path.parent.mkdir(parents=True, exist_ok=True)
                        summary_path.write_text(json.dumps(summary_payload, indent=2), encoding="utf-8")
                        print(
                            "\n=== STICTION & LEVEL SUMMARY (Copy for MATLAB / Enrico) ===\n"
                            f"  Breakaway: +ROLL={r_pos:+.2f} deg, -ROLL={r_neg:+.2f} deg | "
                            f"+PITCH={p_pos:+.2f} deg, -PITCH={p_neg:+.2f} deg\n"
                            f"  Stiction : roll={stict_roll:.2f} deg, pitch={stict_pitch:.2f} deg\n"
                            f"  True Zero: roll_trim={roll_trim:+.3f} deg, pitch_trim={pitch_trim:+.3f} deg\n"
                            f"  Signs    : invert_x={inv_x}, invert_y={inv_y}, swap_xy={sw_xy}\n"
                            f"  Saved to : {summary_path}\n"
                            "  Next: recenter ball, press 'v' (5s drift check), then 's' (save).\n"
                        )
                    else:
                        next_lbl = stiction_steps[stiction_idx][0]
                        print(f"[STICTION] Recenter ball and press 'b' for step {stiction_idx + 1}/4 ({next_lbl}).")
                else:
                    if (now - sweep_last_step_t) >= stiction_step_period_s:
                        sweep_mag_deg = round(sweep_mag_deg + stiction_step_deg, 2)
                        sweep_last_step_t = now
                        if sweep_mag_deg > max_deg:
                            mode = "HOLD"
                            sweep_start_pos = None
                            pause_reason = "STICTION MAX REACHED"
                            print(f"[WARN] Reached max_deg={max_deg:.1f} without breakaway on {label}.")
                    if mode == "STICTION":
                        roll_cmd = _clamp(r_dir * sweep_mag_deg, max_deg)
                        pitch_cmd = _clamp(p_dir * sweep_mag_deg, max_deg)

            if armed:
                seq = None
                if cfg.actuator.use_seq_ack:
                    seq_counter += 1
                    seq = seq_counter
                actuator.send_tilt(roll_cmd, pitch_cmd, seq=seq)
                actuator.poll_ack()

            # Render HUD
            hud = rect.copy()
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
            cx_px, cy_px = int(round(center_mm[0] * ppm)), int(round(center_mm[1] * ppm))
            cv2.drawMarker(hud, (cx_px, cy_px), (255, 180, 0), cv2.MARKER_CROSS, 22, 1)
            cv2.circle(hud, (cx_px, cy_px), int(round(15.0 * ppm)), (255, 180, 0), 1)

            if det.found:
                bx, by = int(round(fx * ppm)), int(round(fy * ppm))
                cv2.circle(hud, (bx, by), 7, (0, 255, 0), 2)
                cv2.arrowedLine(hud, (bx, by), (int(bx + vx * 0.2), int(by + vy * 0.2)), (0, 255, 0), 2)

            state_str = f"{'ARMED' if armed else 'DISARMED'} [{mode}]"
            if pause_reason:
                state_str += f" ({pause_reason})"
            if mode == "AUTO" and settle_start_t is not None:
                state_str += f" settle:{now - settle_start_t:.1f}/2.0s"
            elif mode == "VERIFY" and verify_start_t is not None:
                state_str += f" verify:{now - verify_start_t:.1f}/5.0s"
            elif mode == "STICTION":
                cur_lbl = stiction_steps[min(stiction_idx, 3)][0]
                state_str += f" {stiction_idx + 1}/4 {cur_lbl}:{sweep_mag_deg:.1f}deg"

            cv2.putText(hud, state_str, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 0) if armed else (0, 180, 255), 2)
            cv2.putText(
                hud,
                f"Trim R:{cfg.control.roll_trim_deg:+.2f} P:{cfg.control.pitch_trim_deg:+.2f} | Cmd R:{roll_cmd:+.2f} P:{pitch_cmd:+.2f}",
                (8, 46),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (255, 255, 255),
                1,
            )
            cv2.putText(
                hud,
                f"Signs invX:{int(cfg.control.invert_x)} invY:{int(cfg.control.invert_y)} swapXY:{int(cfg.control.swap_xy)} | {last_verify_summary}",
                (8, 68),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.44,
                (220, 220, 220),
                1,
            )
            cv2.imshow(win_name, hud)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key in (ord(" "), ord("d")):
                armed = False
                mode = "HOLD"
                pause_reason = "PWM OFF"
                settle_start_t = None
                verify_start_t = None
                actuator.stop()
                print("[STOP PWM] Servos disarmed (PWM OFF).")
            elif key == ord("r"):
                if not armed:
                    if actuator.enable():
                        armed = True
                        mode = "HOLD"
                        pause_reason = ""
                        print("[INFO] PWM ARMED (HOLDING current trim; press 'd' or SPACE to cut PWM).")
                    else:
                        print("[WARN] Failed to enable actuator.")
                elif mode != "HOLD":
                    mode = "HOLD"
                    pause_reason = "PAUSED"
                    settle_start_t = None
                    settle_samples.clear()
                    verify_start_t = None
                    print("[INFO] Paused into HOLD (PWM stays ON at current trim).")
                else:
                    print("[INFO] Already armed in HOLD (press 'a' for AUTO, 'd' or SPACE to cut PWM).")
            elif key in (ord("i"), ord("I")):
                step = 0.10 if key == ord("I") else 0.50
                mode = "HOLD"
                pause_reason = ""
                cfg.control.pitch_trim_deg = round(_clamp(cfg.control.pitch_trim_deg + step, max_deg), 3)
            elif key in (ord("k"), ord("K")):
                step = 0.10 if key == ord("K") else 0.50
                mode = "HOLD"
                pause_reason = ""
                cfg.control.pitch_trim_deg = round(_clamp(cfg.control.pitch_trim_deg - step, max_deg), 3)
            elif key in (ord("j"), ord("J")):
                step = 0.10 if key == ord("J") else 0.50
                mode = "HOLD"
                pause_reason = ""
                cfg.control.roll_trim_deg = round(_clamp(cfg.control.roll_trim_deg - step, max_deg), 3)
            elif key in (ord("l"), ord("L")):
                step = 0.10 if key == ord("L") else 0.50
                mode = "HOLD"
                pause_reason = ""
                cfg.control.roll_trim_deg = round(_clamp(cfg.control.roll_trim_deg + step, max_deg), 3)
            elif key == ord("g"):
                geofence_enabled = not geofence_enabled
                if geofence_enabled and geofence_mm <= 0.0:
                    geofence_mm = cfg.control.geofence_margin_mm if cfg.control.geofence_margin_mm > 0.0 else 18.0
                print(f"[INFO] Geofence {'ON' if geofence_enabled else 'OFF'} ({geofence_mm:.1f} mm).")
            elif key == ord("x"):
                mode = "HOLD"
                cfg.control.invert_x = not cfg.control.invert_x
                print(f"[SIGNS] invert_x={cfg.control.invert_x}")
            elif key == ord("y"):
                mode = "HOLD"
                cfg.control.invert_y = not cfg.control.invert_y
                print(f"[SIGNS] invert_y={cfg.control.invert_y}")
            elif key == ord("p"):
                mode = "HOLD"
                cfg.control.swap_xy = not cfg.control.swap_xy
                print(f"[SIGNS] swap_xy={cfg.control.swap_xy}")
            elif key == ord("0"):
                mode = "HOLD"
                pause_reason = "RESET"
                cfg.control.roll_trim_deg = 0.0
                cfg.control.pitch_trim_deg = 0.0
                roll_int = 0.0
                pitch_int = 0.0
            elif key == ord("a"):
                if not armed:
                    print("[WARN] Arm servos first ('r') before starting AUTO-LEVEL.")
                elif mode == "AUTO":
                    mode = "HOLD"
                    pause_reason = "MANUAL PAUSE"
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
            elif key == ord("b"):
                if not armed:
                    print("[WARN] Arm servos first ('r') before starting stiction sweep.")
                elif not det.found:
                    print("[WARN] Place ball inside view before starting stiction sweep.")
                elif mode == "STICTION":
                    mode = "HOLD"
                    sweep_start_pos = None
                    pause_reason = "STICTION PAUSED"
                else:
                    if stiction_idx >= 4:
                        stiction_idx = 0
                        stiction_results.clear()
                    lbl = stiction_steps[stiction_idx][0]
                    sweep_start_pos = (fx, fy)
                    sweep_mag_deg = 0.0
                    sweep_last_step_t = now
                    pause_reason = ""
                    mode = "STICTION"
                    print(f"[STICTION] Starting step {stiction_idx + 1}/4: {lbl} (0.2 deg / 0.6 s)...")
            elif key == ord("B"):
                mode = "HOLD"
                sweep_start_pos = None
                stiction_idx = 0
                stiction_results.clear()
                pause_reason = "STICTION RESET"
                print("[STICTION] Sequence reset to step 1/4.")
            elif key == ord("v"):
                if not armed:
                    print("[WARN] Arm servos first ('r') before running drift verify.")
                else:
                    verify_start_t = None
                    verify_start_pos = None
                    verify_speeds.clear()
                    pause_reason = ""
                    mode = "VERIFY"
                    print("[INFO] Starting 5.0 s open-loop drift verification...")
            elif key == ord("c"):
                corners, _ = vision.detect_colored_markers(frame)
                if corners is not None:
                    vision.compute_homography(corners)
                    print("[INFO] Homography updated from 4 corner markers.")
                else:
                    print("[WARN] Fewer than 4 corner markers detected.")
            elif key == ord("s"):
                cfg.save(args.config)
                print(
                    f"[SAVED] roll_trim={cfg.control.roll_trim_deg:+.3f}°, "
                    f"pitch_trim={cfg.control.pitch_trim_deg:+.3f}°, "
                    f"signs=({cfg.control.invert_x}, {cfg.control.invert_y}, {cfg.control.swap_xy}) -> {args.config}"
                )

    finally:
        actuator.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
