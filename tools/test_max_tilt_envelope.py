"""Smooth full-envelope max-tilt verification test (+/-6.0 deg, OR-02 / PR-07).

Uses cosine-eased transitions (0.5 * (1 - cos(pi * u))) at 20 Hz to visit all
8 extreme combinations of +/-max_deg (single-axis and combined corners) plus one
smooth circular sweep without abrupt step jerks.

Monitors real ESP32 telemetry (applied us bounds, clip_us, clip_tilt, irr, wd)
and polls ACK within a short 12 ms post-send window to capture true hardware RTT.

Usage:
    python tools/test_max_tilt_envelope.py --port COM7 --max-deg 6.0
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from typing import List

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.actuator import EnricoESP32Actuator


def cosine_ease(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return 0.5 * (1.0 - math.cos(math.pi * u))


def main() -> int:
    parser = argparse.ArgumentParser(description="Smooth full-envelope (+/-6 deg) tilt verification")
    parser.add_argument("--port", type=str, default="COM7", help="ESP32 serial port (default: COM7)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--max-deg", type=float, default=6.0, help="Envelope max tilt in degrees (default: 6.0)")
    parser.add_argument("--hz", type=float, default=20.0, help="Command update rate in Hz (default: 20.0)")
    args = parser.parse_args()

    max_deg = max(0.5, min(6.0, abs(args.max_deg)))
    period_s = 1.0 / max(5.0, args.hz)

    act = EnricoESP32Actuator(port=args.port, baud=args.baud)
    print(f"[INFO] Connecting to Labirinto_ESP32 on {args.port}...")
    act.connect()
    print(f"[CFG] {act.cfg}")

    if not act.tilt_mode_ready:
        print("[SAFE GUARD] Firmware reports tarato=0 or ik_ok=0. Calibrate before running envelope test.")
        act.close()
        return 1

    rtts: List[float] = []
    us0_hist: List[int] = []
    us1_hist: List[int] = []
    clip_us_cnt = 0
    clip_tilt_cnt = 0
    irr_cnt = 0
    wd_cnt = 0
    seq = 0
    cur_r, cur_p = 0.0, 0.0

    def sample_tel() -> None:
        nonlocal clip_us_cnt, clip_tilt_cnt, irr_cnt, wd_cnt
        tel = act.last_tel
        if not tel:
            return
        if "us" in tel:
            try:
                u0, u1 = (int(float(x)) for x in tel["us"].split(","))
                us0_hist.append(u0)
                us1_hist.append(u1)
            except ValueError:
                pass
        if tel.get("clip_us") == "1":
            clip_us_cnt += 1
        if tel.get("clip_tilt") == "1":
            clip_tilt_cnt += 1
        if tel.get("irr") == "1":
            irr_cnt += 1
        if tel.get("wd") == "1":
            wd_cnt += 1

    def send_step(r_deg: float, p_deg: float) -> None:
        nonlocal seq, cur_r, cur_p
        t_loop = time.perf_counter()
        seq += 1
        act.send_tilt(r_deg, p_deg, seq=seq)
        cur_r, cur_p = r_deg, p_deg

        # Poll up to 12 ms right after send to measure true hardware ACK RTT (~4 ms)
        t_ack_end = t_loop + min(0.012, period_s * 0.6)
        got_ack = False
        while time.perf_counter() < t_ack_end:
            ack = act.poll_ack()
            if ack is not None:
                rtts.append(ack.rtt_ms)
                got_ack = True
                break
            time.sleep(0.0005)
        if not got_ack:
            ack = act.poll_ack()
            if ack is not None:
                rtts.append(ack.rtt_ms)
        sample_tel()

        rem = period_s - (time.perf_counter() - t_loop)
        if rem > 0:
            time.sleep(rem)

    def move_smooth(target_r: float, target_p: float, duration_s: float) -> None:
        start_r, start_p = cur_r, cur_p
        n_steps = max(1, int(round(duration_s / period_s)))
        for k in range(1, n_steps + 1):
            alpha = cosine_ease(k / float(n_steps))
            send_step(start_r + alpha * (target_r - start_r), start_p + alpha * (target_p - start_p))

    def hold(target_r: float, target_p: float, duration_s: float) -> None:
        n_steps = max(1, int(round(duration_s / period_s)))
        for _ in range(n_steps):
            send_step(target_r, target_p)

    poses = [
        ("Roll +max", max_deg, 0.0),
        ("Roll -max", -max_deg, 0.0),
        ("Pitch +max", 0.0, max_deg),
        ("Pitch -max", 0.0, -max_deg),
        ("Corner (+,+)", max_deg, max_deg),
        ("Corner (+,-)", max_deg, -max_deg),
        ("Corner (-,+)", -max_deg, max_deg),
        ("Corner (-,-)", -max_deg, -max_deg),
    ]

    try:
        if not act.enable():
            print("[ERROR] Failed to enable PWM (no OK A).")
            return 1
        print(f"[INFO] Enabled! Smooth cosine-eased envelope test up to +/-{max_deg:.1f} deg...")
        hold(0.0, 0.0, 0.4)

        for label, tr, tp in poses:
            print(f"  -> {label:<14s} ({tr:+.1f}, {tp:+.1f}) deg")
            move_smooth(tr, tp, 0.7)
            hold(tr, tp, 0.5)
            move_smooth(0.0, 0.0, 0.7)
            hold(0.0, 0.0, 0.2)

        # Smooth circular sweep at max_deg (ramp in -> 1 full 5.0 s circle -> ramp out)
        print(f"  -> Smooth circular sweep (T=5.0 s, radius={max_deg:.1f} deg)")
        move_smooth(0.0, max_deg, 0.6)
        circle_s = 5.0
        n_circ = max(1, int(round(circle_s / period_s)))
        for k in range(1, n_circ + 1):
            ph = 2.0 * math.pi * (k / float(n_circ))
            send_step(max_deg * math.sin(ph), max_deg * math.cos(ph))
        move_smooth(0.0, 0.0, 0.6)
        hold(0.0, 0.0, 0.3)

    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Stopping actuators immediately...")
    finally:
        act.stop()
        act.close()

    print("\n=== Envelope Verification Summary ===")
    if rtts:
        arr = np.asarray(rtts, dtype=float)
        print(
            f"  True ACK RTT (N={len(arr)}): mean={arr.mean():.2f} ms | std={arr.std():.2f} ms | "
            f"p95={np.percentile(arr, 95):.2f} ms | max={arr.max():.2f} ms"
        )
    if us0_hist and us1_hist:
        print(f"  Servo 0 (X) applied us range: [{min(us0_hist)}, {max(us0_hist)}]")
        print(f"  Servo 1 (Y) applied us range: [{min(us1_hist)}, {max(us1_hist)}]")
    print(f"  Telemetry flags: clip_us={clip_us_cnt}, clip_tilt={clip_tilt_cnt}, irr={irr_cnt}, wd={wd_cnt}")

    ok_env = (clip_us_cnt == 0 and clip_tilt_cnt == 0 and irr_cnt == 0 and wd_cnt == 0)
    print(f"  OR-02 / PR-07 +/-{max_deg:.1f} deg Envelope: {'PASS' if ok_env else 'WARN (flags triggered)'}")
    return 0 if ok_env else 1


if __name__ == "__main__":
    sys.exit(main())
