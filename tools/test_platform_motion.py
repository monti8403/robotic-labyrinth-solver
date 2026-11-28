"""Safe mounted flat-platform motion test (no maze walls required).

Executes gentle pitch/roll steps (+max_deg, 0, -max_deg) followed by smooth
circular sweeps while recording real ESP32 ACK RTT latency.

Safety guard: refuses to move if firmware reports `tarato=0` (requiring bench
calibration of NEUTRO_US, VERSO, MIN_US, MAX_US and TARATURA_MISURATA = true first).

Usage:
    python tools/test_platform_motion.py --port COM7 --max-deg 3.0 --cycles 2
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.actuator import EnricoESP32Actuator


def main() -> int:
    parser = argparse.ArgumentParser(description="Safe mounted 2-DOF flat platform motion test")
    parser.add_argument("--port", type=str, default="COM7", help="ESP32 serial port (default: COM7)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--max-deg", type=float, default=3.0, help="Max tilt angle in degrees (default: 3.0)")
    parser.add_argument("--cycles", type=int, default=2, help="Number of slow circular sweeps (default: 2)")
    parser.add_argument("--hz", type=float, default=20.0, help="Command update rate in Hz (default: 20.0)")
    args = parser.parse_args()

    max_deg = max(0.5, min(6.0, abs(args.max_deg)))
    period_s = 1.0 / max(5.0, args.hz)

    act = EnricoESP32Actuator(port=args.port, baud=args.baud)
    print(f"[INFO] Connecting to Labirinto_ESP32 on {args.port}...")
    act.connect()
    print(f"[CFG] {act.cfg}")

    if not act.tilt_mode_ready:
        print(
            "\n[SAFE GUARD] Firmware reports tarato=0 or ik_ok=0.\n"
            "Tilt mode ('T <roll> <pitch>') is safely locked until you:\n"
            "  1. Mount the flat platform and calibrate NEUTRO_US, US_PER_GRADO, VERSO, MIN_US, MAX_US\n"
            "     using Cursori_labirinto.py (mode S).\n"
            "  2. Set TARATURA_MISURATA = true in Labirinto_ESP32_e0r2.ino and re-flash.\n"
            "Exiting cleanly with no servo movement."
        )
        act.close()
        return 1

    rtts = []
    seq = 0

    def send_and_wait(roll: float, pitch: float, duration_s: float) -> None:
        nonlocal seq
        t_end = time.perf_counter() + duration_s
        while time.perf_counter() < t_end:
            t_loop = time.perf_counter()
            seq += 1
            act.send_tilt(roll, pitch, seq=seq)
            ack = act.poll_ack()
            if ack is not None:
                rtts.append(ack.rtt_ms)
            rem = period_s - (time.perf_counter() - t_loop)
            if rem > 0:
                time.sleep(rem)

    try:
        if not act.enable():
            print("[ERROR] Failed to enable PWM (no OK A).")
            return 1
        print(f"[INFO] Enabled! Running gentle +/-{max_deg:.1f} deg steps + {args.cycles} circular sweeps (Ctrl+C to stop)...")

        steps = [
            ("Neutral (0, 0)", 0.0, 0.0, 0.8),
            (f"Roll +{max_deg:.1f}", max_deg, 0.0, 0.8),
            ("Neutral (0, 0)", 0.0, 0.0, 0.8),
            (f"Roll -{max_deg:.1f}", -max_deg, 0.0, 0.8),
            ("Neutral (0, 0)", 0.0, 0.0, 0.8),
            (f"Pitch +{max_deg:.1f}", 0.0, max_deg, 0.8),
            ("Neutral (0, 0)", 0.0, 0.0, 0.8),
            (f"Pitch -{max_deg:.1f}", 0.0, -max_deg, 0.8),
            ("Neutral (0, 0)", 0.0, 0.0, 0.8),
        ]
        for label, r_deg, p_deg, dur in steps:
            print(f"  -> {label}")
            send_and_wait(r_deg, p_deg, dur)

        print(f"  -> Circular sweeps ({args.cycles} cycles, T=4.0 s, radius={max_deg:.1f} deg)...")
        sweep_period = 4.0
        total_sweep_s = args.cycles * sweep_period
        t0 = time.perf_counter()
        while (time.perf_counter() - t0) < total_sweep_s:
            t_loop = time.perf_counter()
            phase = 2.0 * math.pi * ((t_loop - t0) / sweep_period)
            r_deg = max_deg * math.sin(phase)
            p_deg = max_deg * math.cos(phase)
            seq += 1
            act.send_tilt(r_deg, p_deg, seq=seq)
            ack = act.poll_ack()
            if ack is not None:
                rtts.append(ack.rtt_ms)
            rem = period_s - (time.perf_counter() - t_loop)
            if rem > 0:
                time.sleep(rem)

        print("  -> Returning to Neutral (0, 0)")
        send_and_wait(0.0, 0.0, 0.6)

    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Stopping actuators immediately...")
    finally:
        act.stop()
        act.close()

    if rtts:
        arr = np.asarray(rtts, dtype=float)
        print(
            f"\n=== Measured ACK RTT Statistics (N={len(arr)}) ===\n"
            f"  mean={arr.mean():.2f} ms | std={arr.std():.2f} ms | "
            f"p95={np.percentile(arr, 95):.2f} ms | max={arr.max():.2f} ms"
        )
    print("[INFO] Platform test finished and PWM disabled.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
