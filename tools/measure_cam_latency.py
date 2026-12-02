"""Optical Camera Latency Probe (Stopwatch-on-Screen Method).

Displays a large high-contrast millisecond counter alongside the live webcam preview.
Point the USB webcam at the millisecond counter on your PC monitor and press SPACE
to freeze and save a snapshot in logs/cam_latency_probe.png; the true end-to-end
camera + USB + display latency is (top_counter_ms - webcam_captured_counter_ms).

Usage:
    python tools/measure_cam_latency.py --camera 1
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.config import DEFAULT_CONFIG_PATH, SystemConfig
from src.main import open_camera


def main() -> None:
    parser = argparse.ArgumentParser(description="Optical Camera Latency Probe")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None)
    args = parser.parse_args()

    cfg = SystemConfig.load(args.config)
    cap = open_camera(cfg, args.camera)

    win = "Camera Latency Probe (Point webcam at TOP counter | SPACE=freeze | q=quit)"
    cv2.namedWindow(win)
    out_path = ROOT / "logs" / "cam_latency_probe.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    t0 = time.perf_counter()

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue

            now_ms = (time.perf_counter() - t0) * 1000.0
            banner = np.zeros((160, 640, 3), dtype=np.uint8)
            cv2.putText(
                banner,
                f"{now_ms:09.1f} ms",
                (25, 115),
                cv2.FONT_HERSHEY_SIMPLEX,
                2.5,
                (0, 255, 255),
                5,
            )
            cam_small = cv2.resize(frame, (640, 360))
            panel = np.vstack([banner, cam_small])
            cv2.imshow(win, panel)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord(" "):
                cv2.imwrite(str(out_path), panel)
                print(f"[SAVED] Snapshot at {now_ms:.1f} ms -> {out_path}")
                print("Read (TOP ms - captured ms inside bottom preview) = optical camera latency!")
                cv2.waitKey(0)
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
