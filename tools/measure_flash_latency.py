"""Automatic optical latency, same method for the webcam and the phone.

The screen switches between black and white about every 0.8 s; the delay is the time until the
camera brightness crosses half of the change. It includes the PC display, which is the
same for every camera, so compare results only with others from this tool and screen.

Usage (camera aimed at the screen, filling most of the image):
    python tools/measure_flash_latency.py --phone usb
    python tools/measure_flash_latency.py --camera 1
    python tools/measure_flash_latency.py --self-test
"""

from __future__ import annotations

import argparse
import random
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from typing import List, Sequence, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

MIN_CONTRAST = 20.0  # grey levels between the black and the white screen


def flash_delays_ms(flips: Sequence[float], times: Sequence[float], levels: Sequence[float]) -> List[float]:
    """Delay of each flip; flips without a clear brightness change are skipped."""
    t, y = np.asarray(times), np.asarray(levels)
    delays = []
    for flip in flips:
        before = y[(t > flip - 0.15) & (t <= flip)]
        after = y[(t > flip + 0.35) & (t <= flip + 0.55)]
        if not len(before) or not len(after):
            continue
        start, end = float(np.median(before)), float(np.median(after))
        if abs(end - start) < MIN_CONTRAST:
            continue
        window = (t > flip) & (t <= flip + 0.55)
        crossed = (y[window] - (start + end) / 2) * np.sign(end - start) >= 0
        delays.append((float(t[window][np.argmax(crossed)]) - flip) * 1000.0)
    return delays


def self_test() -> None:
    times = np.arange(0.0, 20.0, 1 / 60)
    flips = [1.0 + 0.8 * i for i in range(20)]
    levels = [40.0 + 160.0 * (np.searchsorted(flips, t - 0.070, side="right") % 2) for t in times]
    delays = flash_delays_ms(flips, times, levels)
    assert len(delays) == 20 and all(69.9 <= d <= 70 + 1000 / 60 + 0.1 for d in delays), delays
    assert flash_delays_ms(flips, times, [40.0] * len(times)) == []
    print("self-test OK")


def main() -> None:
    ap = argparse.ArgumentParser(description="Automatic optical latency (screen flash)")
    ap.add_argument("--camera", type=int, default=None)
    ap.add_argument("--phone", default=None, help="'usb' or the phone address")
    ap.add_argument("--format", default="1280x720@60", help="phone only, WxH@fps")
    ap.add_argument("--flips", type=int, default=50)
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()
    if args.self_test:
        return self_test()
    if (args.camera is None) == (args.phone is None):
        ap.error("choose either --camera N or --phone usb")

    if args.phone is not None:
        from tools.phone_camera import PhoneCapture

        cap = PhoneCapture(args.phone, args.format)
    else:
        from src.config import DEFAULT_CONFIG_PATH, SystemConfig
        from src.main import open_camera

        cap = open_camera(SystemConfig.load(str(DEFAULT_CONFIG_PATH)), args.camera)

    samples: List[Tuple[float, float]] = []
    flips: List[float] = []
    stop = threading.Event()

    def reader() -> None:
        while not stop.is_set():
            ok, frame = cap.read()
            t = time.perf_counter()
            if ok:
                h, w = frame.shape[:2]
                samples.append((t, float(frame[h // 4 : 3 * h // 4 : 8, w // 4 : 3 * w // 4 : 8].mean())))

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    root = tk.Tk()
    root.attributes("-fullscreen", True, "-topmost", True)
    root.configure(bg="black")
    root.bind("<Escape>", lambda _e: root.destroy())

    def flip() -> None:
        if len(flips) >= args.flips:
            root.destroy()
            return
        flips.append(time.perf_counter())
        root.configure(bg="white" if len(flips) % 2 else "black")
        root.update_idletasks()
        root.after(random.randint(700, 900), flip)  # random phase against the camera frames

    root.after(2000, flip)
    try:
        root.mainloop()
    finally:
        stop.set()
        thread.join(3.0)
        cap.release()

    times, levels = [s[0] for s in samples], [s[1] for s in samples]
    delays = flash_delays_ms(flips, times, levels)
    if len(delays) < 0.8 * len(flips) or not delays:
        raise SystemExit(f"Only {len(delays)}/{len(flips)} flashes seen: aim the camera at the screen.")
    p50, p95 = np.percentile(delays, [50, 95])
    print(f"N={len(delays)}/{len(flips)}, {1 / np.median(np.diff(times)):.1f} FPS")
    print(f"screen -> frame  median {p50:.1f}  p95 {p95:.1f}  min {min(delays):.1f}  max {max(delays):.1f} ms")


if __name__ == "__main__":
    main()
