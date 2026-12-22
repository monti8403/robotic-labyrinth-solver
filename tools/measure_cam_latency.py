"""Optical Camera Latency Probe (Stopwatch-on-Screen Dashboard).

Single resizable dark-theme window displaying a high-contrast millisecond counter
at the top and a resizable live webcam pane below. Point the webcam at the top
counter and press SPACE (or 'Freeze & Save') to capture logs/cam_latency_probe.png.
Optical + USB + display latency = (TOP counter ms) - (Captured counter ms).

Usage:
    python tools/measure_cam_latency.py --camera 1
    python tools/measure_cam_latency.py --phone usb   # iMuninn phone
"""

from __future__ import annotations

import argparse
import sys
import time
import tkinter as tk
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.config import DEFAULT_CONFIG_PATH, SystemConfig
from src.main import open_camera
from src.vision import save_image_unicode
from src.ui_tk import (
    FONT_UI,
    THEME,
    ThreadedCamera,
    VideoPane,
    configure_root,
    make_button,
    present_window,
)


def main() -> None:
    parser = argparse.ArgumentParser(description="Optical Camera Latency Probe")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None)
    parser.add_argument("--phone", default=None, help="iMuninn phone: 'usb' or its address, instead of --camera")
    args = parser.parse_args()

    cfg = SystemConfig.load(args.config)
    if args.phone is not None:
        from tools.phone_camera import PhoneCapture

        cam = ThreadedCamera(PhoneCapture(args.phone))
    else:
        cam = ThreadedCamera(open_camera(cfg, args.camera))

    out_path = ROOT / "logs" / "cam_latency_probe.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    root = tk.Tk()
    configure_root(root, "Robotic Labyrinth — Optical Camera Latency Probe", "960x740", (640, 480), defer_show=True)

    top_bar = tk.Frame(root, bg="#0B0F17", highlightbackground=THEME["border"], highlightthickness=1, pady=12)
    top_bar.pack(fill=tk.X, padx=10, pady=(10, 6))

    clock_var = tk.StringVar(value="00000.0 ms")
    tk.Label(
        top_bar,
        textvariable=clock_var,
        bg="#0B0F17",
        fg="#FACC15",
        font=("Consolas", 46, "bold"),
    ).pack()

    status_var = tk.StringVar(
        value="Point webcam at the yellow millisecond counter above, then press SPACE (or Freeze & Save)."
    )
    tk.Label(top_bar, textvariable=status_var, bg="#0B0F17", fg=THEME["muted"], font=FONT_UI).pack(pady=(4, 0))

    video_pane = VideoPane(root, "Live Webcam View", "Optical Latency Probe")
    video_pane.pack(fill=tk.BOTH, expand=True, padx=10, pady=4)

    btn_bar = tk.Frame(root, bg=THEME["panel"], pady=8, padx=10)
    btn_bar.pack(fill=tk.X, padx=10, pady=(2, 10))

    frozen = False
    latest_frame: Optional[np.ndarray] = None
    last_frame_seq = -1
    latest_ms = 0.0
    t0 = time.perf_counter()

    def freeze_and_save() -> None:
        nonlocal frozen
        if latest_frame is None:
            return
        frozen = True
        banner = np.zeros((150, latest_frame.shape[1], 3), dtype=np.uint8)
        cv2.putText(banner, f"{latest_ms:09.1f} ms", (25, 105), cv2.FONT_HERSHEY_SIMPLEX, 2.4, (0, 255, 255), 5)
        saved = save_image_unicode(out_path, np.vstack([banner, latest_frame]))
        if saved:
            status_var.set(f"FROZEN at {latest_ms:.1f} ms | Saved -> {out_path.name} (Latency = TOP ms - Captured ms)")
            print(f"[SAVED] Snapshot at {latest_ms:.1f} ms -> {out_path}")
        else:
            status_var.set(f"FROZEN at {latest_ms:.1f} ms | ERROR saving {out_path.name}")
            print(f"[WARN] Failed to encode/save snapshot -> {out_path}")

    def resume() -> None:
        nonlocal frozen
        frozen = False
        status_var.set("LIVE — Point webcam at TOP counter, press SPACE to freeze.")

    make_button(btn_bar, "Freeze & Save (SPACE)", freeze_and_save, bg=THEME["green_dark"], fg="#ECFDF5").pack(
        side=tk.LEFT, padx=(0, 8)
    )
    make_button(btn_bar, "Resume (r)", resume).pack(side=tk.LEFT, padx=(0, 8))
    make_button(btn_bar, "Quit (q / ESC)", lambda: on_close(), bg=THEME["red_dark"], fg="#FEF2F2").pack(side=tk.RIGHT)
    tk.Label(
        btn_bar,
        text="Legend: Yellow clock = PC display time | Latency = TOP ms - Captured ms in video",
        bg=THEME["panel"],
        fg=THEME["muted"],
        font=FONT_UI,
    ).pack(side=tk.LEFT, padx=10)

    running = True

    def on_close() -> None:
        nonlocal running
        running = False
        root.quit()

    def on_key(event: tk.Event) -> Optional[str]:  # type: ignore[type-arg]
        if event.keysym == "space":
            freeze_and_save()
            return "break"
        if event.keysym == "Escape" or event.char == "q":
            on_close()
            return "break"
        if event.char == "r":
            resume()
        return None

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.bind("<KeyPress>", on_key)

    def tick() -> None:
        nonlocal latest_frame, last_frame_seq, latest_ms
        if not running:
            return
        if not frozen:
            latest_ms = (time.perf_counter() - t0) * 1000.0
            clock_var.set(f"{latest_ms:08.1f} ms")
            captured = cam.get_latest(last_frame_seq)
            if captured is not None:
                last_frame_seq = captured.seq
                latest_frame = captured.frame
                video_pane.set_subtitle(f"{latest_frame.shape[1]}x{latest_frame.shape[0]}")
                video_pane.update_frame(latest_frame)
        if running:
            root.after(10, tick)

    present_window(root)
    root.after(10, tick)
    try:
        root.mainloop()
    finally:
        running = False
        cam.stop_and_release()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
