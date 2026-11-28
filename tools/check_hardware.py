"""Quick hardware probe: detects available COM/USB serial ports (ESP32)
and probes USB webcams (index, resolution, measured FPS).

Usage:
    python tools/check_hardware.py
"""

from __future__ import annotations

import time


def check_serial_ports() -> None:
    print("=== Serial / COM Ports ===")
    try:
        from serial.tools import list_ports
    except ImportError:
        print("  [ERROR] pyserial not installed. Run: pip install pyserial")
        return

    ports = list(list_ports.comports())
    if not ports:
        print("  No serial ports detected.")
        return
    for p in ports:
        print(f"  - {p.device}: {p.description} (HWID: {p.hwid})")


def check_webcams(max_idx: int = 4) -> None:
    print("\n=== USB Webcams (CAP_DSHOW) ===")
    try:
        import cv2
    except ImportError:
        print("  [ERROR] opencv-python not installed. Run: pip install opencv-python")
        return

    found_any = False
    for idx in range(max_idx):
        cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap.set(cv2.CAP_PROP_FPS, 30)

        # Warm-up 5 frames
        ok = False
        frame = None
        for _ in range(5):
            ok, frame = cap.read()
        if not ok or frame is None:
            cap.release()
            continue

        found_any = True
        h, w = frame.shape[:2]
        n_frames = 30
        t0 = time.perf_counter()
        read_ok = 0
        for _ in range(n_frames):
            r, _ = cap.read()
            if r:
                read_ok += 1
        elapsed = max(1e-6, time.perf_counter() - t0)
        fps = read_ok / elapsed
        reported_fps = cap.get(cv2.CAP_PROP_FPS)
        print(
            f"  - Camera {idx}: {w}x{h} | measured {fps:.1f} FPS "
            f"(reported: {reported_fps:.1f} FPS)"
        )
        cap.release()

    if not found_any:
        print("  No working webcam detected on indices 0..3.")


if __name__ == "__main__":
    check_serial_ports()
    check_webcams()
