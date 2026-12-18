"""iMuninn phone as a low-latency camera, plus a one-way latency test.

PhoneCapture has the read()/release() interface of cv2.VideoCapture, so it works
inside ThreadedCamera. Every frame carries the phone's capture timestamp, mapped
to the PC clock: latency is measured on each frame, without a screen stopwatch.

Two defaults of imuninn 0.4.0 are avoided on purpose:
- H264Decoder (parser + frame threading) holds back 9 frames here; this one holds 0.
- its PC clock is time.time_ns(), which steps up to 10 ms on Windows / Python 3.10.

Usage:
    python tools/phone_camera.py --self-test
    python tools/phone_camera.py                        # iPhone on the USB cable
    python tools/phone_camera.py 172.20.10.1            # Wi-Fi address shown in the app
    python tools/phone_camera.py --format 1920x1080@30 --frames 600
"""

from __future__ import annotations

import argparse
import asyncio
import queue
import sys
import threading
import time
from pathlib import Path
from typing import Iterator, Optional, Tuple

import av
import imuninn
import imuninn.client
import numpy as np
from imuninn.proto import imuninn_pb2 as pb

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools import usbmux

imuninn.client.pc_time_ns = time.perf_counter_ns
if sys.platform == "win32":
    # The default proactor loop crashed the interpreter at exit (segfault) once in a while.
    asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())

DEFAULT_FORMAT = "1280x720@60"


class LowDelayDecoder:
    """H.264 access unit in, BGR frame out on the same call. pts carries the capture time."""

    def __init__(self) -> None:
        self._codec = av.CodecContext.create("h264", "r")
        self._codec.thread_type = "SLICE"
        self._codec.flags |= av.codec.context.Flags.low_delay

    def decode(self, data: bytes, pts: int) -> Iterator[Tuple[int, np.ndarray]]:
        packet = av.Packet(data)
        packet.pts = pts
        for frame in self._codec.decode(packet):
            yield frame.pts, frame.to_ndarray(format="bgr24")


class PhoneCapture:
    def __init__(
        self,
        target: str = "usb",
        video_format: str = DEFAULT_FORMAT,
        stabilization: str = "off",
        lens: Optional[str] = None,
    ) -> None:
        self._queue: queue.Queue = queue.Queue()
        self._decoder: Optional[LowDelayDecoder] = None
        self._last_seq: Optional[int] = None
        self._closed = threading.Event()
        self._dev_lock = threading.Lock()
        self.locks_enabled = False
        self.capture_time_s: Optional[float] = None
        self.arrival_ms = self.decoded_ms = float("nan")
        if target == "usb":
            # The forwarded port is TCP only, so every stream goes through the WebSocket.
            address = f"127.0.0.1:{usbmux.forward(7420)}"
            self.dev = imuninn.connect(address, data_transport="websocket")
        else:
            self.dev = imuninn.connect(target)
        try:
            self._set("session.mode", "camera")
            self._set("rgb.enabled", True)
            if lens:
                self._set("rgb.lens", lens)
            if stabilization:
                self._set("rgb.stabilization", stabilization)
            self._set("rgb.camera_format", video_format)
            self.dev.on("rgb", lambda s: self._queue.put((time.perf_counter_ns(), s)))
            self.dev.start()
        except BaseException:
            self.dev.close()
            raise

    def _set(self, key: str, value: object) -> None:
        for field in self.dev.set(key, value).fields:
            if field.status == pb.ConfigResult.FieldResult.STATUS_REJECTED:
                choices = [
                    list(p.choices)
                    for s in self.dev.capabilities.streams
                    for p in s.params
                    if p.key.endswith(key.split(".")[-1])
                ]
                raise RuntimeError(f"Phone rejected {key}={value}: {field.reason}. Choices: {choices}")

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        """Next decoded frame, or (False, None) after 2 s without one or on close."""
        while not self._closed.is_set():
            deadline = time.monotonic() + 2.0
            sample_item = None
            while not self._closed.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False, None
                try:
                    sample_item = self._queue.get(timeout=min(0.1, remaining))
                    break
                except queue.Empty:
                    continue
            if self._closed.is_set() or sample_item is None:
                return False, None
            t_arrival, sample = sample_item
            # After a lost frame the references are gone: restart from the next keyframe.
            if self._last_seq is not None and sample.header.seq != self._last_seq + 1:
                self._decoder = None
            self._last_seq = sample.header.seq
            if self._decoder is None:
                if not sample.keyframe:
                    continue
                self._decoder = LowDelayDecoder()
            for t_device, image in self._decoder.decode(sample.data, sample.header.device_time_ns):
                t_capture = self.dev.to_pc_time_ns(t_device)
                self.capture_time_s = t_capture / 1e9
                self.decoded_ms = (time.perf_counter_ns() - t_capture) / 1e6
                self.arrival_ms = (t_arrival - t_capture) / 1e6
                return True, image
        return False, None

    def set_camera_locks(self, locked: bool) -> Tuple[bool, str]:
        """Toggle iMuninn exposure, focus, and white balance between 'locked' and 'auto'."""
        mode = "locked" if locked else "auto"
        applied = []
        errors = []
        with self._dev_lock:
            if self._closed.is_set():
                return False, "CAM CLOSED"
            for key, tag in (
                ("rgb.exposure_mode", "AE"),
                ("rgb.focus_mode", "AF"),
                ("rgb.white_balance_mode", "WB"),
            ):
                try:
                    res = self.dev.set(key, mode)
                    rejected = [
                        f.reason
                        for f in res.fields
                        if f.status == pb.ConfigResult.FieldResult.STATUS_REJECTED
                    ]
                    if rejected:
                        errors.append(f"{tag}:{rejected[0]}")
                    else:
                        applied.append(tag)
                except Exception as exc:
                    errors.append(f"{tag}:{exc}")
            if applied:
                self.locks_enabled = bool(locked)
                label = "LOCKED" if locked else "AUTO"
                suffix = f" (err: {', '.join(errors)})" if errors else ""
                return True, f"{label} ({'/'.join(applied)}){suffix}"
            return False, f"LOCK ERR ({', '.join(errors) or 'unknown'})"

    def release(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        with self._dev_lock:
            try:
                self.dev.stop()
            except Exception:
                pass
            try:
                self.dev.close()
            except Exception:
                pass


def self_test() -> None:
    """Synthetic 720p stream: each packet must return its own frame immediately."""
    enc = av.CodecContext.create("libx264", "w")
    enc.width, enc.height, enc.pix_fmt, enc.framerate = 1280, 720, "yuv420p", 60
    enc.max_b_frames = 0
    enc.options = {"tune": "zerolatency"}
    dec = LowDelayDecoder()
    for i in range(60):
        src = av.VideoFrame.from_ndarray(np.full((720, 1280, 3), i * 4, np.uint8), format="bgr24")
        (packet,) = enc.encode(src.reformat(format="yuv420p"))
        ((pts, image),) = dec.decode(bytes(packet), i * 1_000_000)
        assert pts == i * 1_000_000 and abs(float(image.mean()) - i * 4) < 4, (i, pts, image.mean())
    print("self-test OK: 60/60 frames, none held back")


def main() -> None:
    ap = argparse.ArgumentParser(description="iMuninn one-way video latency")
    ap.add_argument("target", nargs="?", default="usb", help="'usb' (default) or the phone address")
    ap.add_argument("--format", default=DEFAULT_FORMAT, help="WxH@fps")
    ap.add_argument("--frames", type=int, default=600)
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()
    if args.self_test:
        return self_test()

    cam = PhoneCapture(args.target, args.format)
    try:
        arrival, decoded, done = [], [], []
        for i in range(args.frames + 60):  # first 60 frames: camera and decoder warm-up
            ok, image = cam.read()
            if not ok:
                raise RuntimeError("No video for 2 s: keep the app in the foreground and the phone unlocked.")
            if i >= 60:
                arrival.append(cam.arrival_ms)
                decoded.append(cam.decoded_ms)
                done.append(time.perf_counter())
        offset = cam.dev.clock_offset_ns
        rtt_ms = cam.dev._client.clock_rtt_ns / 1e6
        drift_ms = (cam.dev.time_sync() - offset) / 1e6
        print(f"{image.shape[1]}x{image.shape[0]}, N={len(decoded)}, {1 / np.mean(np.diff(done)):.1f} FPS")
        for name, values in (("capture -> PC arrival", arrival), ("capture -> decoded", decoded)):
            p50, p95 = np.percentile(values, [50, 95])
            print(f"{name:22s} median {p50:6.1f}  p95 {p95:6.1f}  max {max(values):6.1f} ms")
        print(f"clock: RTT {rtt_ms:.1f} ms (error up to {rtt_ms / 2:.1f} ms), change during test {drift_ms:+.1f} ms")
    finally:
        cam.release()


if __name__ == "__main__":
    main()
