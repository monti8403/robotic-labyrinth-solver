"""Labyrinth Studio: closed-loop maze solver with a Run screen and a Vision screen.

Usage:
    Labyrinth_Studio.bat                         (double click)
    python -m src.main --config config/phone_config.json
    python -m src.main --dry-run --camera 1      (no ESP32, USB webcam)
"""

from __future__ import annotations

import argparse
import ctypes
import queue
import sys
import threading
import time
import tkinter as tk
import traceback
from pathlib import Path
from typing import Any, Callable, Optional

import customtkinter as ctk
import cv2
import numpy as np
from serial import SerialException

from . import theme
from .actuator import EnricoESP32Actuator, connect_actuator
from .config import DEFAULT_CONFIG_PATH, SystemConfig
from .control import PlateDrive
from .logger import RunLogger
from .relative import GOAL_RADIUS_MM, RelativeController
from .ui_run import RunScreen, RunState
from .ui_tk import ThreadedCamera
from .ui_vision import VisionScreen, count_marker_candidates
from .vision import BallJumpGate, MazeMap, SteadyStateKalmanFilter, VisionPipeline, step_ball_filter

BORDER_MARGIN_MM = 5.0
BOARD_REDRAW_S = 1.0 / 30.0
VISION_REDRAW_S = 1.0 / 20.0
ACK_TIMEOUT_S = 0.060  # next command waits for the ESP32 acknowledgement, at most this long
FRAME_GAP_S = 0.1  # a longer gap without images stops the run
CAMERA_LOST_S = 3.0
LOG_PATH = Path(__file__).resolve().parents[1] / "logs" / "studio.log"


def open_camera(cfg: SystemConfig, camera_override: Optional[int] = None) -> cv2.VideoCapture:
    idx = cfg.camera.index if camera_override is None else camera_override
    api = cv2.CAP_DSHOW if cfg.camera.use_dshow else cv2.CAP_ANY
    last_cap: Optional[cv2.VideoCapture] = None
    for attempt in range(2):
        cap = cv2.VideoCapture(idx, api)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(idx, cv2.CAP_ANY)
        if not cap.isOpened():
            raise RuntimeError(
                f"Could not open webcam at index {idx} (use_dshow={cfg.camera.use_dshow}). "
                "Check USB connection and close other camera apps."
            )
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.camera.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.camera.height)
        if not cfg.camera.auto_exposure:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
            cap.set(cv2.CAP_PROP_EXPOSURE, cfg.camera.exposure)
        for _ in range(5):
            ok, frame = cap.read()
            if ok and frame is not None and float(frame.mean()) >= 1.0:
                return cap
            time.sleep(0.05)
        last_cap = cap
        if attempt == 0:
            print("[WARN] Camera returned black warm-up frames; reopening DirectShow stream...")
            cap.release()
            time.sleep(0.5)
    assert last_cap is not None
    return last_cap


def open_video_source(cfg: SystemConfig, camera_override: Optional[int] = None) -> Any:
    """Open either the USB webcam or iMuninn iPhone stream according to config/CLI."""
    if camera_override is None and cfg.camera.source in ("phone_usb", "phone_wifi"):
        from tools.phone_camera import PhoneCapture

        target = "usb" if cfg.camera.source == "phone_usb" else cfg.camera.phone_address.strip()
        if not target:
            raise RuntimeError("camera.source is 'phone_wifi' but camera.phone_address is empty")
        return PhoneCapture(
            target=target,
            video_format=cfg.camera.phone_format,
            stabilization=cfg.camera.phone_stabilization,
            lens=cfg.camera.phone_lens or None,
        )
    return open_camera(cfg, camera_override)


def is_in_geofence(x_mm: float, y_mm: float, width_mm: float, height_mm: float) -> bool:
    """Return whether the ball is inside the board's safe border."""
    return (BORDER_MARGIN_MM <= x_mm <= width_mm - BORDER_MARGIN_MM
            and BORDER_MARGIN_MM <= y_mm <= height_mm - BORDER_MARGIN_MM)


class Studio:
    """The window and the control loop. The loop runs in the Tk main thread, one step for each camera frame."""

    def __init__(self, root: ctk.CTk, args: argparse.Namespace, cfg: SystemConfig) -> None:
        self.root, self.args, self.cfg = root, args, cfg
        self.backend = "mock" if args.dry_run else (args.backend or cfg.actuator.backend)
        self.vision = VisionPipeline(cfg)
        if cfg.board.dynamic_homography:
            self.vision.forget_board()  # find the markers again: the camera may have moved since the last session
        self.jump_gate = BallJumpGate(max_jump_mm=cfg.filter.max_jump_mm)
        self.kalman = SteadyStateKalmanFilter(cfg.filter.kalman_sigma_r_mm, cfg.filter.kalman_sigma_a_mm_s2)
        self.drive = PlateDrive(cfg.control)
        self.relative = RelativeController(self.drive)
        self.logger = RunLogger(Path(args.config).resolve().parent.parent / "logs", f"closedloop_{self.backend}")

        self.camera: Optional[ThreadedCamera] = None
        self.actuator: Any = None
        self.state = RunState()
        self._events: queue.Queue = queue.Queue()
        self._camera_opening = self._reopen_camera = False

        self.maze: Optional[MazeMap] = None
        self.frame: Optional[np.ndarray] = None
        self.top: Optional[np.ndarray] = None
        self.ball = self.velocity = (0.0, 0.0)
        self.frame_seq = -1
        self.t_start = self.t_frame = self.t_ball = self.t_markers = time.perf_counter()
        self.t_capture: Optional[float] = None
        self.t_input = self.t_start  # start of the capture that gave the latest ball position
        self.t_drawn = 0.0

        self.seq = 0
        self.waiting_seq: Optional[int] = None
        self.t_sent = 0.0
        self.last_sent: Optional[tuple[float, float]] = None
        self.ack_ms = -1.0

        self._build()
        self.connect_camera()
        self.connect_board()

    # Window

    def _build(self) -> None:
        self.root.title("Labyrinth Solver")
        self.root.configure(fg_color=theme.BG)
        screen = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        if sys.platform == "win32":  # Tk keeps the size read before the window became DPI aware
            screen = tuple(map(ctypes.windll.user32.GetSystemMetrics, (0, 1)))
        scale = self.root._get_window_scaling()
        width, height = min(1280, int(screen[0] / scale) - 40), min(800, int(screen[1] / scale) - 100)
        self.root.geometry(f"{width}x{height}+{int(screen[0] - width * scale) // 2}+20")
        self.root.minsize(min(980, width), min(660, height))
        header = ctk.CTkFrame(self.root, fg_color=theme.PANEL, corner_radius=0, height=60)
        header.pack(fill="x")
        header.pack_propagate(False)
        theme.label(header, "Labyrinth Solver", 17, True).pack(side="left", padx=(20, 28))
        self.tabs = theme.segmented(header, ["Run", "Vision"], self.show_screen, width=200, height=34,
                                    dynamic_resizing=False)
        self.tabs.pack(side="left")
        self.links = {}
        for name in ("ESP32", "Camera"):
            box = ctk.CTkFrame(header, fg_color="transparent")
            box.pack(side="right", padx=(0, 20))
            dot = theme.label(box, "●", 12, color=theme.FAINT)
            dot.pack(side="left", padx=(0, 6))
            text = "Simulated board" if name == "ESP32" and self.backend == "mock" else name
            theme.label(box, text, color=theme.MUTED).pack(side="left")
            self.links[name] = dot
        theme.rule(self.root).pack(fill="x")

        body = ctk.CTkFrame(self.root, fg_color="transparent")
        body.pack(fill="both", expand=True, padx=20, pady=20)
        self.run_screen = RunScreen(
            body, speed=self.cfg.control.relative_speed_mm_s, on_arm=self.toggle_arm, on_stop=self.stop,
            on_calibrate=lambda: self.start_or_cancel(calibrate=True), on_run=lambda: self.start_or_cancel(),
            on_rescan=self.rescan_walls, on_retry=self.retry, on_speed=self.set_speed, on_place=self.place,
        )
        self.vision_screen = VisionScreen(
            body, self.vision, on_change=self.forget_walls, on_save=self.save, on_locate=self.locate_board,
            on_reconnect=self.connect_camera, on_lock=self.lock_camera,
        )
        self.screen = "Vision" if self.args.calibrate else "Run"
        self.tabs.set(self.screen)
        self._pack_screen()
        self.root.protocol("WM_DELETE_WINDOW", self.root.quit)
        self.root.bind("<KeyPress-space>", lambda _e: self.stop())

    def _pack_screen(self) -> None:
        shown, hidden = ((self.run_screen, self.vision_screen) if self.screen == "Run" else
                         (self.vision_screen, self.run_screen))
        hidden.pack_forget()
        shown.pack(fill="both", expand=True)
        self.t_drawn = 0.0

    def show_screen(self, name: str) -> None:
        self.screen = name
        if name == "Vision":
            self.stop()
        self._pack_screen()

    def notify(self, text: str = "", tone: str = "idle") -> None:
        self.state.notice, self.state.notice_tone = text, tone
        if text:
            print("[INFO] " + text.replace("\n", " "))

    # Connections: opened in a thread, so the window never freezes

    def _open(self, name: str, work: Callable[[], Any]) -> None:
        def worker() -> None:
            try:
                self._events.put((name, work(), None))
            except Exception as exc:
                self._events.put((name, None, exc))

        threading.Thread(target=worker, name=f"open-{name}", daemon=True).start()

    def connect_camera(self) -> None:
        self.stop()
        if self._camera_opening:
            self._reopen_camera = True  # the chosen source may have changed: open again when this attempt ends
            return
        self._camera_opening = True
        old, self.camera = self.camera, None
        self.state.camera, self.state.located = "connecting", False
        self.frame = self.top = self.t_capture = None
        self.frame_seq = -1
        self.vision_screen.lock.deselect()
        if self.cfg.board.dynamic_homography:
            self.vision.forget_board()
        self.forget_walls()

        def work() -> Any:
            if old is not None:
                old.stop_and_release()
            return open_video_source(self.cfg, self.args.camera if self.cfg.camera.source == "webcam" else None)

        self._open("camera", work)

    def connect_board(self) -> None:
        self.state.board = "connecting"
        port = self.args.port or self.cfg.actuator.port
        self._open("board", lambda: connect_actuator(self.backend, port, self.cfg.actuator.baud))

    def retry(self) -> None:
        if self.state.camera == "missing":
            self.connect_camera()
        if self.state.board == "missing":
            self.connect_board()

    def _connected(self, name: str, result: Any, error: Optional[Exception]) -> None:
        if name == "camera":
            self._camera_opening = False
            if self._reopen_camera:
                self._reopen_camera = False
                if result is not None:
                    result.release()
                self.connect_camera()
                return
            if error is None:
                self.camera = ThreadedCamera(result)
                self.t_frame = time.perf_counter()
            self.state.camera, self.state.camera_error = ("ok", "") if error is None else ("missing", str(error))
        else:
            self.actuator = result
            self.state.board, self.state.board_error = ("ok", "") if error is None else ("missing", str(error))
        print(f"[INFO] {name}: {'connected' if error is None else error}")

    def _board_lost(self, error: Exception) -> None:
        self.relative.cancel("Failsafe")
        self.state.armed = False
        self.state.board, self.state.board_error = "missing", "The USB connection was lost. Check the cable."
        print(f"[WARN] ESP32: {error}")
        actuator, self.actuator = self.actuator, None
        try:
            actuator.close()
        except OSError:
            pass

    def lock_camera(self, locked: bool) -> None:
        source = getattr(self.camera, "_cap", None)
        try:
            ok, message = source.set_camera_locks(locked) if hasattr(source, "set_camera_locks") else (
                False, "Only available with the iPhone.")
        except Exception as exc:
            ok, message = False, str(exc)
        if not ok:
            (self.vision_screen.lock.deselect if locked else self.vision_screen.lock.select)()
        self.vision_screen.say("" if ok else message)

    # Commands

    def _reset_filters(self) -> None:
        self.kalman.reset()
        self.jump_gate.reset()

    def stop(self) -> None:
        """Turn the servos off."""
        self.state.armed = False
        if self.relative.active:
            self.relative.cancel()
        if self.actuator is not None:
            self.actuator.stop()
        self.drive.reset()
        self._reset_filters()
        self.notify()

    def toggle_arm(self) -> None:
        if self.state.armed:
            self.stop()
            return
        self.notify()
        if self.actuator is None:
            return
        try:
            armed = self.actuator.enable()
        except SerialException as exc:
            self._board_lost(exc)
            return
        if armed:
            self.state.armed = True
            self.last_sent = self.waiting_seq = None
            self.drive.reset()
            self._reset_filters()
        else:
            self.notify("Servos did not arm\nCheck the servo power (SW1), then try again.", "error")

    def cancel(self) -> None:
        if self.relative.active:
            self.relative.cancel()
            self.send(self.drive.neutral_tilt(), time.perf_counter(), urgent=True)

    def start_or_cancel(self, calibrate: bool = False) -> None:
        if self.relative.active:
            self.cancel()
            return
        s = self.state
        start = self.ball if calibrate else self.cfg.control.relative_start_xy_mm
        if not (s.armed and s.ball and self.maze is not None and start is not None):
            return
        self.notify()
        if not self.relative.begin(self.t_input, self.ball, self.maze, self.cfg.board.width_mm, tuple(start),
                                   self.ball if calibrate else tuple(self.cfg.planner.goal_xy_mm), self.last_sent,
                                   calibrate=calibrate):
            self.notify("Cannot start\n" + self.relative.message, "warn")

    def set_speed(self, value: float) -> None:
        self.cfg.control.relative_speed_mm_s = float(value)

    def place(self, what: str, x_px: int, y_px: int) -> None:
        if self.top is None:
            return
        self.cancel()
        point = [round(v * self.cfg.board.mm_per_px, 2) for v in (x_px, y_px)]
        if what == "start":
            self.cfg.control.relative_start_xy_mm = point
        else:
            self.cfg.planner.goal_xy_mm = point
        self.notify()
        self._save_route()
        self.t_drawn = 0.0

    def _save_route(self) -> None:
        """Store start, goal and speed only: vision edits are saved with their own button."""
        saved = SystemConfig.load(self.args.config)
        now = (self.cfg.control.relative_start_xy_mm, self.cfg.planner.goal_xy_mm, self.cfg.control.relative_speed_mm_s)
        if now != (saved.control.relative_start_xy_mm, saved.planner.goal_xy_mm, saved.control.relative_speed_mm_s):
            saved.control.relative_start_xy_mm, saved.planner.goal_xy_mm, saved.control.relative_speed_mm_s = now
            saved.save(self.args.config)

    def save(self) -> None:
        self.cfg.save(self.args.config)
        self.vision_screen.say(f"Saved in {Path(self.args.config).name}")

    def forget_walls(self) -> None:
        """The walls are mapped again from the next frame."""
        self.cancel()
        self.maze = None

    def rescan_walls(self) -> None:
        self.forget_walls()
        self.run_screen.hint.configure(text="Walls mapped again.")

    def locate_board(self) -> None:
        if self.frame is None:
            return
        corners, mask = self.vision.detect_colored_markers(self.frame)
        if corners is None:
            self.vision_screen.say(f"{count_marker_candidates(mask, self.cfg.marker_hsv)} of 4 markers visible")
            return
        self.vision.compute_homography(corners)
        self.forget_walls()
        self.vision_screen.say("Board located")

    # Control loop

    def send(self, command: tuple[float, float], now: float, urgent: bool = False) -> bool:
        if not self.state.armed:
            return False
        paced = isinstance(self.actuator, EnricoESP32Actuator) and self.cfg.actuator.use_seq_ack
        if paced and not urgent and self.waiting_seq is not None and now - self.t_sent < ACK_TIMEOUT_S:
            return False
        seq = None
        if self.cfg.actuator.use_seq_ack:
            self.seq += 1
            seq = self.seq
        self.actuator.send_tilt(*command, seq=seq)
        self.last_sent = tuple(round(v, 2) for v in command) if isinstance(self.actuator, EnricoESP32Actuator) else command
        self.t_sent = time.perf_counter()
        if paced:
            self.waiting_seq = seq
        return True

    def _poll_ack(self) -> None:
        if not self.state.armed:
            self.waiting_seq = None
            return
        ack = self.actuator.poll_ack()
        if not self.actuator.enabled:
            self.stop()
            self.notify("Servos turned off by the ESP32\nCheck the servo power (SW1), then arm again.", "error")
            return
        if ack is not None:
            self.ack_ms = ack.rtt_ms
            if self.waiting_seq is not None and ack.seq >= self.waiting_seq:
                self.waiting_seq = None

    def tick(self) -> None:
        try:
            self._tick()
        except SerialException as exc:
            self._board_lost(exc)
        self.root.after(1, self.tick)

    def _tick(self) -> None:
        while not self._events.empty():
            self._connected(*self._events.get_nowait())
        self._poll_ack()
        captured = self.camera.get_latest(self.frame_seq) if self.camera is not None else None
        if captured is None:
            self._no_frame(time.perf_counter())
            return
        if self.relative.active and captured.seq != self.frame_seq + 1 and self.relative.estimator is not None:
            self.relative.estimator.interrupt()
        self.frame_seq = captured.seq
        interval = captured.t_end - self.t_frame
        if captured.capture_time_s is not None and self.t_capture is not None:
            interval = captured.capture_time_s - self.t_capture
        dt_s = max(1e-4, interval)
        self.t_frame, self.t_capture = captured.t_end, captured.capture_time_s
        self.state.camera = "ok"
        self.frame = self.vision.undistort(captured.frame)
        if self.screen == "Run":
            self._control(captured, dt_s)
        elif time.perf_counter() - self.t_drawn >= VISION_REDRAW_S:
            self._find_board(self.frame)
            self.vision_screen.show(self.frame)
            self._show_links()
            self.t_drawn = time.perf_counter()

    def _no_frame(self, now: float) -> None:
        if now - self.t_frame > FRAME_GAP_S and self.relative.active:
            self.relative.cancel("Failsafe")
            self.send(self.drive.neutral_tilt(), now, urgent=True)
            self.notify("Stopped: no camera images\nCheck the camera connection.", "error")
        if self.camera is not None and now - self.t_frame > CAMERA_LOST_S:
            self.state.camera = "missing"
            self.state.camera_error = "No images are arriving. Keep iMuninn open on the iPhone, then retry."
        if self.state.camera != "ok":
            self.state.ball = False
        # Between two images there is nothing new to draw.
        if now - max(self.t_drawn, self.t_frame) >= FRAME_GAP_S:
            self.t_drawn = now
            waiting = {"connecting": "Connecting to the camera", "ok": "Waiting for the first image"}.get(
                self.state.camera, "Camera not connected\n" + self.state.camera_error)
            if self.screen == "Vision":
                if self.state.camera != "ok" or self.frame is None:
                    self.vision_screen.show(None, waiting)
            else:
                if self.state.camera != "ok" or self.top is None:
                    self.run_screen.board.say(waiting.split("\n")[0])
                self.run_screen.update_state(self._current_state())
            self._show_links()

    def _find_board(self, frame: np.ndarray) -> bool:
        """Update the homography. Returns whether the board position is known."""
        now = time.perf_counter()
        if self.vision.H is not None and self.cfg.board.dynamic_homography:
            _, self.state.markers = self.vision.update_dynamic_homography(frame)
        elif self.vision.H is not None:
            self.state.markers = 4
        if self.state.markers == 4:
            self.t_markers = now
        # Moved too far to be followed, or never found: search the whole image, but never during a run.
        if self.vision.H is None or now - self.t_markers > 0.5 and not self.relative.active:
            corners, mask = self.vision.detect_colored_markers(frame)
            self.state.markers = 4 if corners is not None else min(3, count_marker_candidates(mask, self.cfg.marker_hsv))
            if corners is not None:
                self.vision.compute_homography(corners)
                self.t_markers = now
                self.maze = None
        self.state.located = self.vision.H is not None
        return self.state.located

    def _control(self, captured: Any, dt_s: float) -> None:
        cfg, relative, drive, s = self.cfg, self.relative, self.drive, self.state
        t1 = time.perf_counter()
        if not self._find_board(self.frame):
            self.cancel()
            s.ball = False
            if t1 - self.t_drawn >= VISION_REDRAW_S:
                self.t_drawn = t1
                self.run_screen.show_board(self.frame)
                self.run_screen.update_state(self._current_state())
                self._show_links()
            return
        rect = self.top = self.vision.rectify(self.frame)
        t2 = time.perf_counter()
        if self.maze is None:
            self.maze = self.vision.segment_maze(rect)

        t_ball_start = time.perf_counter()
        det = self.jump_gate.filter(self.vision.detect_ball(rect)[0])
        t3 = time.perf_counter()
        unstick_before, failures_before = drive.unstick_state, drive.unstick_failures
        if det.found:
            self.t_ball = t3
        else:
            drive.abort_unstick()
        fx, fy, vx, vy = step_ball_filter(self.kalman, det.found, det.x_mm, det.y_mm, dt_s)
        t4 = time.perf_counter()

        roll_cmd, pitch_cmd = drive.neutral_tilt()
        phase_before = relative.phase
        ball_lost = (t4 - self.t_ball) * 1000.0 > cfg.control.failsafe_timeout_ms
        at_border = det.found and not is_in_geofence(fx, fy, cfg.board.width_mm, cfg.board.height_mm)
        failsafe = int(ball_lost or at_border)
        if failsafe:
            if relative.active:
                relative.cancel("Failsafe")
                self.notify("Stopped: ball lost\nPut it back on the board and start again." if ball_lost else
                            "Stopped: ball at the border\nMove it towards the centre and start again.", "warn")
            drive.reset(reset_backlash=False)
            self._reset_filters()
            roll_cmd, pitch_cmd = drive.neutral_tilt()
        elif s.armed:
            raw = det.x_mm, det.y_mm
            roll_cmd, pitch_cmd = relative.step(captured.t_start, raw, raw, (vx, vy), dt_s, det.found)
            if relative.phase != phase_before:
                self._report_phase()
        if failures_before < 6 <= drive.unstick_failures:
            self.notify("The ball is stuck: still trying stronger pushes.", "warn")
        t5 = time.perf_counter()

        # A pulse edge must reach the ESP32 at once, even while the previous command waits for its ACK.
        cmd_sent = self.send(
            (roll_cmd, pitch_cmd), t5,
            urgent=bool(failsafe) or unstick_before != drive.unstick_state or phase_before != relative.phase
            or not det.found,
        )
        if cmd_sent and relative.active and relative.estimator is not None:
            relative.estimator.sent(captured.t_start, self.last_sent)
        t6 = time.perf_counter()
        self._poll_ack()
        ack_rtt_ms, self.ack_ms = self.ack_ms, -1.0

        s.ball, self.ball, self.velocity, self.t_input = det.found, (fx, fy), (vx, vy), captured.t_start
        cap_ms = captured.capture_ms
        proc_ms = (t6 - t1) * 1000.0
        queue_ms = max(0.0, (t1 - captured.t_end) * 1000.0)
        frame_to_cmd_ms = max(0.0, (t6 - captured.t_end) * 1000.0)
        total_pc_ms = max(0.0, (t6 - captured.t_start) * 1000.0)
        goal = cfg.planner.goal_xy_mm
        rel_level = drive.relative_level
        rel_sd = relative.estimator.sd if rel_level is not None and relative.estimator is not None else ("", "")
        rel_aim = relative.aim_xy
        self.logger.log(
            {
                "t_s": round(captured.t_start - self.t_start, 4),
                "dt_ms": round(dt_s * 1000.0, 3),
                "t_capture_ms": round(cap_ms, 3),
                "t_queue_ms": round(queue_ms, 3),
                "t_rectify_ms": round((t2 - t1) * 1000.0, 3),
                "t_ball_ms": round((t3 - t_ball_start) * 1000.0, 3),
                "t_filter_ms": round((t4 - t3) * 1000.0, 3),
                "t_control_ms": round((t5 - t4) * 1000.0, 3),
                "t_uart_write_ms": round((t6 - t5) * 1000.0, 3),
                "t_proc_ms": round(proc_ms, 3),
                "t_frame_to_cmd_ms": round(frame_to_cmd_ms, 3),
                "t_total_pc_ms": round(total_pc_ms, 3),
                "uart_ack_rtt_ms": round(ack_rtt_ms, 3),
                "ball_found": int(det.found),
                "x_raw_mm": round(det.x_mm, 2),
                "y_raw_mm": round(det.y_mm, 2),
                "x_filt_mm": round(fx, 2),
                "y_filt_mm": round(fy, 2),
                "vx_mm_s": round(vx, 2),
                "vy_mm_s": round(vy, 2),
                "roll_cmd_deg": round(roll_cmd, 2),
                "pitch_cmd_deg": round(pitch_cmd, 2),
                "failsafe": failsafe,
                "backlash_roll_deg": round(self.cfg.control.backlash_roll_deg, 3),
                "backlash_pitch_deg": round(self.cfg.control.backlash_pitch_deg, 3),
                "backlash_hysteresis_deg": round(self.cfg.control.backlash_hysteresis_deg, 3),
                "backlash_ramp_deg": round(self.drive.backlash_roll.ramp_deg, 3),
                "goal_reached": int(self.relative.phase == "Goal reached"),
                "goal_x_mm": round(goal[0], 2),
                "goal_y_mm": round(goal[1], 2),
                "roll_trim_deg": round(self.cfg.control.roll_trim_deg, 3),
                "pitch_trim_deg": round(self.cfg.control.pitch_trim_deg, 3),
                "filter_mode": "kalman",
                "t_optical_ms": round(captured.optical_ms, 3),
                "unstick_state": self.drive.unstick_state,
                "unstick_amp_deg": round(self.drive.unstick_amp_deg, 3),
                "cmd_sent": int(cmd_sent),
                "relative_phase": self.relative.phase,
                "level_roll_deg": rel_level[0] if rel_level else "",
                "level_pitch_deg": rel_level[1] if rel_level else "",
                "level_sd_roll_deg": rel_sd[0],
                "level_sd_pitch_deg": rel_sd[1],
                "aim_x_mm": rel_aim[0] if rel_aim else "",
                "aim_y_mm": rel_aim[1] if rel_aim else "",
                "v_ref_mm_s": self.relative.v_ref if self.relative.v_ref is not None else "",
            }
        )

        if t6 - self.t_drawn >= BOARD_REDRAW_S:
            self.t_drawn = t6
            self.run_screen.show_board(self._board_view())
            self.run_screen.update_state(self._current_state())
            self._show_links()

    def _report_phase(self) -> None:
        phase, message = self.relative.phase, self.relative.message
        if phase == "Level calibrated":
            _level, sd, gain = self.relative.calibration
            print(f"[INFO] Level calibrated in {self.relative.acquire_time:.1f} s, SD {sd[0]:.2f}/{sd[1]:.2f} deg, "
                  f"gain {gain[0]:.0f}/{gain[1]:.0f} mm/s2 per deg")
            self.notify("Level calibrated\nPress Start run.", "ok")
        elif phase == "Goal reached":
            runs = self.relative.runs_used
            self.notify("Goal reached\n" + (message or f"Level refined with {runs} run{'s' if runs != 1 else ''}."),
                        "warn" if message else "ok")
        elif not self.relative.active:
            self.notify(f"{phase}\n{message}", "warn")

    # Drawing

    def _current_state(self) -> RunState:
        s = self.state
        s.walls, s.start = self.maze is not None, self.cfg.control.relative_start_xy_mm is not None
        s.level = self.relative.calibration[0] if self.relative.calibration is not None else None
        s.phase = self.relative.phase
        return s

    def _show_links(self) -> None:
        for name, value in (("Camera", self.state.camera), ("ESP32", self.state.board)):
            color = {"ok": theme.OK, "missing": theme.ERROR}.get(value, theme.FAINT)
            if self.links[name].cget("text_color") != color:
                self.links[name].configure(text_color=color)

    def _board_view(self) -> np.ndarray:
        view, scale = self.top.copy(), self.cfg.board.px_per_mm
        if self.maze is not None:
            walls = self.maze.walls_bin_px > 0
            view[walls] = view[walls] // 2 + np.array((20, 20, 105), np.uint8)

        def px(point) -> tuple[int, int]:
            return round(point[0] * scale), round(point[1] * scale)

        def spot(point, color, name: str) -> None:
            centre = px(point)
            cv2.circle(view, centre, round(GOAL_RADIUS_MM * scale), color, 2, cv2.LINE_AA)
            cv2.circle(view, centre, 3, color, -1, cv2.LINE_AA)
            (w, _h), _ = cv2.getTextSize(name, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
            cv2.putText(view, name, (centre[0] - w // 2, centre[1] + 17), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1,
                        cv2.LINE_AA)

        if self.cfg.control.relative_start_xy_mm is not None:
            spot(self.cfg.control.relative_start_xy_mm, (168, 95, 31), "START")
        spot(self.cfg.planner.goal_xy_mm, (60, 125, 20), "GOAL")
        if self.state.ball:
            if self.relative.aim_xy is not None:
                cv2.line(view, px(self.ball), px(self.relative.aim_xy), (255, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(view, px(self.ball), round(self.cfg.maze.ball_radius_mm * scale), (255, 255, 255), 2, cv2.LINE_AA)
        return view

    def close(self) -> None:
        if self.actuator is not None:
            self.actuator.close()
        if self.camera is not None:
            self.camera.stop_and_release()
        self.logger.close_and_summarize()
        self._save_route()


def main() -> None:
    parser = argparse.ArgumentParser(description="Labyrinth Solver")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None, help="use the USB webcam with this index")
    parser.add_argument("--phone", type=str, default=None, help="iMuninn phone: 'usb' or its IP address")
    parser.add_argument("--phone-format", type=str, default=None, help="phone image format, e.g. 1440x1080@60")
    parser.add_argument("--backend", type=str, default=None, choices=["enrico", "zephyr", "mock"])
    parser.add_argument("--port", type=str, default=None, help="ESP32 serial port, found automatically if omitted")
    parser.add_argument("--dry-run", action="store_true", help="simulate the ESP32")
    parser.add_argument("--calibrate", action="store_true", help="open on the Vision screen")
    args = parser.parse_args()

    if sys.stdout is None:  # started without a console by Labyrinth_Studio.bat
        LOG_PATH.parent.mkdir(exist_ok=True)
        sys.stdout = sys.stderr = LOG_PATH.open("w", encoding="utf-8", buffering=1)
    ctypes.windll.kernel32.CreateMutexW(None, False, "LabyrinthSolver")  # Windows frees it when the program ends
    if ctypes.windll.kernel32.GetLastError() == 183:  # already running: camera and ESP32 are taken
        window = ctypes.windll.user32.FindWindowW("TkTopLevel", "Labyrinth Solver")
        ctypes.windll.user32.ShowWindow(window, 9)
        ctypes.windll.user32.SetForegroundWindow(window)
        return

    cfg = SystemConfig.load(args.config)
    if args.camera is not None:
        cfg.camera.source, cfg.camera.index = "webcam", args.camera
    elif args.phone is not None:
        cfg.camera.source = "phone_usb" if args.phone.lower() == "usb" else "phone_wifi"
        if cfg.camera.source == "phone_wifi":
            cfg.camera.phone_address = args.phone
    if args.phone_format is not None:
        cfg.camera.phone_format = args.phone_format

    ctk.set_appearance_mode("dark")
    root = ctk.CTk()
    studio = Studio(root, args, cfg)
    root.after(1, studio.tick)
    try:
        root.mainloop()
    finally:
        studio.close()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        traceback.print_exc()
        ctypes.windll.user32.MessageBoxW(None, f"{type(error).__name__}: {error}", "Labyrinth Solver", 0x10)
        sys.exit(1)
