"""Run screen: the board, what is missing, and the few commands needed to solve the maze."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Optional

import customtkinter as ctk
import numpy as np

from . import theme

SPEED_RANGE_MM_S = (40, 100)
RUNNING = {
    "Level X": ("Calibrating level", "The plate rocks the ball to find the true horizontal."),
    "Level Y": ("Calibrating level", "The plate rocks the ball to find the true horizontal."),
    "To start": ("Going to the start", "The run begins when the ball reaches the start point."),
    "To goal": ("Solving the maze", "The ball is on its way to the goal."),
}


@dataclass
class RunState:
    camera: str = "connecting"  # "connecting" | "ok" | "missing"
    board: str = "connecting"  # same values, for the ESP32
    camera_error: str = ""
    board_error: str = ""
    markers: int = 0
    located: bool = False  # a homography is available
    ball: bool = False
    walls: bool = False
    start: bool = False
    armed: bool = False
    level: Optional[tuple[float, float]] = None
    phase: str = "Idle"
    notice: str = ""  # outcome of the last action
    notice_tone: str = "idle"

    @property
    def running(self) -> bool:
        return self.phase in RUNNING


def guide(s: RunState) -> tuple[str, str, str, set[str]]:
    """Title, explanation, tone and enabled actions ("arm", "calibrate", "run") for the current state."""
    actions = {"arm"} if s.board == "ok" else set()
    if s.running:
        action = "calibrate" if s.phase.startswith("Level") else "run"
        title, detail = RUNNING[s.phase]
        return title, s.notice or detail, "busy", actions | {action}
    ready = s.armed and s.ball and s.walls and s.camera == "ok"
    if ready:
        actions.add("calibrate")
        if s.level is not None and s.start:
            actions.add("run")
    if s.camera == "connecting":
        return "Connecting to the camera", "This takes a few seconds.", "busy", actions
    if s.camera == "missing":
        return "Camera not connected", s.camera_error, "error", actions
    if not s.located:
        return ("Board not located", f"{s.markers} of 4 red markers visible. Check the framing, or the marker colours "
                "in Vision.", "warn", actions)
    if s.board == "connecting":
        return "Connecting to the ESP32", "This takes a few seconds.", "busy", actions
    if s.board == "missing":
        return "ESP32 not connected", s.board_error, "error", actions
    if s.notice:
        title, _, detail = s.notice.partition("\n")
        return title, detail, s.notice_tone, actions
    if not s.ball:
        return "Ball not found", "Put the blue ball on the board, or check its colours in Vision.", "warn", actions
    if not s.armed:
        return "Ready", "Turn on the servo power (SW1), then arm the servos.", "idle", actions
    if s.level is None:
        return ("Calibrate the level", "Put the ball in an open area, at least 30 mm from the border.", "idle", actions)
    if not s.start:
        return "Choose the start", "Press Set start, then click the board.", "idle", actions
    return "Ready to run", "The ball goes to the start first, then to the goal.", "ok", actions


class RunScreen(ctk.CTkFrame):
    def __init__(self, parent, *, speed: float, on_arm: Callable[[], None], on_stop: Callable[[], None],
                 on_calibrate: Callable[[], None], on_run: Callable[[], None], on_rescan: Callable[[], None],
                 on_retry: Callable[[], None], on_speed: Callable[[float], None],
                 on_place: Callable[[str, int, int], None]) -> None:
        super().__init__(parent, fg_color="transparent")
        self._on_place = on_place
        self._placing = ""
        self._last: Optional[tuple] = None
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)

        self.board = theme.ImagePane(self, on_click=self._clicked)
        self.board.grid(row=0, column=0, sticky="nsew", padx=(0, 16))
        tools = ctk.CTkFrame(self, fg_color="transparent")
        tools.grid(row=1, column=0, sticky="ew", padx=(0, 16), pady=(12, 0))
        self.place_buttons = {
            "start": theme.button(tools, "Set start", lambda: self._place("start"), width=110),
            "goal": theme.button(tools, "Set goal", lambda: self._place("goal"), width=110),
        }
        for widget in self.place_buttons.values():
            widget.pack(side="left", padx=(0, 8))
        self.hint = theme.label(tools, "", color=theme.MUTED)
        self.hint.pack(side="left", padx=8)
        theme.button(tools, "Rescan walls", on_rescan, width=120).pack(side="right")

        side = ctk.CTkFrame(self, fg_color=theme.PANEL, corner_radius=8, border_width=1, border_color=theme.LINE,
                            width=340)
        side.grid(row=0, column=1, rowspan=2, sticky="ns")
        side.pack_propagate(False)
        inner = ctk.CTkFrame(side, fg_color="transparent")
        inner.pack(fill="both", expand=True, padx=20, pady=20)

        self.stop = theme.button(inner, "STOP   (Space)", lambda: None, True, 56,
                                 fg_color=theme.STOP, hover_color=theme.STOP_DARK)
        # CTk buttons act on release: an emergency stop must act on the press.
        self.stop.bind("<ButtonPress-1>", lambda _e: on_stop())
        self.stop.pack(side="bottom", fill="x")

        self.title = theme.label(inner, "", 20, True, wrap=296)
        self.title.pack(fill="x")
        self.detail = theme.label(inner, "", color=theme.MUTED, wrap=296)
        self.detail.pack(fill="x", pady=(4, 0))
        self.retry = theme.button(inner, "Retry connection", on_retry)

        self._rule = theme.rule(inner)
        self._rule.pack(fill="x", pady=12)
        self.checks: dict[str, tuple[ctk.CTkLabel, ctk.CTkLabel]] = {}
        for name in ("Markers", "Walls", "Ball", "Level"):
            row = ctk.CTkFrame(inner, fg_color="transparent")
            row.pack(fill="x", pady=2)
            dot = theme.label(row, "●", 11, color=theme.LINE, width=20)
            dot.pack(side="left")
            theme.label(row, name).pack(side="left")
            value = theme.label(row, "", color=theme.MUTED)
            value.pack(side="right")
            self.checks[name] = dot, value

        theme.rule(inner).pack(fill="x", pady=12)
        self.arm = theme.button(inner, "Arm servos", on_arm)
        self.calibrate = theme.button(inner, "Calibrate level", on_calibrate)
        self.run = theme.button(inner, "Start run", on_run)
        for widget in (self.arm, self.calibrate, self.run):
            widget.pack(fill="x", pady=(0, 8))
        self.speed = theme.Setting(inner, "Speed", *SPEED_RANGE_MM_S, 5, on_speed, " mm/s")
        self.speed.set(speed)
        self.speed.pack(fill="x", pady=(8, 16))

    def _place(self, what: str) -> None:
        self._placing = "" if self._placing == what else what
        for name, widget in self.place_buttons.items():
            theme.set_primary(widget, name == self._placing)
        self.hint.configure(text=f"Click the board to place the {self._placing}." if self._placing else "")

    def _clicked(self, x: int, y: int) -> None:
        if self._placing:
            what = self._placing
            self._place(what)
            self._on_place(what, x, y)

    def update_state(self, s: RunState) -> None:
        """Refresh only what changed: this is called up to 30 times a second."""
        title, detail, tone, actions = guide(s)
        checks = {
            "Markers": (s.markers == 4, f"{s.markers} of 4"),
            "Walls": (s.walls, "Mapped" if s.walls else "Not mapped"),
            "Ball": (s.ball, "Found" if s.ball else "Not found"),
            "Level": (s.level is not None,
                      "Not calibrated" if s.level is None else f"{s.level[0]:+.2f}°  {s.level[1]:+.2f}°"),
        }
        view = (title, detail, tone, frozenset(actions), tuple(checks.values()), s.armed, s.phase, s.camera, s.board)
        if view == self._last:
            return
        self._last = view
        self.title.configure(text=title, text_color=theme.TONES[tone])
        self.detail.configure(text=detail)
        if "missing" in (s.camera, s.board):
            self.retry.pack(fill="x", pady=(12, 0), before=self._rule)
        else:
            self.retry.pack_forget()
        for name, (good, text) in checks.items():
            dot, value = self.checks[name]
            dot.configure(text_color=theme.OK if good else theme.LINE)
            value.configure(text=text)
        calibrating = s.running and s.phase.startswith("Level")
        driving = s.running and not calibrating
        self.arm.configure(text="Disarm servos" if s.armed else "Arm servos")
        self.calibrate.configure(text="Cancel calibration" if calibrating else "Calibrate level")
        self.run.configure(text="Cancel run" if driving else "Start run")
        following = "" if s.running else ("run" if "run" in actions else "calibrate" if "calibrate" in actions
                                          else "arm" if not s.armed else "")
        for name, widget in (("arm", self.arm), ("calibrate", self.calibrate), ("run", self.run)):
            widget.configure(state="normal" if name in actions else "disabled")
            theme.set_primary(widget, name == following and name in actions)

    def show_board(self, image: np.ndarray) -> None:
        self.board.show(image)
