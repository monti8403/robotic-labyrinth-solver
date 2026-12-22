"""Vision screen: every step of the image pipeline, live, next to the settings that control it."""

from __future__ import annotations

import copy
import math
from typing import Callable, Optional, Union

import customtkinter as ctk
import cv2
import numpy as np

from . import theme
from .config import HSVRangeConfig
from .vision import VisionPipeline

STEPS = ("Markers", "Top view", "Walls", "Ball")
ABOUT = {
    "Markers": "Four red markers give the corners of the board. The image is blurred, converted to HSV and thresholded; "
               "each marker is the centroid of its region, from the image moments.",
    "Top view": "The four corners define a homography that maps the board to a flat view with a known scale. It is "
                "updated on every frame, so the view stays aligned while the plate tilts.",
    "Walls": "The grayscale image is thresholded, then opening removes specks and closing bridges gaps. Walls are "
             "inflated by the ball radius, so the ball can be planned as a single point.",
    "Ball": "HSV threshold minus the marker colour, then opening and closing. Regions with the wrong size or a shape far "
            "from a circle are rejected. The position is the centroid.",
}
METHODS = {"Adaptive": "adaptive", "Otsu": "otsu", "Manual": "manual_thresh", "Colour": "hsv"}
METHOD_NOTES = {
    "adaptive": "Each pixel is compared with the mean around it. Works with shadows and uneven light.",
    "otsu": "One threshold for the whole image, chosen from the histogram. Shadows can be read as walls.",
    "manual_thresh": "One threshold for the whole image, set by hand.",
    "hsv": "Walls are found by colour instead of brightness.",
}
SOURCES = {"iPhone (USB)": "phone_usb", "Webcam": "webcam"}
ORANGE, GREEN, RED, BLUE = (30, 140, 255), (75, 170, 40), (40, 40, 210), (190, 110, 30)

View = tuple[str, Union[np.ndarray, str]]


def count_marker_candidates(mask: np.ndarray, hsv_cfg: HSVRangeConfig) -> int:
    """Count distinct marker regions of a valid size in a binary mask."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    regions = []
    for contour in contours:
        area, m = cv2.contourArea(contour), cv2.moments(contour)
        if hsv_cfg.min_area_px <= area <= hsv_cfg.max_area_px and m["m00"] > 0:
            regions.append((area, m["m10"] / m["m00"], m["m01"] / m["m00"]))
    distinct: list[tuple[float, float]] = []
    for _area, x, y in sorted(regions, reverse=True):
        if all(math.hypot(x - dx, y - dy) >= 40.0 for dx, dy in distinct):
            distinct.append((x, y))
    return len(distinct)


def _tint(image: np.ndarray, mask: np.ndarray, color: tuple[int, int, int], strength: float = 0.55) -> np.ndarray:
    out = image.copy()
    out[mask > 0] = ((1 - strength) * image[mask > 0] + strength * np.array(color)).astype(np.uint8)
    return out


def _with_corners(frame: np.ndarray, corners: Optional[np.ndarray]) -> np.ndarray:
    out = frame.copy()
    if corners is not None:
        size = max(1, frame.shape[1] // 480)
        cv2.polylines(out, [corners.astype(np.int32)], True, GREEN, 2 * size, cv2.LINE_AA)
        for name, (x, y) in zip("1234", corners.astype(int)):
            cv2.circle(out, (int(x), int(y)), 6 * size, GREEN, -1, cv2.LINE_AA)
            cv2.putText(out, name, (int(x) + 10 * size, int(y) - 10 * size), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * size,
                        GREEN, 2 * size, cv2.LINE_AA)
    return out


def views(step: str, vision: VisionPipeline, frame: np.ndarray) -> tuple[list[View], list[tuple[str, str]]]:
    """Images of one step and the numbers it measures. Uses the same functions as the control loop."""
    cfg = vision.cfg
    if step in ("Markers", "Top view"):
        corners, mask = vision.detect_colored_markers(frame)
        camera = _with_corners(frame, corners)
        if step == "Markers":
            found = 4 if corners is not None else count_marker_candidates(mask, cfg.marker_hsv)
            return ([("Camera", camera), ("Marker mask", mask)],
                    [("Markers", f"{found} of 4"), ("Image", f"{frame.shape[1]} x {frame.shape[0]} px")])
    if vision.H is None:
        return [("Top view", "Board not located yet.\nTune the markers first.")], []
    top = vision.rectify(frame)
    board = cfg.board
    if step == "Top view":
        grid = top.copy()
        for mm in range(0, int(board.width_mm) + 1, 20):
            x = round(mm * board.px_per_mm)
            cv2.line(grid, (x, 0), (x, grid.shape[0]), BLUE, 1)
        for mm in range(0, int(board.height_mm) + 1, 20):
            y = round(mm * board.px_per_mm)
            cv2.line(grid, (0, y), (grid.shape[1], y), BLUE, 1)
        return ([("Camera", camera), ("Top view, 20 mm grid", grid)],
                [("Board", f"{board.width_mm:.0f} x {board.height_mm:.0f} mm"), ("Scale", f"{board.mm_per_px:.3f} mm/px")])
    if step == "Walls":
        maze = vision.segment_maze(top)
        gray = cv2.cvtColor(cv2.GaussianBlur(top, (5, 5), 0), cv2.COLOR_BGR2GRAY)
        space = _tint(_tint(top, maze.inflated_bin_px, ORANGE, 0.4), maze.walls_bin_px, RED, 0.7)
        numbers = [("Threshold", f"{maze.otsu_threshold:.0f} of 255")] if maze.otsu_threshold >= 0 else []
        return ([("Top view", top), ("Grayscale", gray), ("Walls", maze.walls_bin_px),
                 ("Space for the ball centre", space)],
                numbers + [("Map", f"{maze.occupancy_grid.shape[1]} x {maze.occupancy_grid.shape[0]} cells")])
    ball, mask = vision.detect_ball(top)
    marked = top.copy()
    if ball.found:
        centre = round(ball.x_px), round(ball.y_px)
        cv2.circle(marked, centre, round(cfg.maze.ball_radius_mm * board.px_per_mm), GREEN, 2, cv2.LINE_AA)
        cv2.drawMarker(marked, centre, GREEN, cv2.MARKER_CROSS, 12, 2, cv2.LINE_AA)
    return ([("Top view", marked), ("Ball mask", mask)],
            [("Position", f"{ball.x_mm:.1f}, {ball.y_mm:.1f} mm"), ("Area", f"{ball.area_px:.0f} px"),
             ("Circularity", f"{ball.circularity:.2f}")] if ball.found else [("Ball", "Not found")])


class VisionScreen(ctk.CTkFrame):
    """`on_change` runs after every edit, `on_save` writes the preset."""

    def __init__(self, parent, vision: VisionPipeline, *, on_change: Callable[[], None], on_save: Callable[[], None],
                 on_locate: Callable[[], None], on_reconnect: Callable[[], None],
                 on_lock: Callable[[bool], None]) -> None:
        super().__init__(parent, fg_color="transparent")
        self.vision, self.cfg = vision, vision.cfg
        self._on_change, self._on_save = on_change, on_save
        self._refreshers: list[Callable[[], None]] = []
        self.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)

        self.steps = theme.segmented(self, list(STEPS), self.select, height=34, width=420, dynamic_resizing=False)
        self.steps.grid(row=0, column=0, sticky="w")
        self.about = theme.label(self, "", color=theme.MUTED, wrap=760, height=40)
        self.about.grid(row=1, column=0, sticky="ew", padx=(2, 16), pady=(10, 12))
        self._stage = ctk.CTkFrame(self, fg_color="transparent")
        self._stage.grid(row=2, column=0, sticky="nsew", padx=(0, 16))
        self._stage.grid_propagate(False)
        # Follow the stage, not the label: a label that wraps to its own width resizes itself forever.
        self._stage.bind("<Configure>", self._wrap_about)
        self.panes = [theme.ImagePane(self._stage, " ") for _ in range(4)]
        self._shown = 0

        side = ctk.CTkFrame(self, fg_color=theme.PANEL, corner_radius=8, border_width=1, border_color=theme.LINE)
        side.grid(row=0, column=1, rowspan=3, sticky="ns")
        buttons = ctk.CTkFrame(side, fg_color="transparent")
        buttons.pack(side="bottom", fill="x", padx=20, pady=16)
        self.save = theme.button(buttons, "Save", self._save, True)
        self.undo = theme.button(buttons, "Undo changes", self._undo)
        self.save.pack(side="left", fill="x", expand=True, padx=(0, 8))
        self.undo.pack(side="left", fill="x", expand=True)
        self.message = theme.label(side, "", color=theme.MUTED, wrap=300)
        self.message.pack(side="bottom", fill="x", padx=20, pady=(8, 0))
        body = ctk.CTkScrollableFrame(side, width=300, fg_color="transparent", scrollbar_button_color=theme.LINE,
                                      scrollbar_button_hover_color=theme.FAINT)
        body.pack(fill="both", expand=True, padx=(12, 4), pady=(12, 0))

        self.readout = ctk.CTkFrame(body, fg_color=theme.BG, corner_radius=6)
        self.readout.pack(fill="x", padx=(8, 8), pady=(4, 12))
        self._rows = []
        for _ in range(3):
            row = ctk.CTkFrame(self.readout, fg_color="transparent")
            name, value = theme.label(row, "", color=theme.MUTED), theme.label(row, "", bold=True)
            name.pack(side="left")
            value.pack(side="right")
            self._rows.append((row, name, value))
        self._numbers: Optional[list[tuple[str, str]]] = None
        self._panels = {name: ctk.CTkFrame(body, fg_color="transparent") for name in STEPS}

        self._build_markers(self._panels["Markers"], on_reconnect, on_lock)
        self._build_top_view(self._panels["Top view"], on_locate)
        self._build_walls(self._panels["Walls"])
        self._build_ball(self._panels["Ball"])
        self._remember()
        self.refresh()
        self.steps.set(STEPS[0])
        self.select(STEPS[0])

    def _wrap_about(self, event) -> None:
        width = max(200, int(event.width / self._get_widget_scaling()) - 8)
        if self.about.cget("wraplength") != width:
            self.about.configure(wraplength=width)

    # Settings panels

    def _heading(self, parent, text: str) -> None:
        theme.label(parent, text, 14, True).pack(fill="x", pady=(12, 4))

    def _number(self, parent, target, field: str, name: str, low: float, high: float, step: float = 1,
                unit: str = "", digits: int = 0) -> None:
        def changed(value: float) -> None:
            setattr(target, field, int(value) if step == int(step) else value)
            self._changed()

        setting = theme.Setting(parent, name, low, high, step, changed, unit, digits)
        setting.pack(fill="x", pady=(4, 6))
        self._refreshers.append(lambda: setting.set(getattr(target, field)))

    def _colour(self, parent, hsv: HSVRangeConfig) -> None:
        self._heading(parent, "Colour range (HSV)")
        bar = theme.HueBar(parent)
        bar.pack(fill="x", pady=(2, 6))
        self._refreshers.append(lambda: bar.set(hsv.h_low, hsv.h_high))
        for field, name, top in (("h_low", "Hue from", 179), ("h_high", "Hue to", 179), ("s_low", "Saturation from", 255),
                                 ("s_high", "Saturation to", 255), ("v_low", "Brightness from", 255),
                                 ("v_high", "Brightness to", 255)):
            self._number(parent, hsv, field, name, 0, top)

    def _build_markers(self, parent, on_reconnect, on_lock) -> None:
        self._colour(parent, self.cfg.marker_hsv)
        self._heading(parent, "Region size")
        self._number(parent, self.cfg.marker_hsv, "min_area_px", "Smallest marker", 0, 1000, 10, " px")
        self._heading(parent, "Camera")

        def pick(name: str) -> None:
            self.cfg.camera.source = SOURCES[name]
            on_reconnect()

        source = theme.segmented(parent, list(SOURCES), pick)
        source.pack(fill="x", pady=(2, 8))
        self._refreshers.append(lambda: source.set(
            next((k for k, v in SOURCES.items() if v == self.cfg.camera.source), "iPhone (USB)")))
        self.lock = theme.switch(parent, "Lock exposure and focus", lambda: on_lock(bool(self.lock.get())))
        self.lock.pack(fill="x", pady=(2, 10))
        theme.button(parent, "Reconnect camera", on_reconnect).pack(fill="x", pady=(0, 8))

    def _build_top_view(self, parent, on_locate) -> None:
        self._heading(parent, "Homography")
        track = theme.switch(parent, "Follow the board while it tilts", lambda: (
            setattr(self.cfg.board, "dynamic_homography", bool(track.get())), self._changed()))
        track.pack(fill="x", pady=(2, 10))
        self._refreshers.append(lambda: track.select() if self.cfg.board.dynamic_homography else track.deselect())
        theme.button(parent, "Locate board again", on_locate).pack(fill="x", pady=(0, 8))

    def _build_walls(self, parent) -> None:
        maze = self.cfg.maze
        self._heading(parent, "Threshold method")
        method = theme.segmented(parent, list(METHODS), lambda name: self._method(METHODS[name]))
        method.pack(fill="x", pady=(2, 4))
        self.method_note = theme.label(parent, "", color=theme.MUTED, wrap=280)
        self.method_note.pack(fill="x", pady=(2, 6))
        holder = ctk.CTkFrame(parent, fg_color="transparent")
        holder.pack(fill="x")
        self._method_panels = {name: ctk.CTkFrame(holder, height=1, fg_color="transparent") for name in METHODS.values()}
        self._number(self._method_panels["adaptive"], maze, "adaptive_c", "C, darker than the local mean by", 1, 50)
        self._number(self._method_panels["adaptive"], maze, "adaptive_block_size", "Neighbourhood", 3, 101, 2, " px")
        self._number(self._method_panels["manual_thresh"], maze, "manual_gray_thresh", "Threshold", 20, 220)
        self._colour(self._method_panels["hsv"], maze.wall_hsv)
        self._refreshers.append(lambda: (method.set(next(k for k, v in METHODS.items() if v == maze.wall_mode)),
                                         self._show_method()))
        self._heading(parent, "Clean-up")
        self._number(parent, maze, "morph_close_px", "Closing size", 3, 15, 2, " px")
        self._heading(parent, "Space for the ball")
        self._number(parent, maze, "ball_radius_mm", "Ball radius", 5, 15, 0.05, " mm", 2)
        self._number(parent, maze, "safety_margin_mm", "Extra margin", 0, 5, 0.25, " mm", 2)

    def _build_ball(self, parent) -> None:
        ball = self.cfg.ball_hsv
        self._colour(parent, ball)
        self._heading(parent, "Shape")
        self._number(parent, ball, "min_area_px", "Smallest area", 0, 3000, 10, " px")
        self._number(parent, ball, "max_area_px", "Largest area", 500, 15000, 100, " px")
        self._number(parent, ball, "min_circularity", "Lowest circularity", 0, 1, 0.05, "", 2)

    def _method(self, mode: str) -> None:
        self.cfg.maze.wall_mode = mode
        self._show_method()
        self._changed()

    def _show_method(self) -> None:
        for name, panel in self._method_panels.items():
            if name == self.cfg.maze.wall_mode:
                panel.pack(fill="x")
            else:
                panel.pack_forget()
        self.method_note.configure(text=METHOD_NOTES[self.cfg.maze.wall_mode])

    # Saving and undoing

    def _sections(self) -> tuple:
        cfg = self.cfg
        return cfg.marker_hsv, cfg.ball_hsv, cfg.maze.wall_hsv, cfg.maze, cfg.board

    def _snapshot(self) -> list[dict]:
        values = [dict(vars(section)) for section in self._sections()]
        values[3].pop("wall_hsv")  # saved on its own: the widgets keep a reference to it
        values[4] = {"dynamic_homography": self.cfg.board.dynamic_homography}
        return copy.deepcopy(values)

    def _remember(self) -> None:
        self._saved = self._snapshot()
        self._show_dirty()

    def _show_dirty(self) -> None:
        state = "normal" if self._snapshot() != self._saved else "disabled"
        for widget in (self.save, self.undo):
            if widget.cget("state") != state:
                widget.configure(state=state)
        theme.set_primary(self.save, state == "normal")

    def _changed(self) -> None:
        for refresh in self._refreshers:
            refresh()
        self._show_dirty()
        self.say("")
        self._on_change()

    def _save(self) -> None:
        self._on_save()
        self._remember()

    def _undo(self) -> None:
        for section, values in zip(self._sections(), self._saved):
            vars(section).update(copy.deepcopy(values))
        self._changed()

    def refresh(self) -> None:
        """Show the values in the configuration."""
        for refresh in self._refreshers:
            refresh()

    # Images

    @property
    def step(self) -> str:
        return self._step

    def select(self, step: str) -> None:
        self._step = step
        self.about.configure(text=ABOUT[step])
        for name, panel in self._panels.items():
            if name == step:
                panel.pack(fill="x", padx=8)
            else:
                panel.pack_forget()

    def _arrange(self, count: int) -> None:
        if count == self._shown:
            return
        self._shown = count
        for i, pane in enumerate(self.panes):
            if i < count:
                pane.grid(row=i // 2, column=i % 2, sticky="nsew", padx=(0 if i % 2 == 0 else 6, 6 if count > 1 and i % 2 == 0 else 0),
                          pady=(0 if i < 2 else 6, 6 if count > 2 and i < 2 else 0))
            else:
                pane.grid_remove()
        self._stage.columnconfigure(0, weight=1, uniform="pane")
        self._stage.columnconfigure(1, weight=1 if count > 1 else 0, uniform="pane" if count > 1 else "")
        self._stage.rowconfigure(0, weight=1, uniform="row")
        self._stage.rowconfigure(1, weight=1 if count > 2 else 0, uniform="row" if count > 2 else "")

    def say(self, text: str) -> None:
        self.message.configure(text=text)

    def show(self, frame: Optional[np.ndarray], waiting: str = "") -> None:
        """Run the selected step on this frame and draw its images."""
        if frame is None:
            images, numbers = [("Camera", waiting)], []
        else:
            images, numbers = views(self._step, self.vision, frame)
        self._arrange(len(images))
        for pane, (title, image) in zip(self.panes, images):
            pane.set_title(title)
            if isinstance(image, str):
                pane.say(image)
            else:
                pane.show(image)
        if numbers != self._numbers:
            self._numbers = numbers
            for i, (row, name, value) in enumerate(self._rows):
                if i < len(numbers):
                    name.configure(text=numbers[i][0])
                    value.configure(text=numbers[i][1])
                    row.pack(fill="x", padx=12, pady=(6 if i == 0 else 0, 6 if i == len(numbers) - 1 else 0))
                else:
                    row.pack_forget()
