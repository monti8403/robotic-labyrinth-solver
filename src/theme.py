"""Look of Labyrinth Studio: colours, fonts and the few widgets shared by its screens."""

from __future__ import annotations

import tkinter as tk
from typing import Callable, Optional

import customtkinter as ctk
import cv2
import numpy as np
from PIL import Image, ImageTk, ImageWin

from .ui_tk import compute_letterbox, map_canvas_to_image_xy

BG = "#141619"
PANEL = "#1D2024"
LINE = "#31363D"
RAISED = "#434A54"
TEXT = "#E6E8EB"
MUTED = "#9EA6B1"
FAINT = "#646D79"
ACCENT = "#2F74B8"
ACCENT_DARK = "#26609A"
STOP = "#BF3529"
STOP_DARK = "#982A20"
BUSY = "#74B4F0"
OK = "#53BE8A"
WARN = "#E3A54A"
ERROR = "#F2857B"
TONES = {"idle": TEXT, "busy": BUSY, "ok": OK, "warn": WARN, "error": ERROR}
BACKGROUND = ImageWin.Dib(Image.new("RGB", (8, 8), PANEL))


def font(size: int = 13, bold: bool = False) -> ctk.CTkFont:
    return ctk.CTkFont("Segoe UI", size, "bold" if bold else "normal")


def label(parent: tk.Misc, text: str = "", size: int = 13, bold: bool = False, color: str = TEXT, wrap: int = 0,
          **options) -> ctk.CTkLabel:
    return ctk.CTkLabel(parent, text=text, font=font(size, bold), text_color=color, anchor="w", justify="left",
                        wraplength=wrap, height=options.pop("height", 20), **options)


def button(parent: tk.Misc, text: str, command: Callable[[], None], primary: bool = False,
           height: int = 38, **options) -> ctk.CTkButton:
    """Filled when `primary`, outlined otherwise. Never takes the focus, so SPACE always means STOP."""
    look = (dict(fg_color=ACCENT, hover_color=ACCENT_DARK, text_color="white", border_width=0) if primary else
            dict(fg_color=PANEL, hover_color=LINE, text_color=TEXT, border_width=1, border_color=LINE))
    return ctk.CTkButton(parent, text=text, command=command, font=font(13, primary), corner_radius=6, height=height,
                         text_color_disabled=FAINT, **{**look, **options})


def set_primary(widget: ctk.CTkButton, primary: bool) -> None:
    if primary:
        widget.configure(fg_color=ACCENT, hover_color=ACCENT_DARK, text_color="white", border_width=0)
    else:
        widget.configure(fg_color=PANEL, hover_color=LINE, text_color=TEXT, border_width=1, border_color=LINE)


def segmented(parent: tk.Misc, values: list[str], command: Callable[[str], None], **options) -> ctk.CTkSegmentedButton:
    return ctk.CTkSegmentedButton(
        parent, values=values, command=command, font=font(13), corner_radius=6, fg_color=LINE,
        selected_color=RAISED, selected_hover_color=RAISED, unselected_color=LINE, unselected_hover_color=LINE,
        text_color=TEXT, **options,
    )


def switch(parent: tk.Misc, text: str, command: Callable[[], None]) -> ctk.CTkSwitch:
    return ctk.CTkSwitch(parent, text=text, command=command, font=font(), text_color=TEXT, fg_color=FAINT,
                         progress_color=ACCENT, button_color=TEXT, button_hover_color=TEXT)


def rule(parent: tk.Misc) -> ctk.CTkFrame:
    return ctk.CTkFrame(parent, height=1, fg_color=LINE, corner_radius=0)


class Setting(ctk.CTkFrame):
    """Name, value and slider for one number."""

    def __init__(self, parent: tk.Misc, name: str, low: float, high: float, step: float,
                 on_change: Callable[[float], None], unit: str = "", digits: int = 0) -> None:
        super().__init__(parent, fg_color="transparent")
        self.low, self.step, self.unit, self.digits, self._on_change = low, step, unit, digits, on_change
        self.columnconfigure(0, weight=1)
        label(self, name, color=MUTED).grid(row=0, column=0, sticky="w")
        self._value = label(self, "")
        self._value.grid(row=0, column=1, sticky="e")
        self.slider = ctk.CTkSlider(
            self, from_=low, to=high, number_of_steps=round((high - low) / step), command=self._moved, height=16,
            fg_color=LINE, progress_color=ACCENT, button_color=ACCENT, button_hover_color=ACCENT_DARK,
        )
        self.slider.grid(row=1, column=0, columnspan=2, sticky="ew")
        # The wheel scrolls the panel; it must never change a value by accident.
        for event in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.slider._canvas.unbind(event)

    def _snap(self, value: float) -> float:
        return round(self.low + round((value - self.low) / self.step) * self.step, 4)

    def _show(self, value: float) -> None:
        self._value.configure(text=f"{value:.{self.digits}f}{self.unit}")

    def _moved(self, value: float) -> None:
        value = self._snap(value)
        self._show(value)
        self._on_change(value)

    def set(self, value: float) -> None:
        """Show a value without calling back."""
        self.slider.set(value)
        self._show(value)


class HueBar(tk.Canvas):
    """The hue circle unrolled, with the accepted interval in full colour."""

    def __init__(self, parent: tk.Misc) -> None:
        super().__init__(parent, height=16, bg=PANEL, highlightthickness=0)
        self._range = (0, 179)
        self._photo: Optional[ImageTk.PhotoImage] = None
        self.bind("<Configure>", lambda _e: self._draw())

    def set(self, low: int, high: int) -> None:
        if (low, high) != self._range:
            self._range = (low, high)
            self._draw()

    def _draw(self) -> None:
        width, height = max(1, self.winfo_width()), max(1, self.winfo_height())
        hue = np.arange(180)
        low, high = self._range
        inside = (hue >= low) & (hue <= high) if low <= high else (hue >= low) | (hue <= high)
        hsv = np.stack([hue, np.where(inside, 230, 90), np.where(inside, 235, 70)], axis=1).astype(np.uint8)[None]
        rgb = cv2.resize(cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB), (width, height), interpolation=cv2.INTER_NEAREST)
        self._photo = ImageTk.PhotoImage(Image.fromarray(rgb))
        self.delete("all")
        self.create_image(0, 0, anchor="nw", image=self._photo)


class ImagePane(ctk.CTkFrame):
    """A titled image that keeps its proportions and reports clicks in image pixels."""

    def __init__(self, parent: tk.Misc, title: str = "", on_click: Optional[Callable[[int, int], None]] = None) -> None:
        super().__init__(parent, fg_color=PANEL, corner_radius=8, border_width=1, border_color=LINE)
        self._title = label(self, title, bold=True)
        if title:
            self._title.pack(fill="x", padx=14, pady=(10, 6))
        # No background: only _redraw paints here, so Tk never wipes the image.
        self.canvas = tk.Frame(self, bg="", width=200, height=200)
        self.canvas.pack(fill="both", expand=True, padx=12, pady=(0 if title else 12, 12))
        self._note = tk.Label(self.canvas, bg=PANEL, fg=MUTED, font=("Segoe UI", 12), justify="center")
        self._note.place(relwidth=1, relheight=1)
        self._image: Optional[np.ndarray] = None
        self._on_click = on_click
        self.canvas.bind("<Configure>", lambda e: self._note.configure(wraplength=max(80, e.width - 40)))
        self.canvas.bind("<Expose>", lambda _e: self._redraw())
        if on_click is not None:
            self.canvas.configure(cursor="crosshair")
            self.canvas.bind("<Button-1>", self._clicked)

    def set_title(self, title: str) -> None:
        if self._title.cget("text") != title:
            self._title.configure(text=title)

    def show(self, image: np.ndarray) -> None:
        """BGR or single-channel image."""
        if self._image is None:
            self._note.place_forget()
        self._image = image
        self._redraw()

    def say(self, message: str) -> None:
        """Replace the image with a short message."""
        if self._image is not None:
            self._image = None
            self._note.place(relwidth=1, relheight=1)
        if self._note.cget("text") != message:
            self._note.configure(text=message)

    def _redraw(self) -> None:
        """Windows scales and paints the image: a Tk photo takes 30 ms at full screen, this takes 2 ms."""
        if self._image is None or not self.canvas.winfo_viewable():
            return
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        ih, iw = self._image.shape[:2]
        dw, dh, ox, oy, scale = compute_letterbox(width, height, iw, ih)
        window = ImageWin.HWND(self.canvas.winfo_id())
        for box in ((0, 0, ox, height), (ox + dw, 0, width, height), (ox, 0, ox + dw, oy), (ox, oy + dh, ox + dw, height)):
            if box[0] < box[2] and box[1] < box[3]:
                BACKGROUND.draw(window, box)
        image = self._image
        if scale < 1:  # Windows drops pixels when it shrinks an image and leaves dark specks
            image = cv2.resize(image, (dw, dh), interpolation=cv2.INTER_AREA)
        code = cv2.COLOR_GRAY2RGB if image.ndim == 2 else cv2.COLOR_BGR2RGB
        ImageWin.Dib(Image.fromarray(cv2.cvtColor(image, code))).draw(window, (ox, oy, ox + dw, oy + dh))

    def _clicked(self, event: tk.Event) -> None:
        if self._image is None or self._on_click is None:
            return
        ih, iw = self._image.shape[:2]
        point = map_canvas_to_image_xy(event.x, event.y, self.canvas.winfo_width(), self.canvas.winfo_height(), iw, ih)
        if point is not None:
            self._on_click(*point)
