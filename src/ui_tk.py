"""Shared dark-theme, resizable Tkinter + Pillow UI components for vision & control tools.

Provides aspect-preserving letterboxed video panes with accurate click-to-image mapping,
draggable PanedWindow splitters, scrollable control/telemetry sidebars, and legends.
No Tk root is instantiated at import time so headless unit tests remain clean.
"""

from __future__ import annotations

import tkinter as tk
from typing import Callable, Dict, Optional, Sequence, Tuple

import cv2
import numpy as np
from PIL import Image, ImageTk

THEME: Dict[str, str] = {
    "bg": "#141820",
    "panel": "#1C222D",
    "card": "#232B38",
    "card_hover": "#2B3545",
    "border": "#323D4F",
    "fg": "#E8EEF6",
    "muted": "#9AA8BE",
    "accent": "#38BDF8",
    "green": "#22C55E",
    "green_dark": "#15803D",
    "amber": "#F59E0B",
    "amber_dark": "#B45309",
    "red": "#EF4444",
    "red_dark": "#B91C1C",
    "magenta": "#E879F9",
}

FONT_UI = ("Segoe UI", 9)
FONT_UI_BOLD = ("Segoe UI", 9, "bold")
FONT_TITLE = ("Segoe UI", 10, "bold")
FONT_MONO = ("Consolas", 9)
FONT_MONO_BOLD = ("Consolas", 10, "bold")


def compute_letterbox(
    canvas_w: int,
    canvas_h: int,
    img_w: int,
    img_h: int,
) -> Tuple[int, int, int, int, float]:
    """Compute aspect-preserving fit rectangle inside a canvas.

    Returns (draw_w, draw_h, off_x, off_y, scale).
    """
    if canvas_w <= 0 or canvas_h <= 0 or img_w <= 0 or img_h <= 0:
        return (1, 1, 0, 0, 1.0)
    scale = min(float(canvas_w) / float(img_w), float(canvas_h) / float(img_h))
    draw_w = max(1, int(round(img_w * scale)))
    draw_h = max(1, int(round(img_h * scale)))
    off_x = max(0, (canvas_w - draw_w) // 2)
    off_y = max(0, (canvas_h - draw_h) // 2)
    return (draw_w, draw_h, off_x, off_y, scale)


def map_canvas_to_image_xy(
    cx: int,
    cy: int,
    canvas_w: int,
    canvas_h: int,
    img_w: int,
    img_h: int,
) -> Optional[Tuple[int, int]]:
    """Map a click (cx, cy) on a letterboxed canvas back to original image pixels (ix, iy)."""
    draw_w, draw_h, off_x, off_y, _ = compute_letterbox(canvas_w, canvas_h, img_w, img_h)
    if cx < off_x or cy < off_y or cx >= off_x + draw_w or cy >= off_y + draw_h:
        return None
    ix = int(((cx - off_x) / float(draw_w)) * img_w)
    iy = int(((cy - off_y) / float(draw_h)) * img_h)
    ix = max(0, min(img_w - 1, ix))
    iy = max(0, min(img_h - 1, iy))
    return (ix, iy)


def configure_root(
    root: tk.Tk,
    title: str,
    geometry: str = "1360x820",
    min_size: Tuple[int, int] = (900, 560),
) -> None:
    """Configure dark root window geometry and minimum size."""
    root.title(title)
    root.geometry(geometry)
    root.minsize(min_size[0], min_size[1])
    root.configure(bg=THEME["bg"])


def make_paned(parent: tk.Misc, orient: str = tk.HORIZONTAL) -> tk.PanedWindow:
    """Create a dark draggable splitter container."""
    return tk.PanedWindow(
        parent,
        orient=orient,
        bg=THEME["border"],
        sashwidth=6,
        sashrelief="flat",
        bd=0,
        opaqueresize=True,
    )


class VideoPane(tk.Frame):
    """Aspect-preserving, resizable OpenCV BGR video canvas with header & click callback."""

    def __init__(
        self,
        parent: tk.Misc,
        title: str,
        subtitle: str = "",
        on_click: Optional[Callable[[int, int], None]] = None,
    ) -> None:
        super().__init__(parent, bg=THEME["panel"], highlightbackground=THEME["border"], highlightthickness=1)
        self._on_click = on_click
        self._canvas_w = 320
        self._canvas_h = 240
        self._img_w = 0
        self._img_h = 0
        self._photo: Optional[ImageTk.PhotoImage] = None
        self._item_id: Optional[int] = None

        hdr = tk.Frame(self, bg=THEME["card"], height=26)
        hdr.pack(fill=tk.X, side=tk.TOP)
        hdr.pack_propagate(False)
        tk.Label(
            hdr,
            text=title,
            bg=THEME["card"],
            fg=THEME["fg"],
            font=FONT_UI_BOLD,
            padx=8,
        ).pack(side=tk.LEFT)
        self._sub_lbl = tk.Label(
            hdr,
            text=subtitle,
            bg=THEME["card"],
            fg=THEME["muted"],
            font=FONT_MONO,
            padx=8,
        )
        self._sub_lbl.pack(side=tk.RIGHT)

        self.canvas = tk.Canvas(self, bg=THEME["bg"], highlightthickness=0, cursor="crosshair" if on_click else "arrow")
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", self._on_resize)
        if on_click is not None:
            self.canvas.bind("<Button-1>", self._handle_click)

    def set_subtitle(self, text: str) -> None:
        self._sub_lbl.configure(text=text)

    def _on_resize(self, event: tk.Event) -> None:  # type: ignore[type-arg]
        self._canvas_w = max(1, int(event.width))
        self._canvas_h = max(1, int(event.height))

    def _handle_click(self, event: tk.Event) -> None:  # type: ignore[type-arg]
        if self._on_click is None or self._img_w <= 0 or self._img_h <= 0:
            return
        pt = map_canvas_to_image_xy(
            int(event.x),
            int(event.y),
            self._canvas_w,
            self._canvas_h,
            self._img_w,
            self._img_h,
        )
        if pt is not None:
            self._on_click(pt[0], pt[1])

    def update_frame(self, bgr: np.ndarray) -> None:
        if bgr is None or bgr.size == 0:
            return
        ih, iw = bgr.shape[:2]
        self._img_w, self._img_h = iw, ih
        draw_w, draw_h, off_x, off_y, _ = compute_letterbox(self._canvas_w, self._canvas_h, iw, ih)
        interp = cv2.INTER_AREA if draw_w < iw else cv2.INTER_LINEAR
        resized = cv2.resize(bgr, (draw_w, draw_h), interpolation=interp)
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        self._photo = ImageTk.PhotoImage(image=Image.fromarray(rgb))
        if self._item_id is None:
            self._item_id = self.canvas.create_image(off_x, off_y, anchor=tk.NW, image=self._photo)
        else:
            self.canvas.coords(self._item_id, off_x, off_y)
            self.canvas.itemconfigure(self._item_id, image=self._photo)


class ScrollableSidePanel(tk.Frame):
    """Dark scrollable vertical sidebar so controls & legends never clip on smaller windows."""

    def __init__(self, parent: tk.Misc, width: int = 380) -> None:
        super().__init__(parent, bg=THEME["panel"], width=width)
        self._canvas = tk.Canvas(self, bg=THEME["panel"], highlightthickness=0, width=width)
        self._scroll = tk.Scrollbar(self, orient=tk.VERTICAL, command=self._canvas.yview)
        self._canvas.configure(yscrollcommand=self._scroll.set)

        self._scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self._canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.body = tk.Frame(self._canvas, bg=THEME["panel"])
        self._win_id = self._canvas.create_window((0, 0), window=self.body, anchor=tk.NW)

        self.body.bind("<Configure>", lambda _e: self._canvas.configure(scrollregion=self._canvas.bbox("all")))
        self._canvas.bind("<Configure>", lambda e: self._canvas.itemconfigure(self._win_id, width=e.width))
        self._canvas.bind("<Enter>", lambda _e: self._canvas.bind_all("<MouseWheel>", self._on_wheel))
        self._canvas.bind("<Leave>", lambda _e: self._canvas.unbind_all("<MouseWheel>"))

    def _on_wheel(self, event: tk.Event) -> None:  # type: ignore[type-arg]
        delta = int(-1 * (event.delta / 120)) if event.delta else 0
        if delta:
            self._canvas.yview_scroll(delta, "units")


class Card(tk.Frame):
    """Dark rounded-style section card with uppercase accent title."""

    def __init__(self, parent: tk.Misc, title: str) -> None:
        super().__init__(
            parent,
            bg=THEME["card"],
            highlightbackground=THEME["border"],
            highlightthickness=1,
            padx=10,
            pady=8,
        )
        self.pack(fill=tk.X, padx=8, pady=(6, 2))
        tk.Label(
            self,
            text=title.upper(),
            bg=THEME["card"],
            fg=THEME["accent"],
            font=("Segoe UI", 8, "bold"),
            anchor=tk.W,
        ).pack(fill=tk.X, pady=(0, 6))
        self.body = tk.Frame(self, bg=THEME["card"])
        self.body.pack(fill=tk.X)


def make_button(
    parent: tk.Misc,
    text: str,
    command: Callable[[], None],
    bg: Optional[str] = None,
    fg: Optional[str] = None,
    font: Tuple[str, ...] = FONT_UI_BOLD,
) -> tk.Button:
    """Create a flat button with takefocus=0 so SPACE never triggers a focused button."""
    base_bg = bg or THEME["card_hover"]
    base_fg = fg or THEME["fg"]
    btn = tk.Button(
        parent,
        text=text,
        command=command,
        bg=base_bg,
        fg=base_fg,
        activebackground=THEME["border"],
        activeforeground=THEME["fg"],
        relief=tk.FLAT,
        bd=0,
        padx=8,
        pady=5,
        font=font,
        cursor="hand2",
        takefocus=0,
    )
    return btn


def make_checkbutton(
    parent: tk.Misc,
    text: str,
    variable: tk.BooleanVar,
    command: Optional[Callable[[], None]] = None,
) -> tk.Checkbutton:
    """Create a dark-styled Checkbutton with takefocus=0."""
    return tk.Checkbutton(
        parent,
        text=text,
        variable=variable,
        command=command,
        bg=THEME["card"],
        fg=THEME["fg"],
        selectcolor=THEME["panel"],
        activebackground=THEME["card"],
        activeforeground=THEME["fg"],
        font=FONT_UI,
        anchor=tk.W,
        takefocus=0,
    )


class StatusBanner(tk.Frame):
    """Prominent status pill showing operational state and active warnings."""

    _TONES = {
        "muted": ("#273142", THEME["muted"]),
        "green": (THEME["green_dark"], "#ECFDF5"),
        "amber": (THEME["amber_dark"], "#FFFBEB"),
        "red": (THEME["red_dark"], "#FEF2F2"),
        "accent": ("#0369A1", "#F0F9FF"),
    }

    def __init__(self, parent: tk.Misc, initial: str = "INITIALIZING") -> None:
        super().__init__(parent, bg=THEME["panel"])
        self.pack(fill=tk.X, padx=8, pady=(8, 2))
        self._lbl = tk.Label(
            self,
            text=initial,
            bg=self._TONES["muted"][0],
            fg=self._TONES["muted"][1],
            font=FONT_TITLE,
            pady=7,
            padx=10,
        )
        self._lbl.pack(fill=tk.X)

    def set(self, text: str, tone: str = "muted") -> None:
        bg_c, fg_c = self._TONES.get(tone, self._TONES["muted"])
        self._lbl.configure(text=text, bg=bg_c, fg=fg_c)


class TelemetryGrid(tk.Frame):
    """Two-column monospace telemetry table."""

    def __init__(self, parent: tk.Misc, keys: Sequence[str]) -> None:
        super().__init__(parent, bg=THEME["card"])
        self.pack(fill=tk.X)
        self._vars: Dict[str, tk.StringVar] = {}
        self.columnconfigure(0, weight=1)
        self.columnconfigure(1, weight=1)
        for idx, k in enumerate(keys):
            tk.Label(
                self,
                text=k,
                bg=THEME["card"],
                fg=THEME["muted"],
                font=FONT_UI,
                anchor=tk.W,
            ).grid(row=idx, column=0, sticky=tk.W, pady=1)
            var = tk.StringVar(value="--")
            self._vars[k] = var
            tk.Label(
                self,
                textvariable=var,
                bg=THEME["card"],
                fg=THEME["fg"],
                font=FONT_MONO_BOLD,
                anchor=tk.E,
            ).grid(row=idx, column=1, sticky=tk.E, pady=1)

    def set(self, key: str, value: str) -> None:
        if key in self._vars:
            self._vars[key].set(value)


class LegendCard(Card):
    """Always-visible English color overlay & keyboard shortcut legend card."""

    def __init__(
        self,
        parent: tk.Misc,
        color_items: Sequence[Tuple[str, str]],
        shortcut_items: Sequence[Tuple[str, str]],
    ) -> None:
        super().__init__(parent, "Legend & Shortcuts")
        for color_hex, desc in color_items:
            row = tk.Frame(self.body, bg=THEME["card"])
            row.pack(fill=tk.X, pady=1)
            tk.Label(
                row,
                text="  ",
                bg=color_hex,
                width=2,
                highlightbackground=THEME["border"],
                highlightthickness=1,
            ).pack(side=tk.LEFT, padx=(0, 7))
            tk.Label(row, text=desc, bg=THEME["card"], fg=THEME["fg"], font=FONT_UI, anchor=tk.W).pack(
                side=tk.LEFT, fill=tk.X, expand=True
            )

        if color_items and shortcut_items:
            tk.Frame(self.body, bg=THEME["border"], height=1).pack(fill=tk.X, pady=6)

        grid = tk.Frame(self.body, bg=THEME["card"])
        grid.pack(fill=tk.X)
        grid.columnconfigure(1, weight=1)
        for idx, (key_txt, action_txt) in enumerate(shortcut_items):
            tk.Label(
                grid,
                text=key_txt,
                bg=THEME["panel"],
                fg=THEME["accent"],
                font=FONT_MONO_BOLD,
                padx=5,
                pady=1,
            ).grid(row=idx, column=0, sticky=tk.W, pady=1, padx=(0, 8))
            tk.Label(
                grid,
                text=action_txt,
                bg=THEME["card"],
                fg=THEME["muted"],
                font=FONT_UI,
                anchor=tk.W,
            ).grid(row=idx, column=1, sticky=tk.W, pady=1)
