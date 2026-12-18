"""Shared dark-theme, resizable Tkinter + Pillow UI components for vision & control tools.

Provides aspect-preserving letterboxed video panes with accurate click-to-image mapping,
draggable PanedWindow splitters, scrollable control/telemetry sidebars, and legends.
No Tk root is instantiated at import time so headless unit tests remain clean.
"""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
import tkinter as tk
from tkinter import ttk
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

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


@dataclass(frozen=True)
class CapturedFrame:
    """Latest frame snapshot produced by ThreadedCamera."""

    seq: int
    frame: np.ndarray
    t_start: float
    t_end: float
    capture_time_s: Optional[float] = None

    @property
    def capture_ms(self) -> float:
        return (self.t_end - self.t_start) * 1000.0

    @property
    def optical_ms(self) -> float:
        return -1.0 if self.capture_time_s is None else (self.t_end - self.capture_time_s) * 1000.0


class ThreadedCamera:
    """Background daemon frame reader so cap.read() never stalls the Tkinter main thread."""

    def __init__(self, cap: Any) -> None:
        self._cap = cap
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._seq = 0
        self._latest: Optional[CapturedFrame] = None
        self._released = False
        self._thread = threading.Thread(target=self._reader_loop, name="ThreadedCamera", daemon=True)
        self._thread.start()

    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            t0 = time.perf_counter()
            ok, frame = self._cap.read()
            t1 = time.perf_counter()
            if ok and frame is not None:
                with self._lock:
                    self._seq += 1
                    self._latest = CapturedFrame(
                        seq=self._seq, frame=frame, t_start=t0, t_end=t1,
                        capture_time_s=getattr(self._cap, "capture_time_s", None),
                    )
            else:
                time.sleep(0.005)

    def get_latest(self, last_seq: int = -1) -> Optional[CapturedFrame]:
        """Return the latest frame if newer than last_seq, else None (non-blocking)."""
        with self._lock:
            if self._latest is None or self._latest.seq == last_seq:
                return None
            return self._latest

    def stop_and_release(self, join_timeout: float = 1.5) -> None:
        """Stop reader thread and release the underlying VideoCapture cleanly (idempotent)."""
        if self._released:
            return
        self._released = True
        self._stop_event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=join_timeout)
        try:
            self._cap.release()
        except Exception:
            pass


def configure_root(
    root: tk.Tk,
    title: str,
    geometry: str = "1360x820",
    min_size: Tuple[int, int] = (900, 560),
    defer_show: bool = False,
) -> None:
    """Configure dark root window geometry and minimum size."""
    if defer_show:
        root.withdraw()
    root.title(title)
    root.geometry(geometry)
    root.minsize(min_size[0], min_size[1])
    root.configure(bg=THEME["bg"])


def present_window(root: tk.Tk) -> None:
    """Realize layout before mapping the window so all widgets appear together atomically."""
    root.update_idletasks()
    root.deiconify()
    root.lift()
    root.focus_force()


def configure_notebook_style(root: tk.Tk) -> ttk.Style:
    """Apply dark-theme styling to ttk.Notebook tabs matching THEME."""
    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except tk.TclError:
        pass
    style.configure(
        "Dark.TNotebook",
        background=THEME["bg"],
        borderwidth=0,
        tabmargins=(6, 4, 6, 0),
    )
    style.configure(
        "Dark.TNotebook.Tab",
        background=THEME["panel"],
        foreground=THEME["muted"],
        padding=(16, 7),
        font=FONT_UI_BOLD,
        borderwidth=0,
    )
    style.map(
        "Dark.TNotebook.Tab",
        background=[("selected", THEME["card"]), ("active", THEME["card_hover"])],
        foreground=[("selected", THEME["accent"]), ("active", THEME["fg"])],
    )
    return style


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
        on_right_click: Optional[Callable[[int, int], None]] = None,
    ) -> None:
        super().__init__(parent, bg=THEME["panel"], highlightbackground=THEME["border"], highlightthickness=1)
        self._on_click = on_click
        self._canvas_w = 320
        self._canvas_h = 240
        self._img_w = 0
        self._img_h = 0
        self._photo: Optional[ImageTk.PhotoImage] = None
        self._item_id: Optional[int] = None
        self._last_subtitle: str = subtitle
        self._last_offset: Optional[Tuple[int, int]] = None
        self._last_bgr: Optional[np.ndarray] = None
        self._resize_job: Optional[str] = None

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
        if on_right_click is not None:
            self.canvas.bind("<Button-3>", lambda event: self._handle_click(event, on_right_click))

    def set_subtitle(self, text: str) -> None:
        if text == self._last_subtitle:
            return
        self._last_subtitle = text
        self._sub_lbl.configure(text=text)

    def _on_resize(self, event: tk.Event) -> None:  # type: ignore[type-arg]
        self._canvas_w = max(1, int(event.width))
        self._canvas_h = max(1, int(event.height))
        if self._last_bgr is not None:
            if self._resize_job is not None:
                self.after_cancel(self._resize_job)
            self._resize_job = self.after(25, self._redraw_last)

    def _redraw_last(self) -> None:
        self._resize_job = None
        if self._last_bgr is not None:
            self.update_frame(self._last_bgr)

    def _handle_click(self, event: tk.Event, callback=None) -> None:  # type: ignore[type-arg]
        callback = callback or self._on_click
        if callback is None or self._img_w <= 0 or self._img_h <= 0:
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
            callback(pt[0], pt[1])

    def update_frame(self, bgr: np.ndarray) -> None:
        if bgr is None or bgr.size == 0:
            return
        self._last_bgr = bgr
        ih, iw = bgr.shape[:2]
        self._img_w, self._img_h = iw, ih
        draw_w, draw_h, off_x, off_y, _ = compute_letterbox(self._canvas_w, self._canvas_h, iw, ih)
        if draw_w == iw and draw_h == ih:
            resized = bgr
        else:
            resized = cv2.resize(bgr, (draw_w, draw_h), interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        self._photo = ImageTk.PhotoImage(image=Image.fromarray(rgb))
        if self._item_id is None:
            self._item_id = self.canvas.create_image(off_x, off_y, anchor=tk.NW, image=self._photo)
            self._last_offset = (off_x, off_y)
        else:
            if (off_x, off_y) != self._last_offset:
                self.canvas.coords(self._item_id, off_x, off_y)
                self._last_offset = (off_x, off_y)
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
        self._last_bbox: Optional[Tuple[int, int, int, int]] = None
        self._last_canvas_w: int = 0

        self.body.bind("<Configure>", self._on_body_configure)
        self._canvas.bind("<Configure>", self._on_canvas_configure)
        self.bind("<Enter>", lambda _e: self._canvas.bind_all("<MouseWheel>", self._on_wheel))
        self.bind("<Leave>", lambda _e: self._canvas.unbind_all("<MouseWheel>"))

    def _on_body_configure(self, _event: tk.Event) -> None:  # type: ignore[type-arg]
        bbox = self._canvas.bbox("all")
        if bbox is not None and bbox != self._last_bbox:
            self._last_bbox = bbox
            self._canvas.configure(scrollregion=bbox)

    def _on_canvas_configure(self, event: tk.Event) -> None:  # type: ignore[type-arg]
        w = int(event.width)
        if w != self._last_canvas_w:
            self._last_canvas_w = w
            self._canvas.itemconfigure(self._win_id, width=w)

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
        self._title_txt = title.upper()
        self._title_lbl = tk.Label(
            self,
            text=self._title_txt,
            bg=THEME["card"],
            fg=THEME["accent"],
            font=("Segoe UI", 8, "bold"),
            anchor=tk.W,
        )
        self._title_lbl.pack(fill=tk.X, pady=(0, 6))
        self.body = tk.Frame(self, bg=THEME["card"])
        self.body.pack(fill=tk.X)

    def set_title(self, title: str) -> None:
        up = title.upper()
        if up == self._title_txt:
            return
        self._title_txt = up
        self._title_lbl.configure(text=up)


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
        self._last_state: Tuple[str, str] = (initial, "muted")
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
        state = (text, tone)
        if state == self._last_state:
            return
        self._last_state = state
        bg_c, fg_c = self._TONES.get(tone, self._TONES["muted"])
        self._lbl.configure(text=text, bg=bg_c, fg=fg_c)


class TelemetryGrid(tk.Frame):
    """Two-column monospace telemetry table."""

    def __init__(self, parent: tk.Misc, keys: Sequence[str]) -> None:
        super().__init__(parent, bg=THEME["card"])
        self.pack(fill=tk.X)
        self._vars: Dict[str, tk.StringVar] = {}
        self._last_vals: Dict[str, str] = {}
        self.columnconfigure(0, weight=0)
        self.columnconfigure(1, weight=1)
        for idx, k in enumerate(keys):
            tk.Label(
                self,
                text=k,
                bg=THEME["card"],
                fg=THEME["muted"],
                font=FONT_UI,
                anchor=tk.W,
            ).grid(row=idx, column=0, sticky=tk.W, pady=1, padx=(0, 8))
            var = tk.StringVar(value="--")
            self._vars[k] = var
            self._last_vals[k] = "--"
            tk.Label(
                self,
                textvariable=var,
                bg=THEME["card"],
                fg=THEME["fg"],
                font=FONT_MONO_BOLD,
                anchor=tk.E,
            ).grid(row=idx, column=1, sticky=tk.EW, pady=1)

    def set(self, key: str, value: str) -> None:
        if key not in self._vars or self._last_vals.get(key) == value:
            return
        self._last_vals[key] = value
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
