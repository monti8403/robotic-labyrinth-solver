"""Embedded Vision & Maze Calibration tab for the unified main.py Tkinter studio.

Provides live Raw Webcam (with marker detection count & manual 4-click homography),
Calibration Preview (Markers, Ball HSV, Wall HSV, Maze Otsu/Adaptive/Manual preview),
HSV sliders, and live wall-segmentation & safety-inflation controls sharing the main
ThreadedCamera and VisionPipeline.
"""

from __future__ import annotations

import math
import time
import tkinter as tk
from tkinter import ttk
from typing import Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np

from .config import HSVRangeConfig, SystemConfig
from .ui_tk import (
    FONT_MONO,
    FONT_UI,
    THEME,
    Card,
    LegendCard,
    ScrollableSidePanel,
    StatusBanner,
    TelemetryGrid,
    VideoPane,
    make_button,
    make_checkbutton,
    make_paned,
)
from .vision import VisionPipeline, hsv_mask, order_corners_tl_tr_br_bl

WALL_MODES: Tuple[str, ...] = ("otsu", "adaptive", "manual_thresh", "hsv")
PHONE_FORMATS: Tuple[str, ...] = (
    "1440x1080@60",
    "1920x1440@60",
    "1280x720@60",
    "1920x1080@60",
    "1024x768@60",
    "640x480@60",
)


def count_marker_candidates(mask: np.ndarray, hsv_cfg: HSVRangeConfig) -> int:
    """Count spatially distinct valid marker blobs in a binary marker mask (0..4+)."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates: List[Tuple[float, float, float]] = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if hsv_cfg.min_area_px <= area <= hsv_cfg.max_area_px:
            m = cv2.moments(cnt)
            if m["m00"] > 0:
                candidates.append((area, m["m10"] / m["m00"], m["m01"] / m["m00"]))
    candidates.sort(key=lambda item: item[0], reverse=True)
    distinct: List[Tuple[float, float, float]] = []
    for area, cx, cy in candidates:
        if all(math.hypot(cx - dx, cy - dy) >= 40.0 for _, dx, dy in distinct):
            distinct.append((area, cx, cy))
    return len(distinct)


class CalibrationTab:
    """Self-contained Calibration tab widget mounted inside a ttk.Notebook frame."""

    def __init__(
        self,
        parent: tk.Widget,
        cfg: SystemConfig,
        vision: VisionPipeline,
        on_save: Callable[[], None],
        on_vision_changed: Callable[[], None],
        on_reconnect_cam: Optional[Callable[[], Optional[Tuple[bool, str]]]] = None,
        on_toggle_phone_locks: Optional[Callable[[bool], Tuple[bool, str]]] = None,
    ) -> None:
        self.parent = parent
        self.cfg = cfg
        self.vision = vision
        self.on_save = on_save
        self.on_vision_changed = on_vision_changed
        self.on_reconnect_cam = on_reconnect_cam
        self.on_toggle_phone_locks = on_toggle_phone_locks
        self._phone_locked = False

        self.mode: str = "maze" if vision.H is not None else "marker"
        self.manual_mode: bool = False
        self.manual_pts: List[Tuple[int, int]] = []
        self.latest_frame: Optional[np.ndarray] = None
        self.ui_dirty: bool = True
        self._toast_text: str = ""
        self._toast_tone: str = "accent"
        self._toast_until: float = 0.0
        self._suppress_slider_cb: bool = False

        paned = make_paned(parent, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True)

        self.raw_pane = VideoPane(
            paned,
            "Raw Webcam",
            "Auto markers or Manual 4-Click H",
            on_click=self._on_raw_click,
        )
        self.mask_pane = VideoPane(paned, "Calibration Preview", "Mask / Maze preview")
        self.side = ScrollableSidePanel(paned, width=380)
        paned.add(self.raw_pane, stretch="always", minsize=340)
        paned.add(self.mask_pane, stretch="always", minsize=320)
        paned.add(self.side, stretch="never", minsize=320)

        self.banner = StatusBanner(self.side.body, "CALIBRATION")

        self.tel_card = Card(self.side.body, "Vision Telemetry")
        self.telemetry = TelemetryGrid(
            self.tel_card.body,
            ["FPS", "Markers Found", "Homography", "Wall Mode", "Ball (x, y)", "Ball (A / C)"],
        )

        self._cam_src_buttons: Dict[str, tk.Button] = {}
        self._phone_fmt_var = tk.StringVar(value=cfg.camera.phone_format)
        self._phone_lock_btn: Optional[tk.Button] = None
        if on_reconnect_cam is not None:
            cam_card = Card(self.side.body, "Camera Source")
            cr1 = tk.Frame(cam_card.body, bg=THEME["card"])
            cr1.pack(fill=tk.X, pady=(0, 4))
            for src_key, lbl in (("webcam", "USB Webcam"), ("phone_usb", "iPhone USB")):
                btn = make_button(cr1, lbl, lambda s=src_key: self._select_cam_source(s))
                btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4 if src_key == "webcam" else 0))
                self._cam_src_buttons[src_key] = btn

            cr2 = tk.Frame(cam_card.body, bg=THEME["card"])
            cr2.pack(fill=tk.X, pady=(0, 4))
            tk.Label(
                cr2, text="iPhone Fmt", width=10, anchor="w", bg=THEME["card"], fg=THEME["muted"], font=FONT_UI
            ).pack(side=tk.LEFT)
            fmt_combo = ttk.Combobox(
                cr2,
                textvariable=self._phone_fmt_var,
                values=PHONE_FORMATS,
                state="readonly",
                takefocus=0,
            )
            fmt_combo.pack(side=tk.LEFT, fill=tk.X, expand=True)
            fmt_combo.bind("<<ComboboxSelected>>", self._on_phone_fmt_selected)

            cr3 = tk.Frame(cam_card.body, bg=THEME["card"])
            cr3.pack(fill=tk.X)
            make_button(cr3, "Apply / Reconnect Cam", self._reconnect_clicked).pack(
                side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4 if on_toggle_phone_locks else 0)
            )
            if on_toggle_phone_locks is not None:
                self._phone_lock_btn = make_button(cr3, "Lock AE/AF/WB", self._toggle_phone_locks_clicked)
                self._phone_lock_btn.pack(side=tk.LEFT, fill=tk.X, expand=True)
            self.sync_camera_ui(is_phone=(cfg.camera.source != "webcam"), locked=False)

        # Mode selection & Homography controls
        mode_card = Card(self.side.body, "Calibration Mode & Homography")
        self._mode_buttons: Dict[str, tk.Button] = {}
        r1 = tk.Frame(mode_card.body, bg=THEME["card"])
        r1.pack(fill=tk.X, pady=(0, 4))
        for key, label in (("marker", "1: Markers"), ("ball", "2: Ball")):
            btn = make_button(r1, label, lambda m=key: self.set_mode(m))
            btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4 if key == "marker" else 0))
            self._mode_buttons[key] = btn

        r2 = tk.Frame(mode_card.body, bg=THEME["card"])
        r2.pack(fill=tk.X, pady=(0, 6))
        for key, label in (("wall", "3: Wall HSV"), ("maze", "4: Maze Preview")):
            btn = make_button(r2, label, lambda m=key: self.set_mode(m))
            btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4 if key == "wall" else 0))
            self._mode_buttons[key] = btn

        r3 = tk.Frame(mode_card.body, bg=THEME["card"])
        r3.pack(fill=tk.X, pady=(0, 4))
        make_button(
            r3, "Auto H (a)", self.auto_homography, bg=THEME["green_dark"], fg="#ECFDF5"
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        make_button(
            r3, "4-Click H (m)", self.start_manual_h, bg=THEME["amber_dark"], fg="#FFFBEB"
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)

        r4 = tk.Frame(mode_card.body, bg=THEME["card"])
        r4.pack(fill=tk.X, pady=(0, 4))
        make_button(
            r4, "Save Config (s)", self._save_clicked, bg=THEME["accent"], fg="#0B1220"
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.grid_var = tk.BooleanVar(value=False)
        make_checkbutton(mode_card.body, "Show distortion grid", self.grid_var, self._mark_dirty).pack(fill=tk.X)

        # Wall Mode & Maze Segmentation controls
        maze_card = Card(self.side.body, "Maze Walls & Safety Inflation")
        self._wall_mode_buttons: Dict[str, tk.Button] = {}
        wr1 = tk.Frame(maze_card.body, bg=THEME["card"])
        wr1.pack(fill=tk.X, pady=(0, 4))
        for wm, lbl in (("otsu", "Otsu"), ("adaptive", "Adaptive"), ("manual_thresh", "Manual"), ("hsv", "HSV")):
            btn = make_button(wr1, lbl, lambda m=wm: self.set_wall_mode(m))
            btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3 if wm != "hsv" else 0))
            self._wall_mode_buttons[wm] = btn

        self.wall_vars: Dict[str, tk.DoubleVar] = {}
        self._add_slider(
            maze_card.body, "Manual Gray Thresh", 20, 220, 1,
            float(cfg.maze.manual_gray_thresh), "manual_gray_thresh", self._on_wall_slider,
        )
        self._add_slider(
            maze_card.body, "Adaptive C (shadow)", 1, 35, 1,
            float(cfg.maze.adaptive_c), "adaptive_c", self._on_wall_slider,
        )
        self._add_slider(
            maze_card.body, "Morph Close [px]", 1, 11, 2,
            float(cfg.maze.morph_close_px), "morph_close_px", self._on_wall_slider,
        )
        self._add_slider(
            maze_card.body, "Safety Margin [mm]", 0.0, 5.0, 0.5,
            float(cfg.maze.safety_margin_mm), "safety_margin_mm", self._on_wall_slider,
            fmt="{:.1f}",
        )

        # HSV Range Sliders Card
        self.hsv_card = Card(self.side.body, "HSV Thresholds")
        self.hsv_vars: Dict[str, tk.IntVar] = {}
        for key, label, hi in (
            ("h_low", "H Low", 179),
            ("h_high", "H High", 179),
            ("s_low", "S Low", 255),
            ("s_high", "S High", 255),
            ("v_low", "V Low", 255),
            ("v_high", "V High", 255),
        ):
            row = tk.Frame(self.hsv_card.body, bg=THEME["card"])
            row.pack(fill=tk.X, pady=1)
            tk.Label(
                row, text=label, width=7, anchor="w", bg=THEME["card"], fg=THEME["muted"], font=FONT_UI
            ).pack(side=tk.LEFT)
            var = tk.IntVar(value=0)
            val_lbl = tk.Label(
                row, text="0", width=4, anchor="e", bg=THEME["card"], fg=THEME["fg"], font=FONT_MONO
            )
            val_lbl.pack(side=tk.RIGHT)
            scale = tk.Scale(
                row,
                from_=0,
                to=hi,
                orient=tk.HORIZONTAL,
                variable=var,
                showvalue=False,
                bg=THEME["card"],
                fg=THEME["fg"],
                troughcolor=THEME["panel"],
                highlightthickness=0,
                activebackground=THEME["accent"],
                sliderlength=14,
                command=lambda v, l=val_lbl: self._on_hsv_changed(v, l),
            )
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
            self.hsv_vars[key] = var
            setattr(var, "_lbl", val_lbl)

        LegendCard(
            self.side.body,
            color_items=(
                (THEME["green"], "Detected corners / Ball HSV mask"),
                ("#FACC15", "Corner labels TL/TR/BR/BL & ball center"),
                (THEME["red"], "Raw segmented walls (Maze Preview)"),
                ("#FB923C", "Safety-inflated walls (R_ball + margin)"),
            ),
            shortcut_items=(
                ("1 / 2 / 3 / 4", "Markers / Ball / Wall HSV / Maze"),
                ("a / m", "Auto H / Manual 4-Click H"),
                ("s", "Save config to system_config.json"),
                ("SPACE", "Emergency STOP PWM (global)"),
            ),
        )

        self._refresh_wall_mode_buttons()
        self.set_mode(self.mode)

    def _add_slider(
        self,
        parent: tk.Widget,
        label: str,
        lo: float,
        hi: float,
        res: float,
        init_val: float,
        key: str,
        callback: Callable[[], None],
        fmt: str = "{:.0f}",
    ) -> None:
        row = tk.Frame(parent, bg=THEME["card"])
        row.pack(fill=tk.X, pady=1)
        tk.Label(
            row, text=label, width=16, anchor="w", bg=THEME["card"], fg=THEME["muted"], font=FONT_UI
        ).pack(side=tk.LEFT)
        var = tk.DoubleVar(value=init_val)
        val_lbl = tk.Label(
            row, text=fmt.format(init_val), width=5, anchor="e", bg=THEME["card"], fg=THEME["fg"], font=FONT_MONO
        )
        val_lbl.pack(side=tk.RIGHT)

        def _on_move(v: str) -> None:
            val_lbl.configure(text=fmt.format(float(v)))
            if not self._suppress_slider_cb:
                callback()

        tk.Scale(
            row,
            from_=lo,
            to=hi,
            resolution=res,
            orient=tk.HORIZONTAL,
            variable=var,
            showvalue=False,
            bg=THEME["card"],
            fg=THEME["fg"],
            troughcolor=THEME["panel"],
            highlightthickness=0,
            activebackground=THEME["accent"],
            sliderlength=14,
            command=_on_move,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        self.wall_vars[key] = var

    def _toast(self, text: str, tone: str = "accent", duration_s: float = 3.0) -> None:
        self._toast_text = text
        self._toast_tone = tone
        self._toast_until = time.perf_counter() + duration_s
        self.ui_dirty = True

    def _mark_dirty(self) -> None:
        self.ui_dirty = True

    def _active_hsv_cfg(self) -> Optional[HSVRangeConfig]:
        if self.mode == "marker":
            return self.cfg.marker_hsv
        if self.mode == "ball":
            return self.cfg.ball_hsv
        if self.mode == "wall":
            return self.cfg.maze.wall_hsv
        return None

    def _load_hsv_sliders(self, hcfg: HSVRangeConfig) -> None:
        self._suppress_slider_cb = True
        try:
            for k in ("h_low", "h_high", "s_low", "s_high", "v_low", "v_high"):
                val = int(getattr(hcfg, k))
                self.hsv_vars[k].set(val)
                getattr(self.hsv_vars[k], "_lbl").configure(text=str(val))
        finally:
            self._suppress_slider_cb = False

    def _on_hsv_changed(self, value: str, lbl: tk.Label) -> None:
        lbl.configure(text=str(int(float(value))))
        if self._suppress_slider_cb:
            return
        hcfg = self._active_hsv_cfg()
        if hcfg is not None:
            hcfg.h_low = int(self.hsv_vars["h_low"].get())
            hcfg.h_high = int(self.hsv_vars["h_high"].get())
            hcfg.s_low = int(self.hsv_vars["s_low"].get())
            hcfg.s_high = int(self.hsv_vars["s_high"].get())
            hcfg.v_low = int(self.hsv_vars["v_low"].get())
            hcfg.v_high = int(self.hsv_vars["v_high"].get())
            self.on_vision_changed()
            self.ui_dirty = True

    def _on_wall_slider(self) -> None:
        self.cfg.maze.manual_gray_thresh = int(round(self.wall_vars["manual_gray_thresh"].get()))
        self.cfg.maze.adaptive_c = int(round(self.wall_vars["adaptive_c"].get()))
        self.cfg.maze.morph_close_px = max(1, int(round(self.wall_vars["morph_close_px"].get())) | 1)
        self.cfg.maze.safety_margin_mm = round(float(self.wall_vars["safety_margin_mm"].get()), 2)
        self.on_vision_changed()
        self.ui_dirty = True

    def _refresh_wall_mode_buttons(self) -> None:
        for wm, btn in self._wall_mode_buttons.items():
            active = wm == self.cfg.maze.wall_mode
            btn.configure(
                bg=THEME["accent"] if active else THEME["card_hover"],
                fg="#0B1220" if active else THEME["fg"],
            )

    def set_wall_mode(self, wall_mode: str) -> None:
        if wall_mode not in WALL_MODES:
            return
        self.cfg.maze.wall_mode = wall_mode
        self._refresh_wall_mode_buttons()
        self.on_vision_changed()
        self._toast(f"WALL MODE: {wall_mode.upper()}", "accent", 2.0)
        if self.mode != "maze" and wall_mode != "hsv":
            self.set_mode("maze")
        self.ui_dirty = True

    def set_mode(self, new_mode: str) -> None:
        self.mode = new_mode
        for key, btn in self._mode_buttons.items():
            active = key == new_mode
            btn.configure(
                bg=THEME["accent"] if active else THEME["card_hover"],
                fg="#0B1220" if active else THEME["fg"],
            )
        hcfg = self._active_hsv_cfg()
        if hcfg is not None:
            self._load_hsv_sliders(hcfg)
        self.ui_dirty = True

    def auto_homography(self) -> None:
        if self.latest_frame is None:
            self._toast("NO CAMERA FRAME YET", "red")
            return
        corners, mask = self.vision.detect_colored_markers(self.latest_frame)
        n_found = count_marker_candidates(mask, self.cfg.marker_hsv)
        if corners is not None:
            self.vision.compute_homography(corners)
            self.on_vision_changed()
            self._toast("AUTO H CALIBRATED (4/4) — Save 's'", "green", 3.5)
            print("[INFO] Homography calibrated automatically (4/4 markers). Save config ('s').")
        else:
            self._toast(f"AUTO H FAILED: {n_found}/4 markers — use 4-Click H", "amber", 4.0)
            print(f"[WARN] Auto H failed: detected {n_found}/4 valid markers. Use Manual 4-Click H ('m').")

    def start_manual_h(self) -> None:
        self.manual_mode = True
        self.manual_pts = []
        self._toast("CLICK 4 CORNERS ON RAW WEBCAM (1/4)", "amber", 10.0)
        print("[INFO] Click 4 corners on the Raw Webcam pane (any order: auto-sorted TL/TR/BR/BL).")
        self.ui_dirty = True

    def _on_raw_click(self, ix: int, iy: int) -> None:
        if not self.manual_mode:
            return
        self.manual_pts.append((ix, iy))
        n = len(self.manual_pts)
        print(f"  Corner {n}/4: ({ix}, {iy})")
        if n < 4:
            self._toast(f"CLICK 4 CORNERS ON RAW WEBCAM ({n + 1}/4)", "amber", 10.0)
        else:
            ordered = order_corners_tl_tr_br_bl(np.array(self.manual_pts, dtype=np.float32))
            self.vision.compute_homography(ordered)
            self.cfg.board.manual_corners_px = ordered.tolist()
            self.manual_mode = False
            self.manual_pts = []
            self.on_vision_changed()
            self._toast("MANUAL 4-CLICK H CALIBRATED — Save 's'", "green", 3.5)
            print("[INFO] Manual 4-click homography calibrated! Press 's' to save.")
        self.ui_dirty = True

    def _select_cam_source(self, source: str) -> None:
        self.cfg.camera.source = source
        self._phone_locked = False
        self.sync_camera_ui(is_phone=(source != "webcam"), locked=False)
        self._toast(f"SELECTED {source.upper()} — click Apply / Reconnect", "accent", 3.0)

    def _on_phone_fmt_selected(self, _event: tk.Event) -> None:  # type: ignore[type-arg]
        fmt = self._phone_fmt_var.get().strip()
        if fmt:
            self.cfg.camera.phone_format = fmt
            self._toast(f"iPHONE FMT: {fmt} — click Apply / Reconnect", "accent", 3.0)

    def sync_camera_ui(self, is_phone: bool, locked: bool = False) -> None:
        self._phone_locked = bool(locked) if is_phone else False
        for src_key, btn in self._cam_src_buttons.items():
            active = (src_key == "webcam" and self.cfg.camera.source == "webcam") or (
                src_key == "phone_usb" and self.cfg.camera.source == "phone_usb"
            )
            btn.configure(
                bg=THEME["accent"] if active else THEME["card_hover"],
                fg="#0B1220" if active else THEME["fg"],
            )
        if self._phone_lock_btn is not None:
            if not is_phone:
                self._phone_lock_btn.configure(
                    text="Lock AE/AF/WB",
                    bg=THEME["card_hover"],
                    fg=THEME["muted"],
                    state=tk.DISABLED,
                )
            else:
                self._phone_lock_btn.configure(
                    text="Unlock AE/AF/WB" if self._phone_locked else "Lock AE/AF/WB",
                    bg=THEME["amber_dark"] if self._phone_locked else THEME["card_hover"],
                    fg="#FFFBEB" if self._phone_locked else THEME["fg"],
                    state=tk.NORMAL,
                )

    def _toggle_phone_locks_clicked(self) -> None:
        if self.on_toggle_phone_locks is None:
            return
        target = not self._phone_locked
        ok, msg = self.on_toggle_phone_locks(target)
        if ok:
            self.sync_camera_ui(is_phone=True, locked=target)
            self._toast(msg, "amber" if target else "green", 3.0)
        else:
            self._toast(msg, "red", 4.0)

    def _save_clicked(self) -> None:
        self.on_save()
        self._toast("CONFIG SAVED", "green", 2.5)

    def _reconnect_clicked(self) -> None:
        if self.on_reconnect_cam is not None:
            self._toast("RECONNECTING CAMERA...", "amber", 2.0)
            res = self.on_reconnect_cam()
            if isinstance(res, tuple) and len(res) == 2:
                ok, msg = res
                self._toast(msg, "green" if ok else "red", 3.5)
            else:
                self._toast("CAMERA RECONNECTED", "green", 2.5)

    def handle_key(self, ch: str) -> bool:
        if ch == "1":
            self.set_mode("marker")
            return True
        if ch == "2":
            self.set_mode("ball")
            return True
        if ch == "3":
            self.set_mode("wall")
            return True
        if ch == "4":
            self.set_mode("maze")
            return True
        if ch == "a":
            self.auto_homography()
            return True
        if ch == "m":
            self.start_manual_h()
            return True
        if ch == "s":
            self._save_clicked()
            return True
        return False

    def render(self, frame: Optional[np.ndarray], fps_ema: float) -> None:
        if frame is not None:
            self.latest_frame = frame
        if self.latest_frame is None:
            return

        src = self.latest_frame
        raw_vis = src.copy()
        if self.grid_var.get():
            h_im, w_im = raw_vis.shape[:2]
            for gx in range(0, w_im, 80):
                cv2.line(raw_vis, (gx, 0), (gx, h_im), (180, 180, 180), 1)
            for gy in range(0, h_im, 80):
                cv2.line(raw_vis, (0, gy), (w_im, gy), (180, 180, 180), 1)

        # Always show detected corner markers on Raw Webcam so missing/occluded corners are obvious
        corners, marker_mask = self.vision.detect_colored_markers(src)
        n_markers = 4 if corners is not None else count_marker_candidates(marker_mask, self.cfg.marker_hsv)
        if corners is not None:
            pts_i = corners.astype(int)
            cv2.polylines(raw_vis, [pts_i], True, (0, 255, 0), 2)
            for lbl, (cx, cy) in zip(("TL", "TR", "BR", "BL"), pts_i):
                cv2.circle(raw_vis, (cx, cy), 6, (0, 255, 255), -1)
                cv2.putText(raw_vis, lbl, (cx + 8, cy - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        elif self.cfg.board.manual_corners_px and len(self.cfg.board.manual_corners_px) == 4:
            pts_m = np.array(self.cfg.board.manual_corners_px, dtype=np.int32)
            cv2.polylines(raw_vis, [pts_m], True, (255, 180, 0), 1)

        for i, (mx, my) in enumerate(self.manual_pts):
            cv2.circle(raw_vis, (mx, my), 6, (0, 0, 255), -1)
            cv2.putText(raw_vis, str(i + 1), (mx + 6, my - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)

        ball_xy_txt = "--"
        ball_ac_txt = "--"
        preview: np.ndarray

        if self.mode == "marker":
            preview = cv2.cvtColor(marker_mask, cv2.COLOR_GRAY2BGR)
            self.mask_pane.set_subtitle(f"Binary Marker Mask ({n_markers}/4)")
        elif self.mode == "ball":
            target_img = self.vision.rectify(src) if self.vision.H is not None else src
            det, mask = self.vision.detect_ball(target_img)
            preview = target_img.copy()
            tint = np.zeros_like(preview)
            tint[mask > 0] = (0, 255, 0)
            preview = cv2.addWeighted(preview, 0.75, tint, 0.35, 0)
            if det.found:
                cv2.circle(preview, (int(det.x_px), int(det.y_px)), 8, (0, 255, 255), 2)
                ball_xy_txt = f"{det.x_mm:.1f}, {det.y_mm:.1f} mm"
                ball_ac_txt = f"{det.area_px:.0f} px / {det.circularity:.2f}"
            self.mask_pane.set_subtitle("Ball HSV Overlay")
        elif self.mode == "wall":
            if self.vision.H is not None:
                rect = self.vision.rectify(src)
                hsv = cv2.cvtColor(cv2.GaussianBlur(rect, (5, 5), 0), cv2.COLOR_BGR2HSV)
                w_mask = hsv_mask(hsv, self.cfg.maze.wall_hsv)
                preview = rect.copy()
                tint = np.zeros_like(preview)
                tint[w_mask > 0] = (0, 255, 0)
                preview = cv2.addWeighted(preview, 0.75, tint, 0.35, 0)
                self.mask_pane.set_subtitle("Wall HSV Overlay")
            else:
                preview = np.zeros((320, 500, 3), dtype=np.uint8)
                cv2.putText(
                    preview, "Calibrate Homography first ('a' or 'm')", (25, 160),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 180, 255), 2,
                )
                self.mask_pane.set_subtitle("No Homography")
        else:
            if self.vision.H is not None:
                rect = self.vision.rectify(src)
                maze_map = self.vision.segment_maze(rect, mask_out_ball=True)
                det, _ = self.vision.detect_ball(rect)
                preview = rect.copy()
                inf_tint = np.zeros_like(preview)
                inf_tint[maze_map.inflated_bin_px > 0] = (0, 140, 255)
                wall_tint = np.zeros_like(preview)
                wall_tint[maze_map.walls_bin_px > 0] = (0, 0, 255)
                preview = cv2.addWeighted(preview, 0.7, inf_tint, 0.25, 0)
                preview = cv2.addWeighted(preview, 1.0, wall_tint, 0.4, 0)
                if det.found:
                    cv2.circle(preview, (int(det.x_px), int(det.y_px)), 8, (0, 255, 0), 2)
                    ball_xy_txt = f"{det.x_mm:.1f}, {det.y_mm:.1f} mm"
                    ball_ac_txt = f"{det.area_px:.0f} px / {det.circularity:.2f}"
                wm = self.cfg.maze.wall_mode
                if wm == "otsu":
                    sub = f"otsu (T={maze_map.otsu_threshold:.1f})"
                elif wm == "manual_thresh":
                    sub = f"manual (T={self.cfg.maze.manual_gray_thresh})"
                elif wm == "adaptive":
                    sub = f"adaptive (C={self.cfg.maze.adaptive_c})"
                else:
                    sub = "hsv walls"
                self.mask_pane.set_subtitle(sub)
            else:
                preview = np.zeros((320, 500, 3), dtype=np.uint8)
                cv2.putText(
                    preview, "Calibrate Homography first ('a' or 'm')", (25, 160),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 180, 255), 2,
                )
                self.mask_pane.set_subtitle("No Homography")

        self.raw_pane.set_subtitle(
            f"CLICK CORNER {len(self.manual_pts) + 1}/4" if self.manual_mode else f"FPS {fps_ema:.1f} | Markers {n_markers}/4"
        )
        self.raw_pane.update_frame(raw_vis)
        self.mask_pane.update_frame(preview)

        h_ok = self.vision.H is not None
        now = time.perf_counter()
        if self.manual_mode:
            self.banner.set(f"MANUAL 4-CLICK ({len(self.manual_pts)}/4)", "amber")
        elif now < self._toast_until and self._toast_text:
            self.banner.set(self._toast_text, self._toast_tone)
        else:
            self.banner.set(f"CALIB: {self.mode.upper()} | H: {'OK' if h_ok else 'NONE'}", "green" if h_ok else "red")

        self.telemetry.set("FPS", f"{fps_ema:.1f}")
        self.telemetry.set("Markers Found", f"{n_markers} / 4")
        self.telemetry.set("Homography", "CALIBRATED" if h_ok else "NONE")
        self.telemetry.set("Wall Mode", self.cfg.maze.wall_mode)
        self.telemetry.set("Ball (x, y)", ball_xy_txt)
        self.telemetry.set("Ball (A / C)", ball_ac_txt)
