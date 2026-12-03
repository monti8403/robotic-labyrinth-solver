"""Interactive Webcam, Homography & HSV Calibration Dashboard.

Single resizable dark-theme window with 3 draggable panes:
  1) Raw Webcam (auto corner overlay & manual 4-click homography)
  2) Mask / Rectified Preview (HSV masks & maze safety inflation)
  3) HSV Trackbars, Telemetry, Operational Controls & Legend

Usage:
    python tools/calibrate_vision.py --camera 1
"""

from __future__ import annotations

import argparse
import sys
import time
import tkinter as tk
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.config import DEFAULT_CONFIG_PATH, HSVRangeConfig, SystemConfig
from src.main import open_camera
from src.ui_tk import (
    FONT_MONO,
    FONT_UI,
    THEME,
    Card,
    LegendCard,
    ScrollableSidePanel,
    StatusBanner,
    TelemetryGrid,
    ThreadedCamera,
    VideoPane,
    configure_root,
    make_button,
    make_checkbutton,
    make_paned,
    present_window,
)
from src.vision import VisionPipeline, hsv_mask, order_corners_tl_tr_br_bl


def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive Webcam & HSV Calibration Tool")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None)
    args = parser.parse_args()

    cfg = SystemConfig.load(args.config)
    vision = VisionPipeline(cfg)
    cam = ThreadedCamera(open_camera(cfg, args.camera))

    root = tk.Tk()
    configure_root(root, "Robotic Labyrinth — Vision Calibration Dashboard", "1380x860", (920, 580), defer_show=True)

    outer = make_paned(root, orient=tk.HORIZONTAL)
    outer.pack(fill=tk.BOTH, expand=True)

    video_paned = make_paned(outer, orient=tk.VERTICAL)
    outer.add(video_paned, stretch="always", minsize=480)

    side = ScrollableSidePanel(outer, width=380)
    outer.add(side, stretch="never", minsize=310)

    mode = "marker"  # "marker" | "ball" | "maze" | "wall"
    manual_mode = False
    manual_pts: List[Tuple[int, int]] = []
    grid_var = tk.BooleanVar(value=False)
    latest_frame: Optional[np.ndarray] = None
    last_frame_seq = -1
    ui_dirty = False
    loading_sliders = False

    wall_mode_desc: Dict[str, str] = {
        "hsv": "Color walls (e.g. cyan paper maze) — tune in 4: Wall HSV",
        "otsu": "Auto grayscale threshold (black walls on light MDF)",
        "adaptive": "Local Gaussian threshold (uneven lighting, dark walls)",
        "manual_thresh": "Fixed grayscale threshold (manual_gray_thresh)",
    }

    def mark_dirty() -> None:
        nonlocal ui_dirty
        ui_dirty = True

    def on_raw_click(ix: int, iy: int) -> None:
        nonlocal manual_mode
        if not manual_mode:
            return
        manual_pts.append((ix, iy))
        print(f"[MANUAL] Corner {len(manual_pts)}/4 at ({ix}, {iy})")
        if len(manual_pts) == 4:
            ordered = order_corners_tl_tr_br_bl(np.array(manual_pts, dtype=np.float32))
            vision.compute_homography(ordered)
            cfg.board.manual_corners_px = ordered.tolist()
            manual_mode = False
            print("[INFO] Homography computed from 4 manual clicks! Click 'Save Config' or press 's'.")
        mark_dirty()

    raw_pane = VideoPane(video_paned, "1) Raw Webcam", "Click corners in Manual mode", on_click=on_raw_click)
    mask_pane = VideoPane(video_paned, "2) Mask / Rectified Preview", "Live HSV & Maze Output")
    video_paned.add(raw_pane, stretch="always", minsize=200)
    video_paned.add(mask_pane, stretch="always", minsize=200)

    banner = StatusBanner(side.body, "MARKER HSV | H:NONE")

    tel_card = Card(side.body, "Live Telemetry")
    telemetry = TelemetryGrid(tel_card.body, ["FPS", "Homography", "Wall Mode", "Ball (x, y)", "Ball (A / C)"])

    mode_card = Card(side.body, "View & Calibration Mode")
    mode_row1 = tk.Frame(mode_card.body, bg=THEME["card"])
    mode_row1.pack(fill=tk.X, pady=(0, 4))
    mode_row2 = tk.Frame(mode_card.body, bg=THEME["card"])
    mode_row2.pack(fill=tk.X, pady=(0, 4))

    hsv_card = Card(side.body, "HSV Thresholds")
    slider_vars: Dict[str, tk.IntVar] = {
        "h_low": tk.IntVar(value=cfg.marker_hsv.h_low),
        "h_high": tk.IntVar(value=cfg.marker_hsv.h_high),
        "s_low": tk.IntVar(value=cfg.marker_hsv.s_low),
        "s_high": tk.IntVar(value=cfg.marker_hsv.s_high),
        "v_low": tk.IntVar(value=cfg.marker_hsv.v_low),
        "v_high": tk.IntVar(value=cfg.marker_hsv.v_high),
    }
    slider_specs = (
        ("h_low", "H low", 180),
        ("h_high", "H high", 180),
        ("s_low", "S low", 255),
        ("s_high", "S high", 255),
        ("v_low", "V low", 255),
        ("v_high", "V high", 255),
    )
    def _on_slider_change(_val: str) -> None:
        if not loading_sliders:
            mark_dirty()

    for key_name, label_txt, max_val in slider_specs:
        row = tk.Frame(hsv_card.body, bg=THEME["card"])
        row.pack(fill=tk.X, pady=1)
        tk.Label(row, text=label_txt, width=7, anchor=tk.W, bg=THEME["card"], fg=THEME["muted"], font=FONT_UI).pack(
            side=tk.LEFT
        )
        tk.Scale(
            row,
            from_=0,
            to=max_val,
            orient=tk.HORIZONTAL,
            variable=slider_vars[key_name],
            command=_on_slider_change,
            showvalue=True,
            bg=THEME["card"],
            fg=THEME["fg"],
            troughcolor=THEME["panel"],
            highlightthickness=0,
            bd=0,
            sliderlength=16,
            font=FONT_MONO,
            takefocus=0,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)

    def _active_hsv_cfg() -> Optional[HSVRangeConfig]:
        if mode == "marker":
            return cfg.marker_hsv
        if mode == "ball":
            return cfg.ball_hsv
        if mode == "wall":
            return cfg.maze.wall_hsv
        return None

    def load_sliders(hsv_cfg: HSVRangeConfig) -> None:
        nonlocal loading_sliders
        loading_sliders = True
        try:
            slider_vars["h_low"].set(hsv_cfg.h_low)
            slider_vars["h_high"].set(hsv_cfg.h_high)
            slider_vars["s_low"].set(hsv_cfg.s_low)
            slider_vars["s_high"].set(hsv_cfg.s_high)
            slider_vars["v_low"].set(hsv_cfg.v_low)
            slider_vars["v_high"].set(hsv_cfg.v_high)
        finally:
            loading_sliders = False

    def read_sliders(hsv_cfg: HSVRangeConfig) -> None:
        hsv_cfg.h_low = int(slider_vars["h_low"].get())
        hsv_cfg.h_high = int(slider_vars["h_high"].get())
        hsv_cfg.s_low = int(slider_vars["s_low"].get())
        hsv_cfg.s_high = int(slider_vars["s_high"].get())
        hsv_cfg.v_low = int(slider_vars["v_low"].get())
        hsv_cfg.v_high = int(slider_vars["v_high"].get())

    def refresh_mode_ui() -> None:
        for m_name, btn in mode_buttons.items():
            if m_name == mode:
                btn.configure(bg="#0369A1", fg="#F0F9FF")
            else:
                btn.configure(bg=THEME["card_hover"], fg=THEME["fg"])
        if mode == "marker":
            hsv_card.set_title("HSV Thresholds — MARKER")
        elif mode == "ball":
            hsv_card.set_title("HSV Thresholds — BALL")
        elif mode == "wall":
            hsv_card.set_title("HSV Thresholds — WALL")
        else:
            hsv_card.set_title("HSV Thresholds (select 1, 2 or 4)")
        wm = cfg.maze.wall_mode
        wall_mode_btn.configure(text=f"Wall Mode (w): {wm.upper()}")
        wall_mode_lbl.configure(text=wall_mode_desc.get(wm, "Custom wall segmentation mode"))

    def switch_mode(new_mode: str) -> None:
        nonlocal mode
        cur_cfg = _active_hsv_cfg()
        if cur_cfg is not None:
            read_sliders(cur_cfg)
        mode = new_mode
        next_cfg = _active_hsv_cfg()
        if next_cfg is not None:
            load_sliders(next_cfg)
        refresh_mode_ui()
        mark_dirty()
        print(f"[MODE] Switched to {mode.upper()}")

    def cycle_wall_mode() -> None:
        modes = ("hsv", "otsu", "adaptive", "manual_thresh")
        cur = cfg.maze.wall_mode if cfg.maze.wall_mode in modes else "hsv"
        cfg.maze.wall_mode = modes[(modes.index(cur) + 1) % len(modes)]
        refresh_mode_ui()
        mark_dirty()
        print(f"[INFO] Maze wall_mode switched to '{cfg.maze.wall_mode}'")

    def auto_homography() -> None:
        if latest_frame is None:
            return
        corners, _ = vision.detect_colored_markers(latest_frame)
        if corners is not None:
            vision.compute_homography(corners)
            print("[INFO] Homography calibrated automatically! Save config ('s').")
        else:
            print("[WARN] Fewer than 4 valid corner markers detected. Tune Marker HSV ('1').")
        mark_dirty()

    def start_manual_corners() -> None:
        nonlocal manual_mode
        manual_pts.clear()
        manual_mode = True
        mark_dirty()
        print("[MANUAL] Click 4 board corners in '1) Raw Webcam'...")

    def save_config() -> None:
        cur_cfg = _active_hsv_cfg()
        if cur_cfg is not None:
            read_sliders(cur_cfg)
        cfg.save(args.config)
        print(f"[SAVED] Configuration saved to {args.config}")

    btn_marker = make_button(mode_row1, "1: Marker HSV", lambda: switch_mode("marker"))
    btn_marker.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    btn_ball = make_button(mode_row1, "2: Ball HSV", lambda: switch_mode("ball"))
    btn_ball.pack(side=tk.LEFT, fill=tk.X, expand=True)
    btn_maze = make_button(mode_row2, "3: Maze Preview", lambda: switch_mode("maze"))
    btn_maze.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    btn_wall = make_button(mode_row2, "4: Wall HSV", lambda: switch_mode("wall"))
    btn_wall.pack(side=tk.LEFT, fill=tk.X, expand=True)
    mode_buttons = {"marker": btn_marker, "ball": btn_ball, "maze": btn_maze, "wall": btn_wall}

    wall_mode_btn = make_button(mode_card.body, "Wall Mode (w): HSV", cycle_wall_mode)
    wall_mode_btn.pack(fill=tk.X)
    wall_mode_lbl = tk.Label(
        mode_card.body,
        text="",
        bg=THEME["card"],
        fg=THEME["muted"],
        font=("Segoe UI", 8),
        anchor=tk.W,
        justify=tk.LEFT,
        wraplength=330,
    )
    wall_mode_lbl.pack(fill=tk.X, pady=(4, 0))

    act_card = Card(side.body, "Homography & Actions")
    act_row = tk.Frame(act_card.body, bg=THEME["card"])
    act_row.pack(fill=tk.X, pady=(0, 4))
    make_button(act_row, "Auto H (a)", auto_homography).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
    make_button(act_row, "Manual 4-Click (m)", start_manual_corners).pack(side=tk.LEFT, fill=tk.X, expand=True)
    make_checkbutton(act_card.body, "Show distortion-check grid (g)", grid_var, mark_dirty).pack(fill=tk.X, pady=(2, 4))
    make_button(act_card.body, "Save Config (s)", save_config, bg=THEME["green_dark"], fg="#ECFDF5").pack(fill=tk.X)

    LegendCard(
        side.body,
        color_items=(
            (THEME["green"], "Detected marker quad / active HSV mask"),
            ("#FACC15", "Ball centroid & TL/TR/BR/BL marker labels"),
            (THEME["red"], "Segmented maze walls / manual click pts"),
            ("#FB923C", "Safety-inflated obstacle zone (R + margin)"),
        ),
        shortcut_items=(
            ("1 / 2 / 3 / 4", "Marker / Ball / Maze / Wall view"),
            ("w", "Cycle wall segmentation (hsv/otsu/adaptive/manual)"),
            ("a / m", "Auto H / Manual 4-click H"),
            ("g", "Toggle distortion grid"),
            ("s / q / ESC", "Save config / Quit"),
        ),
    )

    refresh_mode_ui()

    running = True
    t_prev = time.perf_counter()
    fps_ema = 20.0

    def on_close() -> None:
        nonlocal running
        running = False
        root.quit()

    def on_key(event: tk.Event) -> Optional[str]:  # type: ignore[type-arg]
        ch = event.char
        if event.keysym == "Escape" or ch == "q":
            on_close()
            return "break"
        if ch == "1":
            switch_mode("marker")
        elif ch == "2":
            switch_mode("ball")
        elif ch == "3":
            switch_mode("maze")
        elif ch == "4":
            switch_mode("wall")
        elif ch == "w":
            cycle_wall_mode()
        elif ch == "a":
            auto_homography()
        elif ch == "m":
            start_manual_corners()
        elif ch == "g":
            grid_var.set(not grid_var.get())
            mark_dirty()
        elif ch == "s":
            save_config()
        return None

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.bind("<KeyPress>", on_key)

    def tick() -> None:
        nonlocal latest_frame, last_frame_seq, ui_dirty, t_prev, fps_ema
        if not running:
            return
        captured = cam.get_latest(last_frame_seq)
        if captured is not None:
            last_frame_seq = captured.seq
            dt = max(1e-4, captured.t_end - t_prev)
            t_prev = captured.t_end
            fps_ema = 0.85 * fps_ema + 0.15 * (1.0 / dt)
            latest_frame = vision.undistort(captured.frame)
            ui_dirty = False
        elif ui_dirty and latest_frame is not None:
            ui_dirty = False
        else:
            if running:
                root.after(10, tick)
            return

        frame = latest_frame
        raw_vis = frame.copy()

        if grid_var.get():
            h_im, w_im = raw_vis.shape[:2]
            for gx in range(0, w_im, 80):
                cv2.line(raw_vis, (gx, 0), (gx, h_im), (180, 180, 180), 1)
            for gy in range(0, h_im, 80):
                cv2.line(raw_vis, (0, gy), (w_im, gy), (180, 180, 180), 1)

        ball_xy_txt = "--"
        ball_ac_txt = "--"
        preview: np.ndarray

        if mode == "marker":
            read_sliders(cfg.marker_hsv)
            corners, mask = vision.detect_colored_markers(frame)
            preview = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            if corners is not None:
                pts_i = corners.astype(int)
                cv2.polylines(raw_vis, [pts_i], True, (0, 255, 0), 2)
                for lbl, (cx, cy) in zip(("TL", "TR", "BR", "BL"), pts_i):
                    cv2.circle(raw_vis, (cx, cy), 6, (0, 255, 255), -1)
                    cv2.putText(raw_vis, lbl, (cx + 8, cy - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            mask_pane.set_subtitle("Binary Marker Mask")
        elif mode == "ball":
            read_sliders(cfg.ball_hsv)
            target_img = vision.rectify(frame) if vision.H is not None else frame
            det, mask = vision.detect_ball(target_img)
            preview = target_img.copy()
            mask_tint = np.zeros_like(preview)
            mask_tint[mask > 0] = (0, 255, 0)
            preview = cv2.addWeighted(preview, 0.75, mask_tint, 0.35, 0)
            if det.found:
                cv2.circle(preview, (int(det.x_px), int(det.y_px)), 8, (0, 255, 255), 2)
                ball_xy_txt = f"{det.x_mm:.1f}, {det.y_mm:.1f} mm"
                ball_ac_txt = f"{det.area_px:.0f} px / {det.circularity:.2f}"
            mask_pane.set_subtitle("Ball HSV Overlay")
        elif mode == "wall":
            read_sliders(cfg.maze.wall_hsv)
            if vision.H is not None:
                rect = vision.rectify(frame)
                blurred = cv2.GaussianBlur(rect, (5, 5), 0)
                hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
                w_mask = hsv_mask(hsv, cfg.maze.wall_hsv)
                preview = rect.copy()
                w_tint = np.zeros_like(preview)
                w_tint[w_mask > 0] = (0, 255, 0)
                preview = cv2.addWeighted(preview, 0.75, w_tint, 0.35, 0)
                mask_pane.set_subtitle("Wall HSV Overlay")
            else:
                preview = np.zeros((320, 500, 3), dtype=np.uint8)
                cv2.putText(preview, "Calibrate Homography first ('a' or 'm')", (25, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 180, 255), 2)
                mask_pane.set_subtitle("No Homography")
        else:
            if vision.H is not None:
                rect = vision.rectify(frame)
                maze_map = vision.segment_maze(rect, mask_out_ball=True)
                preview = rect.copy()
                inf_tint = np.zeros_like(preview)
                inf_tint[maze_map.inflated_bin_px > 0] = (0, 140, 255)
                wall_tint = np.zeros_like(preview)
                wall_tint[maze_map.walls_bin_px > 0] = (0, 0, 255)
                preview = cv2.addWeighted(preview, 0.7, inf_tint, 0.25, 0)
                preview = cv2.addWeighted(preview, 1.0, wall_tint, 0.4, 0)
                sub = (
                    f"Mode: otsu (T={maze_map.otsu_threshold:.1f})"
                    if cfg.maze.wall_mode == "otsu"
                    else f"Mode: {cfg.maze.wall_mode}"
                )
                mask_pane.set_subtitle(sub)
            else:
                preview = np.zeros((320, 500, 3), dtype=np.uint8)
                cv2.putText(preview, "Calibrate Homography first ('a' or 'm')", (25, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 180, 255), 2)
                mask_pane.set_subtitle("No Homography")

        for i, (mx, my) in enumerate(manual_pts):
            cv2.circle(raw_vis, (mx, my), 6, (0, 0, 255), -1)
            cv2.putText(raw_vis, str(i + 1), (mx + 6, my - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        raw_pane.set_subtitle(
            f"CLICK CORNER {len(manual_pts) + 1}/4" if manual_mode else f"FPS {fps_ema:.1f}"
        )
        raw_pane.update_frame(raw_vis)
        mask_pane.update_frame(preview)

        h_ok = vision.H is not None
        banner_txt = f"{mode.upper()} | H: {'OK' if h_ok else 'NONE'}"
        if manual_mode:
            banner_txt = f"MANUAL 4-CLICK ({len(manual_pts)}/4)"
            banner.set(banner_txt, "amber")
        else:
            banner.set(banner_txt, "green" if h_ok else "accent")

        telemetry.set("FPS", f"{fps_ema:.1f}")
        telemetry.set("Homography", "CALIBRATED" if h_ok else "NONE")
        telemetry.set("Wall Mode", cfg.maze.wall_mode)
        telemetry.set("Ball (x, y)", ball_xy_txt)
        telemetry.set("Ball (A / C)", ball_ac_txt)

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
