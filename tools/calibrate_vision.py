"""Interactive Webcam, Homography & HSV Calibration Tool.

Features for Day-1 bench testing:
  - Live webcam feed with real FPS counter & optional straight-line grid to check barrel distortion
  - Automatic 4-colored-marker detection ('a') OR manual 4-click corner selection ('m')
  - Live HSV trackbars for both corner markers (mode '1') and ball/test object (mode '2')
  - Live Otsu maze wall & safety inflation preview (mode '3')
  - Press 's' at any time to save HSV bounds + homography H to config/system_config.json

Usage:
    python tools/calibrate_vision.py --camera 0
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.config import DEFAULT_CONFIG_PATH, HSVRangeConfig, SystemConfig
from src.main import open_camera
from src.vision import VisionPipeline, hsv_mask, order_corners_tl_tr_br_bl


def _noop(_val: int) -> None:
    pass


def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive Webcam & HSV Calibration Tool")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH))
    parser.add_argument("--camera", type=int, default=None)
    args = parser.parse_args()

    cfg = SystemConfig.load(args.config)
    vision = VisionPipeline(cfg)
    cap = open_camera(cfg, args.camera)

    raw_win = "1) Raw Webcam (Click 4 corners in manual mode)"
    mask_win = "2) Mask / Rectified Preview"
    ctrl_win = "3) HSV Trackbars"
    cv2.namedWindow(raw_win)
    cv2.namedWindow(mask_win)
    cv2.namedWindow(ctrl_win)
    cv2.resizeWindow(ctrl_win, 420, 300)

    mode = "marker"  # "marker" | "ball" | "maze"
    manual_mode = False
    manual_pts: List[Tuple[int, int]] = []
    show_grid = False

    def load_trackbars(hsv_cfg: HSVRangeConfig) -> None:
        cv2.setTrackbarPos("H_low", ctrl_win, hsv_cfg.h_low)
        cv2.setTrackbarPos("H_high", ctrl_win, hsv_cfg.h_high)
        cv2.setTrackbarPos("S_low", ctrl_win, hsv_cfg.s_low)
        cv2.setTrackbarPos("S_high", ctrl_win, hsv_cfg.s_high)
        cv2.setTrackbarPos("V_low", ctrl_win, hsv_cfg.v_low)
        cv2.setTrackbarPos("V_high", ctrl_win, hsv_cfg.v_high)

    def read_trackbars(hsv_cfg: HSVRangeConfig) -> None:
        hsv_cfg.h_low = cv2.getTrackbarPos("H_low", ctrl_win)
        hsv_cfg.h_high = cv2.getTrackbarPos("H_high", ctrl_win)
        hsv_cfg.s_low = cv2.getTrackbarPos("S_low", ctrl_win)
        hsv_cfg.s_high = cv2.getTrackbarPos("S_high", ctrl_win)
        hsv_cfg.v_low = cv2.getTrackbarPos("V_low", ctrl_win)
        hsv_cfg.v_high = cv2.getTrackbarPos("V_high", ctrl_win)

    cv2.createTrackbar("H_low", ctrl_win, cfg.marker_hsv.h_low, 180, _noop)
    cv2.createTrackbar("H_high", ctrl_win, cfg.marker_hsv.h_high, 180, _noop)
    cv2.createTrackbar("S_low", ctrl_win, cfg.marker_hsv.s_low, 255, _noop)
    cv2.createTrackbar("S_high", ctrl_win, cfg.marker_hsv.s_high, 255, _noop)
    cv2.createTrackbar("V_low", ctrl_win, cfg.marker_hsv.v_low, 255, _noop)
    cv2.createTrackbar("V_high", ctrl_win, cfg.marker_hsv.v_high, 255, _noop)

    def on_mouse_raw(event: int, x: int, y: int, _flags: int, _param: object) -> None:
        nonlocal manual_mode
        if event == cv2.EVENT_LBUTTONDOWN and manual_mode:
            manual_pts.append((x, y))
            print(f"[MANUAL] Corner {len(manual_pts)}/4 at ({x}, {y})")
            if len(manual_pts) == 4:
                ordered = order_corners_tl_tr_br_bl(np.array(manual_pts, dtype=np.float32))
                vision.compute_homography(ordered)
                cfg.board.manual_corners_px = ordered.tolist()
                manual_mode = False
                print("[INFO] Homography computed from 4 manual clicks! Press 's' to save.")

    cv2.setMouseCallback(raw_win, on_mouse_raw)

    print(
        "\n=== Interactive Vision Calibration ===\n"
        "  1 : Tune MARKER HSV (4 corner markers)\n"
        "  2 : Tune BALL HSV (supports red wrap-around: H_low > H_high)\n"
        "  3 : Preview MAZE wall segmentation + safety inflation\n"
        "  4 : Tune WALL HSV (e.g., cyan highlighter walls)\n"
        "  w : Cycle maze wall_mode (hsv / otsu / adaptive / manual_thresh)\n"
        "  a : Auto-calibrate homography from 4 colored markers\n"
        "  m : Manual 4-click homography calibration (for testing before gluing markers)\n"
        "  g : Toggle straight distortion-check grid\n"
        "  s : SAVE configuration & homography to config/system_config.json\n"
        "  q : Quit\n"
    )

    t_prev = time.perf_counter()
    fps_ema = 30.0

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue

            now = time.perf_counter()
            dt = max(1e-4, now - t_prev)
            t_prev = now
            fps_ema = 0.85 * fps_ema + 0.15 * (1.0 / dt)

            frame = vision.undistort(frame)
            raw_vis = frame.copy()

            if show_grid:
                h_im, w_im = raw_vis.shape[:2]
                for gx in range(0, w_im, 80):
                    cv2.line(raw_vis, (gx, 0), (gx, h_im), (180, 180, 180), 1)
                for gy in range(0, h_im, 80):
                    cv2.line(raw_vis, (0, gy), (w_im, gy), (180, 180, 180), 1)

            if mode == "marker":
                read_trackbars(cfg.marker_hsv)
                corners, mask = vision.detect_colored_markers(frame)
                preview = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
                if corners is not None:
                    labels = ("TL", "TR", "BR", "BL")
                    pts_i = corners.astype(int)
                    cv2.polylines(raw_vis, [pts_i], True, (0, 255, 0), 2)
                    for lbl, (cx, cy) in zip(labels, pts_i):
                        cv2.circle(raw_vis, (cx, cy), 6, (0, 255, 255), -1)
                        cv2.putText(raw_vis, lbl, (cx + 8, cy - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            elif mode == "ball":
                read_trackbars(cfg.ball_hsv)
                target_img = vision.rectify(frame) if vision.H is not None else frame
                det, mask = vision.detect_ball(target_img)
                preview = target_img.copy()
                mask_tint = np.zeros_like(preview)
                mask_tint[mask > 0] = (0, 255, 0)
                preview = cv2.addWeighted(preview, 0.75, mask_tint, 0.35, 0)
                if det.found:
                    cv2.circle(preview, (int(det.x_px), int(det.y_px)), 8, (0, 255, 255), 2)
                    cv2.putText(
                        preview,
                        f"Ball ({det.x_mm:.1f},{det.y_mm:.1f})mm A={det.area_px:.0f} C={det.circularity:.2f}",
                        (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 255, 255),
                        2,
                    )
            elif mode == "wall":
                read_trackbars(cfg.maze.wall_hsv)
                if vision.H is not None:
                    rect = vision.rectify(frame)
                    blurred = cv2.GaussianBlur(rect, (5, 5), 0)
                    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
                    w_mask = hsv_mask(hsv, cfg.maze.wall_hsv)
                    preview = rect.copy()
                    w_tint = np.zeros_like(preview)
                    w_tint[w_mask > 0] = (0, 255, 0)
                    preview = cv2.addWeighted(preview, 0.75, w_tint, 0.35, 0)
                    cv2.putText(
                        preview,
                        f"WALL HSV ({cfg.maze.wall_mode})",
                        (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 255, 255),
                        2,
                    )
                else:
                    preview = np.zeros((300, 500, 3), dtype=np.uint8)
                    cv2.putText(
                        preview,
                        "Calibrate homography first ('a' or 'm')",
                        (25, 150),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 180, 255),
                        2,
                    )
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
                    mode_lbl = (
                        f"Mode=otsu (T={maze_map.otsu_threshold:.1f})"
                        if cfg.maze.wall_mode == "otsu"
                        else f"Mode={cfg.maze.wall_mode}"
                    )
                    cv2.putText(
                        preview,
                        f"{mode_lbl} | Red=Wall, Orange=Inflated",
                        (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 255, 255),
                        2,
                    )
                else:
                    preview = np.zeros((300, 500, 3), dtype=np.uint8)
                    cv2.putText(
                        preview,
                        "Calibrate homography first ('a' or 'm')",
                        (25, 150),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 180, 255),
                        2,
                    )

            for i, (mx, my) in enumerate(manual_pts):
                cv2.circle(raw_vis, (mx, my), 6, (0, 0, 255), -1)
                cv2.putText(raw_vis, str(i + 1), (mx + 6, my - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

            header = f"Mode:{mode.upper()} | FPS:{fps_ema:.1f} | H:{'OK' if vision.H is not None else 'NONE'}"
            if manual_mode:
                header += f" | CLICK CORNER {len(manual_pts)+1}/4"
            cv2.putText(raw_vis, header, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)

            cv2.imshow(raw_win, raw_vis)
            cv2.imshow(mask_win, preview)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("1"):
                mode = "marker"
                load_trackbars(cfg.marker_hsv)
                print("[MODE] Tuning MARKER HSV")
            elif key == ord("2"):
                mode = "ball"
                load_trackbars(cfg.ball_hsv)
                print("[MODE] Tuning BALL HSV")
            elif key == ord("3"):
                mode = "maze"
                print(f"[MODE] Previewing MAZE segmentation (wall_mode={cfg.maze.wall_mode})")
            elif key == ord("4"):
                mode = "wall"
                load_trackbars(cfg.maze.wall_hsv)
                print("[MODE] Tuning WALL HSV (e.g. cyan highlighter)")
            elif key == ord("w"):
                modes = ("hsv", "otsu", "adaptive", "manual_thresh")
                cur = cfg.maze.wall_mode if cfg.maze.wall_mode in modes else "hsv"
                cfg.maze.wall_mode = modes[(modes.index(cur) + 1) % len(modes)]
                print(f"[INFO] Maze wall_mode switched to '{cfg.maze.wall_mode}'")
            elif key == ord("a"):
                corners, _ = vision.detect_colored_markers(frame)
                if corners is not None:
                    vision.compute_homography(corners)
                    print("[INFO] Homography calibrated automatically! Press 's' to save.")
                else:
                    print("[WARN] Fewer than 4 markers detected. Tune MARKER HSV (key '1').")
            elif key == ord("m"):
                manual_pts.clear()
                manual_mode = True
                print("[MANUAL] Click 4 board corners in the Raw Webcam window...")
            elif key == ord("g"):
                show_grid = not show_grid
            elif key == ord("s"):
                if mode == "marker":
                    read_trackbars(cfg.marker_hsv)
                elif mode == "ball":
                    read_trackbars(cfg.ball_hsv)
                elif mode == "wall":
                    read_trackbars(cfg.maze.wall_hsv)
                cfg.save(args.config)
                print(f"[SAVED] Configuration saved to {args.config}")

    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
