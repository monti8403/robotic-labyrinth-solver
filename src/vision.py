"""Classical Computer Vision pipeline aligned with Szeliski (2022) and the UPM course:
- Optional radial undistortion (if camera_matrix/dist_coeffs calibrated)
- Planar homography from 4 colored corner markers (DLT via cv2.getPerspectiveTransform)
- Automatic Otsu maze wall segmentation + full-res morphological dilation + exact EDT
- HSV + morphological gating + spatial moments sub-pixel ball tracking
- 1st-order digital low-pass filter (EMA) parameterized by physical cutoff frequency f_c
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple, Union

import cv2
import numpy as np

from .config import HSVRangeConfig, SystemConfig


def order_corners_tl_tr_br_bl(pts: np.ndarray) -> np.ndarray:
    """Deterministically order 4 coplanar points as [Top-Left, Top-Right, Bottom-Right, Bottom-Left]."""
    pts = np.asarray(pts, dtype=np.float32).reshape(4, 2)
    s = pts.sum(axis=1)
    diff = pts[:, 0] - pts[:, 1]
    tl = pts[np.argmin(s)]
    br = pts[np.argmax(s)]
    tr = pts[np.argmax(diff)]
    bl = pts[np.argmin(diff)]
    return np.array([tl, tr, br, bl], dtype=np.float32)


def hsv_mask(hsv_img: np.ndarray, cfg: HSVRangeConfig) -> np.ndarray:
    """Apply HSV double-thresholding, supporting Hue wrap-around (e.g. red where h_low > h_high)."""
    if cfg.h_low <= cfg.h_high:
        lower = np.array([cfg.h_low, cfg.s_low, cfg.v_low], dtype=np.uint8)
        upper = np.array([cfg.h_high, cfg.s_high, cfg.v_high], dtype=np.uint8)
        return cv2.inRange(hsv_img, lower, upper)
    lower1 = np.array([cfg.h_low, cfg.s_low, cfg.v_low], dtype=np.uint8)
    upper1 = np.array([180, cfg.s_high, cfg.v_high], dtype=np.uint8)
    lower2 = np.array([0, cfg.s_low, cfg.v_low], dtype=np.uint8)
    upper2 = np.array([cfg.h_high, cfg.s_high, cfg.v_high], dtype=np.uint8)
    return cv2.bitwise_or(cv2.inRange(hsv_img, lower1, upper1), cv2.inRange(hsv_img, lower2, upper2))


class FirstOrderLowPassFilter:
    """1st-order recursive IIR low-pass filter (EMA) derived via backward-Euler
    discretization of G(s) = 1 / (1 + tau*s), with tau = 1 / (2*pi*f_c).

    Reference: Astrom & Hagglund (2006), Oppenheim & Schafer (2010).
    """

    def __init__(self, cutoff_hz: float = 4.5) -> None:
        self.cutoff_hz = max(0.1, float(cutoff_hz))
        self._pos: Optional[Tuple[float, float]] = None

    def reset(self) -> None:
        self._pos = None

    def update(self, x_mm: float, y_mm: float, dt_s: float) -> Tuple[float, float, float, float]:
        """Return (x_filt, y_filt, vx_mm_s, vy_mm_s)."""
        if self._pos is None or dt_s <= 1e-6:
            self._pos = (x_mm, y_mm)
            return x_mm, y_mm, 0.0, 0.0

        omega_dt = 2.0 * math.pi * self.cutoff_hz * dt_s
        alpha = omega_dt / (1.0 + omega_dt)

        prev_x, prev_y = self._pos
        fx = alpha * x_mm + (1.0 - alpha) * prev_x
        fy = alpha * y_mm + (1.0 - alpha) * prev_y
        vx = (fx - prev_x) / dt_s
        vy = (fy - prev_y) / dt_s
        self._pos = (fx, fy)
        return fx, fy, vx, vy


class SteadyStateKalmanFilter:
    """Constant-velocity position and velocity estimate on each image axis."""

    def __init__(self, sigma_r_mm: float = 0.03, sigma_a_mm_s2: float = 50.0) -> None:
        if not (math.isfinite(sigma_r_mm) and sigma_r_mm > 0
                and math.isfinite(sigma_a_mm_s2) and sigma_a_mm_s2 > 0):
            raise ValueError("Kalman noise standard deviations must be finite and positive")
        self.sigma_r_mm = sigma_r_mm
        self.sigma_a_mm_s2 = sigma_a_mm_s2
        self.reset()

    def reset(self) -> None:
        self._pos: Optional[Tuple[float, float]] = None
        self._vel = (0.0, 0.0)
        self._gap_s = 0.0

    def gains(self, dt_s: float) -> Tuple[float, float]:
        # Algebraic Riccati solution for piecewise-constant random acceleration.
        lam = self.sigma_a_mm_s2 * dt_s**2 / self.sigma_r_mm
        # Compute 1-r directly to avoid cancellation at large lambda or small dt.
        delta = 2.0 * lam / (math.sqrt(8.0 * lam + lam**2) + lam)
        return delta * (2.0 - delta), 2.0 * delta**2 / dt_s

    def update(self, x_mm: float, y_mm: float, dt_s: float) -> Tuple[float, float, float, float]:
        if self._pos is None or dt_s <= 1e-6:
            self._pos = (x_mm, y_mm)
            self._vel = (0.0, 0.0)
            return x_mm, y_mm, 0.0, 0.0
        alpha, velocity_gain = self.gains(dt_s)
        vx, vy = self._vel
        px, py = self._pos[0] + dt_s * vx, self._pos[1] + dt_s * vy
        ex, ey = x_mm - px, y_mm - py
        self._pos = (px + alpha * ex, py + alpha * ey)
        self._vel = (vx + velocity_gain * ex, vy + velocity_gain * ey)
        return (*self._pos, *self._vel)


def step_ball_filter(
    lpf: Union[FirstOrderLowPassFilter, SteadyStateKalmanFilter],
    found: bool,
    x_mm: float,
    y_mm: float,
    dt_s: float,
    prev_found: bool,
    max_dt_s: float = 0.25,
) -> Tuple[float, float, float, float]:
    """Hold position while missing and apply the active filter's gap policy."""
    if isinstance(lpf, SteadyStateKalmanFilter):
        gap_s = lpf._gap_s + dt_s
        if gap_s > 0.1 + 1e-12:
            lpf.reset()
        if found:
            lpf._gap_s = 0.0
            return lpf.update(x_mm, y_mm, gap_s)
        lpf._gap_s = gap_s if lpf._pos is not None else 0.0
        return (*(lpf._pos or (0.0, 0.0)), 0.0, 0.0)
    if not found:
        return (lpf._pos[0], lpf._pos[1], 0.0, 0.0) if lpf._pos is not None else (0.0, 0.0, 0.0, 0.0)
    if (not prev_found) or (dt_s > max_dt_s):
        lpf.reset()
    return lpf.update(x_mm, y_mm, dt_s)


@dataclass
class BallDetection:
    found: bool
    x_px: float = 0.0
    y_px: float = 0.0
    x_mm: float = 0.0
    y_mm: float = 0.0
    area_px: float = 0.0
    circularity: float = 0.0


class BallJumpGate:
    """Reject isolated single-frame false-detection position jumps without adding lag.

    Allows legitimate motion scaled by missed frames and confirms intentional
    repositioning (e.g., hand placement) after ``confirm_frames`` consistent frames.
    """

    def __init__(self, max_jump_mm: float = 25.0, confirm_frames: int = 2) -> None:
        self.max_jump_mm = max(0.0, float(max_jump_mm))
        self.confirm_frames = max(1, int(confirm_frames))
        self._last_valid: Optional[Tuple[float, float]] = None
        self._missed_frames: int = 0
        self._pending: Optional[Tuple[float, float]] = None
        self._pending_count: int = 0

    def reset(self) -> None:
        self._last_valid = None
        self._missed_frames = 0
        self._pending = None
        self._pending_count = 0

    def filter(self, det: BallDetection) -> BallDetection:
        if self.max_jump_mm <= 0.0:
            if det.found:
                self._last_valid = (det.x_mm, det.y_mm)
                self._missed_frames = 0
            return det

        if not det.found:
            self._missed_frames += 1
            self._pending = None
            self._pending_count = 0
            return det

        if self._last_valid is None:
            self._last_valid = (det.x_mm, det.y_mm)
            self._missed_frames = 0
            self._pending = None
            self._pending_count = 0
            return det

        allowed_mm = self.max_jump_mm * (1 + self._missed_frames)
        dist_mm = math.hypot(det.x_mm - self._last_valid[0], det.y_mm - self._last_valid[1])
        if dist_mm <= allowed_mm:
            self._last_valid = (det.x_mm, det.y_mm)
            self._missed_frames = 0
            self._pending = None
            self._pending_count = 0
            return det

        # Potential outlier jump: confirm if consecutive detections agree on the new location
        if (
            self._pending is not None
            and math.hypot(det.x_mm - self._pending[0], det.y_mm - self._pending[1]) <= self.max_jump_mm
        ):
            self._pending_count += 1
            self._pending = (det.x_mm, det.y_mm)
        else:
            self._pending = (det.x_mm, det.y_mm)
            self._pending_count = 1

        if self._pending_count >= self.confirm_frames:
            self._last_valid = (det.x_mm, det.y_mm)
            self._missed_frames = 0
            self._pending = None
            self._pending_count = 0
            return det

        self._missed_frames += 1
        return BallDetection(found=False)


@dataclass
class MazeMap:
    walls_bin_px: np.ndarray        # 500x500 uint8 (255 = wall, 0 = free)
    inflated_bin_px: np.ndarray     # 500x500 uint8 (255 = inflated obstacle, 0 = free)
    occupancy_grid: np.ndarray      # NxN uint8 (1 = obstacle, 0 = free)
    edt_mm_grid: np.ndarray         # NxN float32 (distance to nearest inflated obstacle in mm)
    otsu_threshold: float


class VisionPipeline:
    """End-to-end classical CV front-end for board rectification, maze parsing, and ball tracking."""

    def __init__(self, cfg: SystemConfig) -> None:
        self.cfg = cfg
        self.H: Optional[np.ndarray] = None
        self._last_corners_px: Optional[np.ndarray] = None
        if cfg.board.cached_homography is not None:
            self.H = np.asarray(cfg.board.cached_homography, dtype=np.float64).reshape(3, 3)
            try:
                w_px = float(cfg.board.rectified_w_px - 1)
                h_px = float(cfg.board.rectified_h_px - 1)
                dst = np.array([[[0.0, 0.0], [w_px, 0.0], [w_px, h_px], [0.0, h_px]]], dtype=np.float32)
                inv_h = np.linalg.inv(self.H)
                self._last_corners_px = cv2.perspectiveTransform(dst, inv_h).reshape(4, 2).astype(np.float32)
            except np.linalg.LinAlgError:
                self._last_corners_px = None

        self._map1: Optional[np.ndarray] = None
        self._map2: Optional[np.ndarray] = None
        if cfg.camera.camera_matrix is not None and cfg.camera.dist_coeffs is not None:
            K = np.asarray(cfg.camera.camera_matrix, dtype=np.float64)
            dist = np.asarray(cfg.camera.dist_coeffs, dtype=np.float64)
            w, h = cfg.camera.width, cfg.camera.height
            new_K, _ = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), 0, (w, h))
            self._map1, self._map2 = cv2.initUndistortRectifyMap(K, dist, None, new_K, (w, h), cv2.CV_16SC2)

        self._kernel_3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self._kernel_5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def undistort(self, frame_bgr: np.ndarray) -> np.ndarray:
        if self._map1 is not None and self._map2 is not None:
            return cv2.remap(frame_bgr, self._map1, self._map2, cv2.INTER_LINEAR)
        return frame_bgr

    def detect_colored_markers(self, frame_bgr: np.ndarray) -> Tuple[Optional[np.ndarray], np.ndarray]:
        """Detect the 4 colored corner markers using HSV segmentation + spatial moments.
        Returns (ordered_4x2_corners_or_None, binary_mask).
        """
        blurred = cv2.GaussianBlur(frame_bgr, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = hsv_mask(hsv, self.cfg.marker_hsv)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel_3)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel_5)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if self.cfg.marker_hsv.min_area_px <= area <= self.cfg.marker_hsv.max_area_px:
                M = cv2.moments(cnt)
                if M["m00"] > 0:
                    cx = M["m10"] / M["m00"]
                    cy = M["m01"] / M["m00"]
                    candidates.append((area, cx, cy))

        if len(candidates) < 4:
            return None, mask

        candidates.sort(key=lambda item: item[0], reverse=True)
        # Non-maximum spatial suppression: ignore split fragments within 40 px of a larger marker
        distinct: list[Tuple[float, float, float]] = []
        for area, cx, cy in candidates:
            if all(math.hypot(cx - dx, cy - dy) >= 40.0 for _, dx, dy in distinct):
                distinct.append((area, cx, cy))
                if len(distinct) == 4:
                    break

        if len(distinct) < 4:
            return None, mask

        ordered = order_corners_tl_tr_br_bl(np.array([[c[1], c[2]] for c in distinct], dtype=np.float32))
        # Reject degenerate/tiny quads (e.g. fragments on one object) before computing H
        edges = [float(np.linalg.norm(ordered[(i + 1) % 4] - ordered[i])) for i in range(4)]
        quad_area = float(cv2.contourArea(ordered))
        if min(edges) < 60.0 or quad_area < 5000.0 or not cv2.isContourConvex(ordered):
            return None, mask
        return ordered, mask

    def compute_homography(self, corners_px: np.ndarray, persist: bool = True) -> np.ndarray:
        """Compute 3x3 planar homography H mapping 4 corners to the rectified canvas."""
        src = order_corners_tl_tr_br_bl(corners_px)
        w_px = float(self.cfg.board.rectified_w_px - 1)
        h_px = float(self.cfg.board.rectified_h_px - 1)
        dst = np.array([[0.0, 0.0], [w_px, 0.0], [w_px, h_px], [0.0, h_px]], dtype=np.float32)
        self.H = cv2.getPerspectiveTransform(src, dst)
        self._last_corners_px = src.copy()
        if persist:
            self.cfg.board.cached_homography = self.H.tolist()
        return self.H

    def update_dynamic_homography(
        self,
        frame_bgr: np.ndarray,
        roi_half_px: int = 60,
        max_jump_px: float = 45.0,
    ) -> Tuple[bool, int]:
        """Track the 4 corner markers dynamically per frame to eliminate tilt-parallax shift.

        Uses fast local ROIs around the previous 4 corners (~1-2 ms), falling back to full-frame
        detection when needed and holding the last valid H if any corner is temporarily occluded.
        Returns (updated_this_frame, n_markers_found).
        """
        h_img, w_img = frame_bgr.shape[:2]
        hsv_cfg = self.cfg.marker_hsv

        if self._last_corners_px is not None:
            found_pts = np.zeros((4, 2), dtype=np.float32)
            n_ok = 0
            for idx in range(4):
                px, py = float(self._last_corners_px[idx, 0]), float(self._last_corners_px[idx, 1])
                x0 = max(0, int(round(px)) - roi_half_px)
                y0 = max(0, int(round(py)) - roi_half_px)
                x1 = min(w_img, int(round(px)) + roi_half_px)
                y1 = min(h_img, int(round(py)) + roi_half_px)
                if (x1 - x0) < 16 or (y1 - y0) < 16:
                    continue
                patch = frame_bgr[y0:y1, x0:x1]
                blurred = cv2.GaussianBlur(patch, (5, 5), 0)
                hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
                mask = hsv_mask(hsv, hsv_cfg)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel_3)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel_5)
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                best_pt: Optional[Tuple[float, float]] = None
                best_area = -1.0
                for cnt in contours:
                    area = cv2.contourArea(cnt)
                    if hsv_cfg.min_area_px <= area <= hsv_cfg.max_area_px and area > best_area:
                        m = cv2.moments(cnt)
                        if m["m00"] > 0:
                            cx = x0 + m["m10"] / m["m00"]
                            cy = y0 + m["m01"] / m["m00"]
                            if math.hypot(cx - px, cy - py) <= max_jump_px:
                                best_area = area
                                best_pt = (cx, cy)
                if best_pt is not None:
                    found_pts[idx] = best_pt
                    n_ok += 1

            if n_ok == 4:
                ordered = order_corners_tl_tr_br_bl(found_pts)
                edges = [float(np.linalg.norm(ordered[(i + 1) % 4] - ordered[i])) for i in range(4)]
                quad_area = float(cv2.contourArea(ordered))
                if min(edges) >= 60.0 and quad_area >= 5000.0 and cv2.isContourConvex(ordered):
                    self.compute_homography(ordered, persist=False)
                    return True, 4

        # Full-frame fallback (initial lock or large sudden shift)
        corners, _ = self.detect_colored_markers(frame_bgr)
        if corners is not None:
            if self._last_corners_px is not None:
                max_shift = float(np.max(np.linalg.norm(corners - self._last_corners_px, axis=1)))
                if max_shift > 120.0:
                    return False, 0
            self.compute_homography(corners, persist=False)
            return True, 4
        return False, n_ok if self._last_corners_px is not None else 0

    def rectify(self, frame_bgr: np.ndarray) -> np.ndarray:
        if self.H is None:
            raise RuntimeError("Homography H is not calibrated yet.")
        return cv2.warpPerspective(
            frame_bgr,
            self.H,
            (self.cfg.board.rectified_w_px, self.cfg.board.rectified_h_px),
        )

    def segment_maze(self, rectified_bgr: np.ndarray, mask_out_ball: bool = True) -> MazeMap:
        """Extract binary maze walls (HSV, Otsu, adaptive Gaussian, or manual threshold),
        apply Opening -> Closing morphology, dilate at full 500x500 px resolution by
        R_ball + safety_margin, downsample to grid_size x grid_size, and compute exact EDT in mm.
        """
        blurred_bgr = cv2.GaussianBlur(rectified_bgr, (5, 5), 0)
        hsv = cv2.cvtColor(blurred_bgr, cv2.COLOR_BGR2HSV)

        mode = self.cfg.maze.wall_mode
        if mode == "hsv":
            walls_bin = hsv_mask(hsv, self.cfg.maze.wall_hsv)
            otsu_val = -1.0
        elif mode == "adaptive":
            gray = cv2.cvtColor(blurred_bgr, cv2.COLOR_BGR2GRAY)
            block_size = max(3, int(self.cfg.maze.adaptive_block_size) | 1)
            walls_bin = cv2.adaptiveThreshold(
                gray,
                255,
                cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                cv2.THRESH_BINARY_INV,
                block_size,
                int(self.cfg.maze.adaptive_c),
            )
            otsu_val = -1.0
        elif mode == "otsu":
            gray = cv2.cvtColor(blurred_bgr, cv2.COLOR_BGR2GRAY)
            otsu_val, walls_bin = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        else:
            gray = cv2.cvtColor(blurred_bgr, cv2.COLOR_BGR2GRAY)
            otsu_val = float(self.cfg.maze.manual_gray_thresh)
            _, walls_bin = cv2.threshold(gray, self.cfg.maze.manual_gray_thresh, 255, cv2.THRESH_BINARY_INV)

        # Exclude corner markers and (for grayscale modes) the ball so they are never treated as walls
        marker_m = hsv_mask(hsv, self.cfg.marker_hsv)
        marker_m = cv2.dilate(marker_m, self._kernel_3, iterations=1)
        walls_bin = cv2.bitwise_and(walls_bin, cv2.bitwise_not(marker_m))
        ball_shadow_zone: Optional[Tuple[float, float, float]] = None
        if mask_out_ball and mode != "hsv":
            det, _ = self.detect_ball(rectified_bgr)
            if det.found:
                r_cfg = int(round(self.cfg.maze.ball_radius_mm * self.cfg.board.px_per_mm))
                r_est = int(round(math.sqrt(max(det.area_px, 1.0) / math.pi)))
                r_px = max(r_cfg, r_est) + 3
                cv2.circle(
                    walls_bin,
                    (int(round(det.x_px)), int(round(det.y_px))),
                    r_px,
                    0,
                    -1,
                )
                ball_shadow_zone = (det.x_px, det.y_px, float(r_px + 22))

        # Morphology aligned with course slides: Opening (remove isolated noise), then Closing (bridge gaps)
        walls_bin = cv2.morphologyEx(walls_bin, cv2.MORPH_OPEN, self._kernel_3)
        k_close = max(3, self.cfg.maze.morph_close_px | 1)
        close_se = cv2.getStructuringElement(cv2.MORPH_RECT, (k_close, k_close))
        walls_bin = cv2.morphologyEx(walls_bin, cv2.MORPH_CLOSE, close_se)

        # Remove isolated tiny noise/glue speckles (< 35 px^2) and isolated ball cast-shadow crescents
        # strictly contained inside the ball's shadow neighborhood (real walls extend far beyond).
        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(walls_bin, connectivity=8)
        if num_labels > 1:
            cleaned = np.zeros_like(walls_bin)
            for lbl in range(1, num_labels):
                area = int(stats[lbl, cv2.CC_STAT_AREA])
                if area < 35:
                    continue
                if ball_shadow_zone is not None and area < 500:
                    bx, by, r_sh = ball_shadow_zone
                    x0 = float(stats[lbl, cv2.CC_STAT_LEFT])
                    y0 = float(stats[lbl, cv2.CC_STAT_TOP])
                    x1 = x0 + float(stats[lbl, cv2.CC_STAT_WIDTH])
                    y1 = y0 + float(stats[lbl, cv2.CC_STAT_HEIGHT])
                    if max(
                        math.hypot(x0 - bx, y0 - by),
                        math.hypot(x1 - bx, y0 - by),
                        math.hypot(x0 - bx, y1 - by),
                        math.hypot(x1 - bx, y1 - by),
                    ) <= r_sh:
                        continue
                cleaned[labels == lbl] = 255
            walls_bin = cleaned

        # Optionally reinforce the 3 px outer perimeter when corner markers sit directly on the outer walls
        # (adaptiveThreshold border replication otherwise drops the physical outer wall at x/y = 0 or W/H-1)
        if self.cfg.maze.close_outer_border:
            walls_bin[:3, :] = 255
            walls_bin[-3:, :] = 255
            walls_bin[:, :3] = 255
            walls_bin[:, -3:] = 255

        # Full-resolution morphological inflation by R_ball + safety_margin
        inflate_mm = self.cfg.maze.ball_radius_mm + self.cfg.maze.safety_margin_mm
        radius_px = max(1, int(round(inflate_mm * self.cfg.board.px_per_mm)))
        se_size = 2 * radius_px + 1
        safety_se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (se_size, se_size))
        inflated_px = cv2.dilate(walls_bin, safety_se)

        # Exact Euclidean Distance Transform at full resolution (free space = 255)
        free_px = cv2.bitwise_not(inflated_px)
        edt_px = cv2.distanceTransform(free_px, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
        edt_mm_full = edt_px * self.cfg.board.mm_per_px

        # Downsample cleanly to isotropic grid cells (e.g., 2.08 mm/cell for 208x197 mm)
        g_w = self.cfg.maze.grid_size
        g_h = max(1, int(round(g_w * (self.cfg.board.height_mm / self.cfg.board.width_mm))))
        occ_resized = cv2.resize(inflated_px, (g_w, g_h), interpolation=cv2.INTER_AREA)
        occupancy_grid = (occ_resized > 127).astype(np.uint8)
        edt_mm_grid = cv2.resize(edt_mm_full, (g_w, g_h), interpolation=cv2.INTER_AREA).astype(np.float32)
        edt_mm_grid[occupancy_grid == 1] = 0.0

        return MazeMap(
            walls_bin_px=walls_bin,
            inflated_bin_px=inflated_px,
            occupancy_grid=occupancy_grid,
            edt_mm_grid=edt_mm_grid,
            otsu_threshold=float(otsu_val),
        )

    def detect_ball(self, rectified_bgr: np.ndarray) -> Tuple[BallDetection, np.ndarray]:
        """Segment the rolling sphere in HSV space and extract sub-pixel centroid via cv2.moments."""
        blurred = cv2.GaussianBlur(rectified_bgr, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = hsv_mask(hsv, self.cfg.ball_hsv)

        # Exclude corner markers and (when using colored walls) maze strokes
        marker_m = hsv_mask(hsv, self.cfg.marker_hsv)
        mask = cv2.bitwise_and(mask, cv2.bitwise_not(marker_m))
        if self.cfg.maze.wall_mode == "hsv":
            wall_m = hsv_mask(hsv, self.cfg.maze.wall_hsv)
            mask = cv2.bitwise_and(mask, cv2.bitwise_not(wall_m))

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel_3)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel_5)

        contours, hierarchy = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        best: Optional[BallDetection] = None
        best_score = -1.0

        hier = hierarchy[0] if hierarchy is not None else None
        for idx, cnt in enumerate(contours):
            if hier is not None:
                depth = 0
                parent = int(hier[idx][3])
                while parent != -1:
                    depth += 1
                    parent = int(hier[parent][3])
                if depth % 2 == 1:
                    continue
            area = cv2.contourArea(cnt)
            if not (self.cfg.ball_hsv.min_area_px <= area <= self.cfg.ball_hsv.max_area_px):
                continue
            perim = cv2.arcLength(cnt, True)
            if perim <= 1e-6:
                continue
            circularity = (4.0 * math.pi * area) / (perim * perim)
            if circularity < self.cfg.ball_hsv.min_circularity:
                continue
            M = cv2.moments(cnt)
            if M["m00"] <= 0:
                continue
            cx = M["m10"] / M["m00"]
            cy = M["m01"] / M["m00"]
            score = area * circularity
            if score > best_score:
                best_score = score
                best = BallDetection(
                    found=True,
                    x_px=cx,
                    y_px=cy,
                    x_mm=cx * self.cfg.board.mm_per_px,
                    y_mm=cy * self.cfg.board.mm_per_px,
                    area_px=area,
                    circularity=circularity,
                )

        if best is None:
            return BallDetection(found=False), mask
        return best, mask


def save_image_unicode(path: Union[str, Path], image: np.ndarray) -> bool:
    """Write an OpenCV image to disk safely on Windows paths containing non-ASCII characters."""
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    ext = out.suffix or ".png"
    ok, buf = cv2.imencode(ext, image)
    if not ok:
        return False
    out.write_bytes(buf.tobytes())
    return True
