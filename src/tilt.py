"""Absolute plate tilt from four freshly detected camera markers."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

from .config import BoardConfig, DEFAULT_CONFIG_PATH


DEFAULT_TILT_CALIBRATION_PATH = DEFAULT_CONFIG_PATH.with_name("tilt_calibration.json")
MAX_HELD_OUT_ERROR_DEG = 0.5


def slopes(reference: np.ndarray, corners: np.ndarray, board: BoardConfig) -> np.ndarray:
    """Return small-angle roll/pitch divided by effective height (1/mm)."""
    w, h = board.width_mm / 2.0, board.height_mm / 2.0
    xy = np.float32([[-w, -h], [w, -h], [w, h], [-w, h]])
    to_reference = cv2.getPerspectiveTransform(np.float32(reference), xy)
    current = cv2.getPerspectiveTransform(xy, np.float32(corners))
    projective = (to_reference @ current)[2]
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.array([-projective[1], projective[0]]) / projective[2]


class TiltEstimator:
    def __init__(self, board: BoardConfig, path: Path = DEFAULT_TILT_CALIBRATION_PATH) -> None:
        self.board = board
        self._error = None
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            self.reference = np.asarray(data["reference_corners_px"], dtype=np.float32)
            self.height = float(data["effective_height_mm"])
            self.offset = np.asarray(data["level_offset_deg"], dtype=float)
            self.frame_size = tuple(data["frame_size"])
            errors = np.asarray(data["held_out_error_deg"], dtype=float)
            if (
                self.reference.shape != (4, 2)
                or not np.isfinite(self.reference).all()
                or not cv2.isContourConvex(self.reference)
                or cv2.contourArea(self.reference) <= 0.0
                or not np.isfinite(self.height)
                or self.height <= 0.0
                or self.offset.shape != (2,)
                or not np.isfinite(self.offset).all()
                or len(self.frame_size) != 2
                or any(type(n) is not int or n <= 0 for n in self.frame_size)
                or errors.shape != (3, 2)
                or not ((errors >= 0.0) & (errors <= MAX_HELD_OUT_ERROR_DEG)).all()
                or any(not isinstance(data[key], str) or not data[key] for key in ("timestamp", "source_csv"))
            ):
                raise ValueError("Invalid tilt calibration values")
        except FileNotFoundError:
            self._error = "No tilt calibration file"
        except (OSError, ValueError, TypeError, KeyError, OverflowError):
            self._error = "Invalid tilt calibration file"

    def status(self, frame_size: tuple[int, int]) -> str | None:
        """Return the reason tilt is unavailable, or None for a usable calibration."""
        if self._error:
            return self._error
        if frame_size != self.frame_size:
            w, h = self.frame_size
            return f"Tilt calibration requires {w}x{h}"
        return None

    def measure(self, corners: np.ndarray) -> tuple[float, float] | None:
        """Measure absolute roll/pitch from ordered corners of a size-matched frame."""
        if self._error:
            return None
        roll, pitch = np.degrees(self.height * slopes(self.reference, corners, self.board)) + self.offset
        if np.isfinite([roll, pitch]).all():
            return float(roll), float(pitch)
        return None
