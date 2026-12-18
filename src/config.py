"""Configuration dataclasses and JSON persistence."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import List, Optional


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "system_config.json"


@dataclass
class CameraConfig:
    index: int = 0
    width: int = 1280
    height: int = 720
    fps: int = 30
    use_dshow: bool = True
    auto_exposure: bool = False
    exposure: float = -6.0
    camera_matrix: Optional[List[List[float]]] = None
    dist_coeffs: Optional[List[float]] = None
    source: str = "webcam"  # "webcam" | "phone_usb" | "phone_wifi"
    phone_address: str = ""
    phone_format: str = "1440x1080@60"
    phone_stabilization: str = "off"
    phone_lens: str = "wide"


@dataclass
class BoardConfig:
    board_mm: float = 200.0
    board_width_mm: Optional[float] = None
    board_height_mm: Optional[float] = None
    rectified_px: int = 500
    manual_corners_px: Optional[List[List[float]]] = None
    cached_homography: Optional[List[List[float]]] = None
    dynamic_homography: bool = True

    @property
    def width_mm(self) -> float:
        return float(self.board_width_mm) if self.board_width_mm is not None else float(self.board_mm)

    @property
    def height_mm(self) -> float:
        return float(self.board_height_mm) if self.board_height_mm is not None else float(self.board_mm)

    @property
    def rectified_w_px(self) -> int:
        return int(self.rectified_px)

    @property
    def rectified_h_px(self) -> int:
        return max(1, int(round(self.rectified_px * (self.height_mm / self.width_mm))))

    @property
    def mm_per_px(self) -> float:
        return self.width_mm / float(self.rectified_w_px)

    @property
    def px_per_mm(self) -> float:
        return float(self.rectified_w_px) / self.width_mm


@dataclass
class HSVRangeConfig:
    h_low: int = 95
    h_high: int = 130
    s_low: int = 100
    s_high: int = 255
    v_low: int = 70
    v_high: int = 255
    min_area_px: int = 60
    max_area_px: int = 15000
    min_circularity: float = 0.45


@dataclass
class MazeConfig:
    wall_mode: str = "otsu"  # "otsu" | "adaptive" | "hsv" | "manual_thresh"
    manual_gray_thresh: int = 95
    adaptive_block_size: int = 31
    adaptive_c: int = 10
    morph_close_px: int = 5
    ball_radius_mm: float = 8.0
    safety_margin_mm: float = 1.0
    grid_size: int = 100
    close_outer_border: bool = False
    wall_hsv: HSVRangeConfig = field(
        default_factory=lambda: HSVRangeConfig(
            h_low=75,
            h_high=110,
            s_low=60,
            s_high=255,
            v_low=70,
            v_high=255,
            min_area_px=20,
            max_area_px=200000,
            min_circularity=0.0,
        )
    )


@dataclass
class FilterConfig:
    lpf_cutoff_hz: float = 4.5
    max_jump_mm: float = 25.0
    mode: str = "ema"  # "ema" | "kalman"
    kalman_sigma_r_mm: float = 0.03
    kalman_sigma_a_mm_s2: float = 50.0


@dataclass
class PlannerConfig:
    edt_weight: float = 3.0
    los_min_clearance_mm: float = 2.0
    acceptance_radius_mm: float = 8.0
    use_carrot: bool = True
    lookahead_mm: float = 32.0
    goal_xy_mm: List[float] = field(default_factory=lambda: [180.0, 180.0])


@dataclass
class ControlConfig:
    kp: float = 0.18
    ki: float = 0.01
    kd: float = 0.12
    tilt_max_deg: float = 6.0
    integral_limit: float = 25.0
    integral_deadband_mm: float = 0.0
    invert_x: bool = False
    invert_y: bool = False
    swap_xy: bool = False
    roll_trim_deg: float = 0.0
    pitch_trim_deg: float = 0.0
    backlash_roll_deg: float = 0.0
    backlash_pitch_deg: float = 0.0
    backlash_hysteresis_deg: float = 0.15
    backlash_ramp_deg: float = 0.0
    controller_mode: str = "classic_pid"  # "classic_pid" | "smooth_pid" | "cascade_vel"
    cascade_v_max_mm_s: float = 45.0
    stiction_ff_deg: float = 0.0
    path_frame_control: bool = False
    v_min_mm_s: float = 20.0
    rolling_ff_deg: float = 0.0
    cross_deadband_mm: float = 4.0
    goal_brake_zone_mm: float = 35.0
    geofence_margin_mm: float = 25.0
    failsafe_timeout_ms: float = 500.0
    tilt_ki_per_s: float = 2.0
    tilt_correction_limit_deg: float = 2.0
    tilt_deadzone_deg: float = 0.3
    tilt_ref_delay_s: float = 0.12
    unstick_pulses: bool = False
    unstick_amplitudes_deg: List[float] = field(default_factory=lambda: [3.0, 4.0, 5.0])
    unstick_observe_deg: float = 1.0
    unstick_pulse_s: float = 0.2
    unstick_observe_s: float = 0.3
    unstick_anchor_mm: float = 1.0
    unstick_stall_s: float = 0.3
    unstick_release_mm: float = 1.5
    unstick_max_failures: int = 0  # 0 = unlimited; >0 stops pulses at same spot (safety)
    overspeed_brake_mm_s: float = 140.0
    goal_park_speed_mm_s: float = 25.0
    relative_mode: bool = False
    relative_speed_mm_s: float = 60.0
    relative_start_xy_mm: Optional[List[float]] = None
    relative_delay_s: float = 0.18
    relative_predict: bool = False  # act on the velocity the commands already sent will produce
    relative_play_deg: List[float] = field(default_factory=lambda: [2.26, 2.99])
    relative_track_deg_s: float = 0.1

    def __post_init__(self) -> None:
        if not math.isfinite(self.relative_speed_mm_s) or self.relative_speed_mm_s <= 0.0:
            raise ValueError("Relative speed must be finite and positive")
        for values in (self.relative_start_xy_mm, self.relative_play_deg):
            if values is not None and (len(values) != 2 or not all(math.isfinite(v) and v >= 0 for v in values)):
                raise ValueError("Relative start and play each require two finite nonnegative values")
        if self.relative_play_deg is None or not all(math.isfinite(v) and v >= 0 for v in (
            self.relative_delay_s, self.relative_track_deg_s,
        )):
            raise ValueError("Relative model parameters must be finite and nonnegative")
        if not self.unstick_amplitudes_deg or not all(
            math.isfinite(amplitude) and amplitude > 0.0 for amplitude in self.unstick_amplitudes_deg
        ):
            raise ValueError("unstick_amplitudes_deg must contain finite positive amplitudes")
        if not all(math.isfinite(value) and value > 0.0 for value in (
            self.unstick_pulse_s, self.unstick_observe_s, self.unstick_stall_s,
            self.unstick_anchor_mm, self.unstick_release_mm,
        )):
            raise ValueError("Unstick durations and distances must be finite and positive")
        if not math.isfinite(self.unstick_observe_deg) or self.unstick_observe_deg < 0.0:
            raise ValueError("Unstick observe amplitude must be finite and nonnegative")
        if not all(math.isfinite(value) and value >= 0.0 for value in (
            self.tilt_ki_per_s, self.tilt_correction_limit_deg, self.tilt_deadzone_deg, self.tilt_ref_delay_s,
        )):
            raise ValueError("Tilt feedback tuning values must be finite and nonnegative")


@dataclass
class ActuatorConfig:
    backend: str = "enrico"  # "enrico" | "zephyr" | "mock"
    port: str = "COM3"
    baud: int = 115200
    use_seq_ack: bool = True


@dataclass
class SystemConfig:
    camera: CameraConfig = field(default_factory=CameraConfig)
    board: BoardConfig = field(default_factory=BoardConfig)
    marker_hsv: HSVRangeConfig = field(default_factory=HSVRangeConfig)
    ball_hsv: HSVRangeConfig = field(
        default_factory=lambda: HSVRangeConfig(
            h_low=165, h_high=12, s_low=110, s_high=255, v_low=70, v_high=255, min_area_px=80, max_area_px=6000
        )
    )
    maze: MazeConfig = field(default_factory=MazeConfig)
    filter: FilterConfig = field(default_factory=FilterConfig)
    planner: PlannerConfig = field(default_factory=PlannerConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    actuator: ActuatorConfig = field(default_factory=ActuatorConfig)

    @classmethod
    def load(cls, path: Path | str = DEFAULT_CONFIG_PATH) -> "SystemConfig":
        p = Path(path)
        if not p.exists():
            cfg = cls()
            cfg.save(p)
            return cfg
        raw = json.loads(p.read_text(encoding="utf-8"))
        maze_raw = dict(raw.get("maze", {}))
        wall_hsv_raw = maze_raw.pop("wall_hsv", None)
        maze_cfg = (
            MazeConfig(**maze_raw, wall_hsv=HSVRangeConfig(**wall_hsv_raw))
            if isinstance(wall_hsv_raw, dict)
            else MazeConfig(**maze_raw)
        )
        return cls(
            camera=CameraConfig(**raw.get("camera", {})),
            board=BoardConfig(**raw.get("board", {})),
            marker_hsv=HSVRangeConfig(**raw.get("marker_hsv", {})),
            ball_hsv=HSVRangeConfig(**raw.get("ball_hsv", {})),
            maze=maze_cfg,
            filter=FilterConfig(**raw.get("filter", {})),
            planner=PlannerConfig(**raw.get("planner", {})),
            control=ControlConfig(**raw.get("control", {})),
            actuator=ActuatorConfig(**raw.get("actuator", {})),
        )

    def save(self, path: Path | str = DEFAULT_CONFIG_PATH) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(asdict(self), indent=2), encoding="utf-8")
