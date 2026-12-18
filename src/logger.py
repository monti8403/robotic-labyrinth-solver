"""Real experimental CSV latency and closed-loop telemetry profiler for Delivery 3.

Timing column definitions (PC clock):
- t_s: reader-thread cap.read() start relative to run start (t_s + t_capture_ms/1000 = frame arrival in PC RAM)
- t_capture_ms: cap.read() blocking wait in ThreadedCamera (NOT optical camera latency)
- t_queue_ms: thread handoff wait from frame arrival in RAM to main-loop pickup
- t_rectify_ms, t_ball_ms, t_filter_ms, t_control_ms, t_uart_write_ms: per-stage PC timings
- t_proc_ms: pure PC processing time from pickup to UART write
- t_frame_to_cmd_ms: true PC latency from frame arrival in RAM to UART write (t_queue_ms + t_proc_ms)
- t_total_pc_ms: total elapsed time from cap.read() start to UART write (t_s + t_total_pc_ms/1000 = UART write time)
- uart_ack_rtt_ms: bounded post-send hardware ACK RTT (for EnricoESP32Actuator)
- t_optical_ms: phone capture timestamp to decoded frame on PC (-1 when unavailable)
"""

from __future__ import annotations

import csv
from datetime import datetime
from pathlib import Path
from typing import Dict, List

import numpy as np


CSV_COLUMNS = [
    "t_s",
    "dt_ms",
    "t_capture_ms",
    "t_queue_ms",
    "t_rectify_ms",
    "t_ball_ms",
    "t_filter_ms",
    "t_control_ms",
    "t_uart_write_ms",
    "t_proc_ms",
    "t_frame_to_cmd_ms",
    "t_total_pc_ms",
    "uart_ack_rtt_ms",
    "ball_found",
    "x_raw_mm",
    "y_raw_mm",
    "x_filt_mm",
    "y_filt_mm",
    "vx_mm_s",
    "vy_mm_s",
    "wp_idx",
    "wp_x_mm",
    "wp_y_mm",
    "roll_cmd_deg",
    "pitch_cmd_deg",
    "failsafe",
    # Self-describing run metadata (Enrico Instruction 0 + goal/trim reproducibility)
    "controller_mode",
    "use_carrot",
    "kp",
    "ki",
    "kd",
    "integral_limit",
    "backlash_roll_deg",
    "backlash_pitch_deg",
    "backlash_hysteresis_deg",
    "backlash_ramp_deg",
    "cascade_v_max_mm_s",
    "lookahead_mm",
    "goal_reached",
    "has_path_los",
    "replan_event",
    "goal_x_mm",
    "goal_y_mm",
    "roll_trim_deg",
    "pitch_trim_deg",
    "stiction_ff_deg",
    "path_frame_control",
    "rolling_ff_deg",
    "u_along",
    "u_cross",
    "stall_boost",
    "filter_mode",
    "t_optical_ms",
    "tilt_valid",
    "roll_meas_deg",
    "pitch_meas_deg",
    "roll_ref_deg",
    "pitch_ref_deg",
    "tilt_corr_roll_deg",
    "tilt_corr_pitch_deg",
    "tilt_feedback",
    "unstick_state",
    "unstick_amp_deg",
    "cmd_sent",
    "relative_phase",
    "level_roll_deg",
    "level_pitch_deg",
    "level_sd_roll_deg",
    "level_sd_pitch_deg",
    "aim_x_mm",
    "aim_y_mm",
    "v_ref_mm_s",
    "relative_predict",
]


class RunLogger:
    def __init__(self, logs_dir: Path | str, prefix: str = "run") -> None:
        self.logs_dir = Path(logs_dir)
        self.logs_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = self.logs_dir / f"{prefix}_{stamp}.csv"
        self._fp = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._fp, fieldnames=CSV_COLUMNS)
        self._writer.writeheader()
        self._samples: Dict[str, List[float]] = {
            k: []
            for k in (
                "dt_ms",
                "t_capture_ms",
                "t_queue_ms",
                "t_rectify_ms",
                "t_ball_ms",
                "t_filter_ms",
                "t_control_ms",
                "t_uart_write_ms",
                "t_proc_ms",
                "t_frame_to_cmd_ms",
                "t_total_pc_ms",
                "uart_ack_rtt_ms",
                "t_optical_ms",
            )
        }

    def log(self, row: Dict[str, float | int | str]) -> None:
        self._writer.writerow(row)
        for k in self._samples:
            val = row.get(k, -1.0)
            if isinstance(val, (int, float)) and val >= 0.0:
                self._samples[k].append(float(val))

    def close_and_summarize(self) -> str:
        self._fp.close()
        lines = [f"\n=== Experimental Latency Benchmark ({self.csv_path.name}) ==="]
        lines.append(f"{'Stage':<20} {'N':>6} {'Mean [ms]':>10} {'Std [ms]':>10} {'P95 [ms]':>10} {'Max [ms]':>10}")
        lines.append("-" * 70)
        for k, vals in self._samples.items():
            if not vals:
                continue
            arr = np.asarray(vals, dtype=np.float64)
            lines.append(
                f"{k:<20} {len(arr):>6} {arr.mean():>10.2f} {arr.std():>10.2f} "
                f"{np.percentile(arr, 95):>10.2f} {arr.max():>10.2f}"
            )
        if self._samples["dt_ms"]:
            mean_dt = float(np.mean(self._samples["dt_ms"]))
            if mean_dt > 0.0:
                fps = 1000.0 / mean_dt
                lines.append(f"Effective Measured FPS: {fps:.2f} Hz")
        lines.append(
            "Note: t_capture_ms = cap.read() wait (not optical latency); "
            "t_frame_to_cmd_ms = RAM-arrival-to-UART latency; "
            "uart_ack_rtt_ms = bounded post-send ACK RTT."
        )
        summary = "\n".join(lines)
        print(summary)
        return summary
