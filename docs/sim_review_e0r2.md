# Technical Review of MATLAB Simulation `e0r2` & Next Bench Action Plan

> **Author:** Lorenzo Montineri (`exp/2026-12-02-paper-maze-e2e`)  
> **Reviewed Target:** Enrico Ganora's `origin/exp/2026-12-02-pid-simulation` (`hardware/simulation/simulazione_labirinto_e0r2.m` & `README.md`, commit `643adcf`)  
> **Status:** Shared team reference for the next hardware bench session (M3 / M4 & MATLAB `e0r3` retune).

---

## 1. Key Findings from `e0r2` Review

1. **Mechanical & Control Model Parity:** The MATLAB model accurately reproduces Contract B kinematics (within `4.8e-5°` of firmware), integer `µs` quantization, `20 ms` PWM period, `2°` peak-to-peak backlash, and `src/control.py` (`SingleAxisPID`, `FirstOrderLowPassFilter`, `WaypointManager`, trim, and `±6°` clamp).
2. **Root Cause of Baseline Instability Confirmed:** In `docs/bench_data/closedloop_enrico_20261202_190233.csv`, the ball reverses acceleration **`231 ms`** after command sign reversal. Reproducing this in `e0r2` required **`~150 ms` camera latency**, making the baseline `0.18 / 0.01 / 0.12` unstable. At **`50 ms`** camera latency, a simple PD (`kp=0.08, ki=0, kd=0.10`) completes the path within the `5.5 mm` corridor margin.
3. **Important Timeline Note (`ThreadedCamera`):** The `2026-12-02` CSV used to calibrate `latCam = 150 ms` was recorded **before** commit `c4dec75` (2026-12-03), which introduced `ThreadedCamera` (non-blocking reader keeping only the latest frame). Part of the driver-buffer latency may already be reduced, and must be re-measured immediately on the bench.
4. **Remaining Camera Latency & Motion Blur Sources (`src/main.py:open_camera`):**
   - `CAP_PROP_BUFFERSIZE = 1` is not yet set, and `MJPG` vs default `YUY2` has not been benchmarked on `GENERAL WEBCAM`.
   - `auto_exposure = true` in `config/system_config.json` increases exposure time under indoor lighting, locking FPS at `~20 Hz` and causing motion blur when the ball accelerates (likely contributing to `ball_found = 359 / 1,457` frames = `24.6%`).
5. **Asymmetric Saturation from `roll_trim_deg = +2.0°`:** Because `roll_trim_deg` is added *before* the `±6.0°` clamp in `src/control.py`, `+2.0°` leaves only `4.0°` of usable authority toward `+roll` (vs `8.0°` toward `-roll`). Re-centering `NEUTRO_US` in firmware (or horn alignment) restores symmetric `±6.0°` travel.
6. **Likely Explanation for `x` Coupling & `e0r3` Sweep Range:**
   - In `docs/bench_data/stiction_summary.json`, `+PITCH (+0.2°)` produced `dx=-3.0, dy=-5.9 mm` and `-ROLL (-0.4°)` produced `dx=-4.5, dy=-4.1 mm`. Likely causes: uneven taped paper sheet and/or orthogonal axis still at nominal zero before trim during the single-axis breakaway sweep.
   - In `f4_scostamento.png`, the valid `50 ms` PD (`kp=0.08, kd=0.10`) lies on the upper boundary of the swept `kd` grid (`0..0.10`). Once new bench data are available, `e0r3` should extend `kd > 0.10` (and optionally test small `ki`).
7. **Simulation Scope Decision:** Unity simulation was evaluated and **dropped** — PhysX does not model backlash, `50–150 ms` transport delay, PWM quantization, or hollow-sphere inertia, so duplicating simulation there would add overhead without improving PID tuning over MATLAB `e0r2/e0r3` + real bench validation.

---

## 2. Next Bench Session Checklist (Priority Order)

1. **Measure Real Optical Camera Latency (`~5 min`):** Run `python tools/measure_cam_latency.py --camera 1` (post-`ThreadedCamera`) and record the exact `ms` in `docs/test_log.md`. Test `CAP_PROP_BUFFERSIZE = 1`, `MJPG`, and manual exposure if latency remains `> 60 ms` or motion blur persists.
2. **Measure Backlash Per Axis & X-Coupling (`~5 min`):** With servos armed and stationary at neutral, measure mechanical play on **roll** and **pitch** separately; then command a pure roll step relative to trim on a flat surface to check X deviation.
3. **Remove Paper & Re-center `NEUTRO_US` (`~10 min`):** Move M3 testing directly onto flat MDF (ideally with the final solid steel/glass ball instead of the 14 mm hollow plastic ball on paper) and re-center `NEUTRO_US` in `e0r2` to eliminate `roll_trim_deg = +2.0°`.
4. **Verify Tracking (`>98%`) & Run Clean M3 (`~10 min`):** Run `python -m src.main --camera 1 --backend enrico --port COM7 --open-plate` starting from Enrico's conservative PD (`kp=0.08, ki=0.0, kd=0.07`) and archive the clean CSV for MATLAB `e0r3` retuning (`kd > 0.10`).
5. **M4 & Delivery 3:** Validate retuned gains on full maze traversal, mount final matte-black walls (`wall_mode="otsu"`) + 4 blue markers, run at least 2 modular maze layouts for generalization, and record demo videos + Delivery 3 English PDF.
