# Experimental Test Log & Hardware Calibration Diary

Use this log to record every physical measurement, hardware parameter, failure mode, and experimental benchmark. These raw numbers feed directly into **Delivery 3** (replacing all Delivery 2 estimates) and the weekly project *Actas*.

---

## Session 1 — 2026-11-28 (Pre-Integration Bench: Servos, Limits & USB Webcam)

### 1.1 ESP32 + Servo Calibration (Firmware `Labirinto_ESP32 e0r2`)
*Procedure reference: `firmware/enrico_esp32_e0r0/Design_firmware_e0r0.md` §8*

| Parameter | Servo 0 (X / Pitch side) | Servo 1 (Y / Roll side) | Notes |
| :--- | :--- | :--- | :--- |
| Serial Port (COM) | `COM7` (Lorenzo PC) / `COM3` (Enrico PC) | `COM7` (Lorenzo PC) / `COM3` (Enrico PC) | CP210x USB-UART bridge |
| GPIO Pin Verified | `25` (confirmed X / Servo 0) | `26` (confirmed Y / Servo 1) | Confirmed live |
| `NEUTRO_US` (level board) | `1456 µs` | `1558 µs` | Measured on mounted flat platform (`e0r2`) |
| `US_PER_GRADO` | `11.1 µs/deg` (provisional) | `11.1 µs/deg` (provisional) | From `~45° / 500 µs` sweep |
| `VERSO` (+1 / -1) | `-1` | `-1` | Increasing µs moves horn tip DOWN |
| `MIN_US` (safe limit) | `1000 µs` | `1000 µs` | Full `1000–2000 µs` clear of mechanical limits on mounted platform |
| `MAX_US` (safe limit) | `2000 µs` | `2000 µs` | Full `1000–2000 µs` clear of mechanical limits on mounted platform |
| Safe `TILT_MAX_DEG` | `6.0°` | `6.0°` | `±6°` requires `~±350 µs` (`[1106..1806]`, `[1208..1908]`), safely inside `[1000..2000]` |
| `--prova` Protocol Check | **8/8 PASS** (`e0r2`, `COM7`) | — | Run with servos OFF (SW1 open); `e0r0` was 7/8 PASS (see 1.1.1) |

#### 1.1.1 Bench findings — 2026-11-28 (Enrico, `e0r0` baseline)

**Setup.** `Labirinto_ESP32 e0r0` flashed with arduino-cli 1.2.0, core `esp32:esp32` 3.3.12, board `esp32doit-devkit-v1` (upload hash verified). Servos mounted in their brackets with horns, platform detached so that the horns move freely. Philips 5.5 V / 1.5 A supply through SW1.

**Protocol check (servos OFF).** Steps 1–3 and 5–8 PASS (boot stopped, `ERR FERMO`, `OK A`, `ERR NOCAL`, malformed lines rejected, watchdog, `OK P`). Step 4 FAIL: after 1.5 s of `S 2500 1500 7` the last `TEL` reports `us=1850,1500` instead of `2000,1500`.

**`ledcWrite` blocks ~40 ms (measured, issue #1).** With `firmware/enrico_esp32_e0r0/diagnostics/Misura_ledcWrite/Misura_ledcWrite.ino`, the first `ledcWrite()` of each pair takes 39 889–40 024 µs and the second one 5 µs. This holds for every configuration tried: both pin orders, channels 0/1, 2/4 and 8/9 (low-speed group). Consequences measured on `e0r0` with `diagnostics/misura_rampa.py` (PC timestamps, ~16 ms Windows granularity):

| Quantity | Specified | Measured |
| :--- | ---: | ---: |
| Control step | 20 ms | ~40 ms (inferred: +30 µs per `TEL` with 10 µs/step) |
| `TEL` period | 100 ms | ~120 ms (22 intervals over 2.64 s) |
| Ramp speed | 500 µs/s | ~250 µs/s (1520 → 2000 µs in 1.92 s) |

**Direction-dependent neutral (observed, issue #2).** With the same command (`TEL us=1500,1500`), coming from 2000 µs the horn reaches the centre, while coming from 1000 µs it stops about 100 µs short. Same behaviour on both servos. This was observed by eye and not instrumented; its size in degrees is unknown because `US_PER_GRADO` is not measured yet. The holding buzz at rest is expected for a digital servo.

**MG945 reference data** (TowerPro product page, https://towerpro.com.tw/product/mg945/, read 2026-11-28): digital, metal gears, dead band width 1 µs, 0.23 s/60° at 4.8 V and 0.2 s/60° at 6.0 V, 4.8–6.6 V, 10 mA idle / 170 mA no-load / 1200 mA stall. No pulse-width range or total travel is given.

**Resolution (`e0r2`):** Issue #1 fixed via non-blocking ESP-IDF `driver/ledc.h` (`ledc_set_duty`/`ledc_update_duty`, write-on-change); Issue #2 fixed via direct-step command application in `S` and `T` modes (gentle ramp kept on watchdog only).

#### 1.1.2 Host Integration & ACK Latency Benchmark (Lorenzo, `COM7`, SW1 OPEN)
Verified `src/actuator.py` (`EnricoESP32Actuator`) against live `Labirinto_ESP32 e0r0` (`gpio=25,26`, `neutro=1500,1500`, `tarato=0`, `ik_ok=1`) at 20 Hz command rate (`50 ms` send interval, servos unpowered). Cross-references Enrico's `exp/2026-11-28-servo-bench` (`f2dad66`) finding that `ledcWrite()` blocks ~40 ms on ESP32 Arduino core 3.3.12 (`board_ms` step deltas observed at `40–80 ms`):

| Phase (`seq` ACK) | N | Mean RTT [ms] | Std [ms] | P95 RTT [ms] | Max RTT [ms] | `board_ms` Delta Range [ms] |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| Steady (`1500, 1500`) | 60 | 62.62 | 11.47 | 80.32 | 82.48 | mean `50.85` (`40–80`) |
| Ramping (`1500 -> 1520`) | 15 | 65.08 | 11.48 | 82.21 | 83.91 | mean `51.43` (`40–80`) |

**Live Servo Motion Check (SW1 CLOSED, free horns):**
- Confirmed `Servo 0 = GPIO25` (X) and `Servo 1 = GPIO26` (Y).
- Under `e0r0`'s `10 µs/step` ramp, static friction causes breakaway only after ~`150–170 µs` (`~1–2°` initial jump), whereas direct jumps move cleanly and a full `+500 µs` sweep (`1500 -> 2000 µs`) produces `~40–45°` horn rotation (`~11.1 µs/deg`). This confirms PWM scaling is healthy and directly validates `e0r2`.

#### 1.1.3 Mounted Flat-Platform Tilt & Full `±6.0°` Envelope Verification (`e0r2`, `COM7`, SW1 CLOSED)
- **`e0r2` SW1-OPEN ACK Benchmark (`N=60` steady / `N=15` stepping @ 20 Hz):** `4.07 ms` steady / `3.86 ms` stepping (`board_ms` deltas `50–52 ms`), **--prova 8/8 PASS**.
- **`±3.0°` Step + Circular Test (`tools/test_platform_motion.py`, N=314):**
  - Sign convention confirmed (`Roll+` raises Y side, `Pitch+` lowers X side).
  - Step transitions showed initial jerk/steppiness, whereas continuous circular motion smoothed out noticeably.
- **Smooth Cosine-Eased Full `±6.0°` Envelope Test (`tools/test_max_tilt_envelope.py`, 8 extreme poses + 5.0 s circle @ 20 Hz):**
  - **True `ACK` RTT (`N=474`)**: mean **`4.60 ms`**, std `1.14 ms`, p95 `6.59 ms`, max `11.94 ms`.
  - **Applied PWM ranges**: Servo 0 (X) `[1114, 1799] µs`, Servo 1 (Y) `[1210, 1908] µs` (well inside `[1000, 2000]`).
  - **Telemetry flags**: `clip_us=0`, `clip_tilt=0`, `irr=0`, `wd=0` → **`OR-02 / PR-07 ±6.0° Envelope: PASS`**.
  - *(Note: true level spirit/inclinometer check at `Neutral (0,0)` to be double-checked once board & maze walls are mounted.)*

### 1.2 Physical Board & Maze Measurements
| Dimension | Measured Value [mm] | Notes |
| :--- | :--- | :--- |
| Platform outer size | 220 × 220 | 6 mm fibreboard |
| Corner markers center-to-center distance | 208 × 197 | Hand-drawn red squares on taped white paper (`500×474 px` isotropic rectification) |
| Maze wall thickness & height | Drawn (`~3–5 mm` stroke) | Cyan highlighter on white paper (`wall_mode="hsv"`), zero physical wall height for baseline test |
| Narrowest corridor width | ~29–33 | Estimated from rectified `208×197 mm` EDT (`~7.5–9.5 mm` lateral clearance per side for 14 mm ball) |
| Ball diameter & material/color | 14.0 mm, black hollow plastic | Lightweight hollow shell → inertia factor $3/5$ |

### 1.3 USB Webcam Bench Verification
| Metric | Measured Value | Notes |
| :--- | :--- | :--- |
| Camera model & index | `GENERAL WEBCAM` (`VID_1B3F&PID_2002`), index `1`, `CAP_DSHOW` | Index `0` is laptop built-in webcam (29.9 FPS). `CAP_MSMF` hangs on Cam 1 -> must use `CAP_DSHOW` |
| Resolution & measured FPS | `1280×720 @ 20.38 FPS` (`N=45`, `bright=139.0`) | Frame interval: mean `48.90 ms`, p95 `60.39 ms`, max `63.86 ms`. Hardware USB cap ~20 Hz (matches 50 ms servo cadence; PID & LPF use real `dt_s`) |
| Visual barrel distortion check | Very low (straight ceiling edges) | Pure 2D projective homography `H` sufficient; re-verify once mounted over board |
| Marker HSV range `[H,S,V]` | TBD | Calibrated under lab lighting |
| Ball HSV range `[H,S,V]` | TBD | Calibrated with real ball or stand-in object |

---

## Session 2 — 2026-12-02 (Paper-Maze M1 Dry-Run & Baseline Prep for MATLAB)
- **M1 Dry-Run Timing Breakdown (`logs/closedloop_mock_20261202_173443.csv`, `N = 22,899` frames):**
  - Blocking webcam wait (`t_capture_ms`): mean **`36.54 ms`** (`~20–21 FPS` sustained).
  - Pure PC processing (`t_total_pc_ms - t_capture_ms`: rectify + ball tracking + LPF + PID): mean **`4.16 ms`** (validates the `5 ms` processing assumption in MATLAB; the HUD `PC: ~45 ms` readout includes `cap.read()` wait).
  - Total frame-to-command loop (`t_total_pc_ms`): mean **`40.70 ms`**.
- **Breakaway Stiction & True-Zero Trim (`tools/level_platform.py`, `b` sweep, saved in `docs/bench_data/stiction_summary.json` & `config/system_config.json`):**
  - Raw 4-direction breakaway thresholds (`0.2° / 0.6 s` steps, `6 mm` move threshold): `+ROLL = +4.40°` (`dx=-1.5, dy=+6.2 mm`), `-ROLL = -0.40°` (`dx=-4.5, dy=-4.1 mm`), `+PITCH = +0.20°` (`dx=-3.0, dy=-5.9 mm`), `-PITCH = -2.00°` (`dx=+6.1, dy=-0.7 mm`).
  - Derived half-deadband **stiction**: `roll = 2.40°`, `pitch = 1.10°` (hollow 14 mm plastic ball on paper).
  - Derived true-zero trim: `roll_trim_deg = +2.000°`, `pitch_trim_deg = -0.900°`.
  - Axis signs: `invert_x = true`, `invert_y = true`, `swap_xy = false`.
- **Reconstructed Screenshot A\* Waypoints (`docs/bench_data/screenshot_waypoints.json`):**
  - `[(107.12, 90.48), (105.04, 88.4), (96.72, 80.08), (96.72, 55.12), (88.4, 46.8), (59.28, 42.64), (48.88, 30.16), (40.56, 21.84), (26.0, 21.84), (23.92, 21.84)]` mm (`10` waypoints).
- **First Real Closed-Loop Baseline (`enrico` backend, `COM7`, `kp=0.18, ki=0.01, kd=0.12, tilt_max_deg=6.0`):**
  - End-to-end latency CSV file: [`docs/bench_data/closedloop_enrico_20261202_190233.csv`](./bench_data/closedloop_enrico_20261202_190233.csv) (`N = 1,457` frames, `73.60 s`).
  - Blocking webcam wait (`t_capture_ms`): mean **`40.32 ms`**.
  - Pure PC processing (`t_total_pc_ms - t_capture_ms`): mean **`4.47 ms`**, p95 **`5.53 ms`** (total frame-to-command `t_total_pc_ms` mean **`44.79 ms`**).
  - `uart_ack_rtt_ms` (`N = 1,111`): mean **`50.17 ms`**, p95 **`63.37 ms`** *(reflects next-frame polling cadence in `src/main.py`; true synchronous ESP32 ACK RTT is `4.60 ms` mean per §1.1.3)*.
  - Ball tracking & progression: `ball_found = 359 / 1,457` frames (`failsafe_frames = 1,045`), reached `wp_idx` `1 → 4`.

---

## Session 3 — 2026-12-04 (Smartphone USB-C Camera Evaluation: Samsung S23 + DroidCam v7)
Evaluated replacing `GENERAL WEBCAM` with a Samsung Galaxy S23 connected over USB-C (`adb forward tcp:4747 tcp:4747`, DroidCam Client v7) to assess potential FPS/reliability gains:
- **OpenCV backend:** `CAP_DSHOW` raised an exception on the virtual camera (`index=1`); `CAP_ANY` (`MSMF`) opened cleanly (`src/main.py:open_camera` updated with `CAP_DSHOW -> CAP_ANY` fallback).
- **Sustained frame cadence (`1280×720`, `N=150`):** `24.48 FPS` (`dt_mean = 40.86 ms`, `dt_std = 6.02 ms`, `dt_p95 = 48.89 ms`, `dt_max = 62.12 ms`; initial 90-frame burst `30.15 FPS`).
- **Frame content issue:** `DroidCam Video` (`MSMF`) delivered an empty solid-green YUV buffer (`(0,0,0)` YUV) to OpenCV at both `1280×720` and `640×480` despite `ESTABLISHED` USB/ADB forwarding.
- **Decision:** Retain **`GENERAL WEBCAM`** (`CAP_DSHOW`, `20.38 FPS`, negligible radial distortion, zero setup). The earlier USB hang between scripts was resolved by `ThreadedCamera.stop_and_release()` (`src/ui_tk.py`).
- **2026-12-06 `CAP_DSHOW` codec/buffer check (`index=1`, `N=45`):** Already defaults to `'MJPG'` at `1280×720` (`20.39 FPS`, `dt=49.05 ms`, `p95=60.22 ms`); `CAP_PROP_BUFFERSIZE=1` is ignored (`-1`); hardware caps cadence at `~20.4–20.5 FPS` even at `640×360` (`20.52 FPS`); manual exposure `-5`/`-6` tightens `p95` to `49.63–50.39 ms` *(see Session 4 below: later readback verification showed `CAP_DSHOW` actually ignores exposure writes on this camera).*

---

## Session 4 — 2026-12-07 (Post-`ThreadedCamera` Camera Latency, Exposure Verification & PID Plan)
Camera-only bench session (`GENERAL WEBCAM`, index `1`, `CAP_DSHOW`, `1280×720`, `MJPG`, no ESP32 connected):
- **Steady-State PC Pipeline Timing (`ThreadedCamera` + `VisionPipeline`, `N=45` frames):**
  - Frame cadence: **`20.52 FPS`** (`dt_ms`: mean `48.74 ms`, std `3.37 ms`, p95 `48.73 ms`, max `64.27 ms`).
  - `t_queue_ms` (reader thread → main loop): mean **`0.78 ms`**, std `0.46 ms`, p95 `1.50 ms`, max `1.73 ms`.
  - `t_proc_ms` (`rectify` + `detect_ball`): mean **`4.06 ms`**, std `1.13 ms`, p95 `4.94 ms`, max `10.76 ms`. *(Note: optional per-frame `detect_colored_markers` measured separately at `~7.2 ms` mean / `~9.1 ms` p95.)*
  - `t_frame_to_cmd_ms` (RAM arrival → control output ready): mean **`4.84 ms`**, std `1.26 ms`, p95 `5.86 ms`, max `11.58 ms`.
- **Optical + Display + USB Camera Latency (`tools/measure_cam_latency.py`, post-`ThreadedCamera`, `N=1` probe):**
  - Stopwatch reading: TOP `3695.3 ms`, Captured `3631.9 ms` → **`63.4 ms`** total (includes laptop display scanout latency, implying **`~50–55 ms`** pure optical+USB+decode latency).
  - *Cross-check with Enrico's `exp/2026-12-06-pid-sizing` Step 4 (`D11`):* directly matches Enrico's `L_cam = 61 ms` calibration (`w = 56 °/s`), confirming that the remaining `~45–55 ms` of the `121 ms` total loop delay resides in PWM wait + servo dynamics/backlash rather than camera driver buffering.
- **DirectShow Exposure Override Check (`CAP_DSHOW`, `index=1`):**
  - Readback verified across `CAP_PROP_AUTO_EXPOSURE ∈ {0.0, 0.25, 0.75, 1, 3}` and `CAP_PROP_EXPOSURE ∈ {-2, -5, -6, -7, -8}` (both before and after warm-up): driver always reports `CAP_PROP_AUTO_EXPOSURE = -1.0` and `CAP_PROP_EXPOSURE = -4.0`, and frame brightness remains unchanged (`145.6–147.3`).
  - **Conclusion:** Software manual exposure via OpenCV `CAP_DSHOW` has no effect on `GENERAL WEBCAM`; motion-blur mitigation relies on strong physical lighting over the board and a high-contrast (non-black) ball.

- **Static Homography Tilt-Shift Check (`COM7` + `Camera 1`, `wd=0`, `trim=(+2.0°, -0.9°)`):**
  - Return-to-trim repeatability on unobstructed markers (`TR`, `BR`, `BL`): **`0.1–0.6 mm`**.
  - Apparent rectified shift under static `H0`: `roll +6.0°` (`Δ=+4.0°`) = **`1.4 mm`** mean (`max 2.3 mm` on `TR`); `pitch -6.0°` (`Δ=-5.1°`) = **`+3.6 mm`** mean (`max 4.5 mm`); `pitch +6.0°` (`Δ=+6.9°`) = **`-11.2 mm`** mean (`max 13.9 mm` on `TR`, amplified by off-center camera parallax).
- **Optical `0.1°` Slow-Ramp Stiction & Backlash Validation (`COM7` + `Camera 1`, `cv2.phaseCorrelate`, no ball/phone load, `5.5 V / 1.5 A` PSU):**
  - **Uncompensated baseline:** both axes exhibit discrete stick-slip jumps (`~0.3–0.6°` per step) plus a large reversal deadband: **`~3.1°` on roll** (`+4.0° → +0.9°` flat, then `1.57 px` jump; max upward jump `2.43 px` at `+3.7°`) and **`~2.6–2.9°` on pitch** (`+1.0° → -1.9°` flat, max upward jump `1.34 px` at `+0.2°`), confirmed physically as linkage play between servo horns and plate.
  - **With software `BacklashCompensator` (`backlash_roll_deg=2.0`, `backlash_pitch_deg=1.8`, `backlash_hysteresis_deg=0.15`):** zero over-compensation/chatter at reversal; reversal deadband reduced from **`~3.1° → 1.3°`** on roll (`-58%`) and **`~2.6–2.9° → 0.8°`** on pitch (`-70%`).
- **M3 `--open-plate` Trials (New Solid Polystyrene Black Ball, $K_g \approx 122.3\text{ mm/s}^2/\text{deg}$, paper sheet `208×197 mm`, `COM7` + `Camera 1`):**
  - *Baseline before dropout-hold / HSV fix (`logs/closedloop_enrico_20261207_170255.csv`, `N=6,256`, `0.035/0.0/0.0275`, `backlash=2.0/1.8, hyst=0.15`):* `ball_found = 22.7%` (motion-blur dropouts dropped braking command to trim), `t_proc_ms = 3.58 ms`, `t_frame_to_cmd_ms = 9.05 ms`; high chatter (`188` roll / `202` pitch jumps `>1.5°`).
  - *Run #1 after hold-on-dropout + `ball_hsv` (`v_high=105`, `min_circularity=0.30`) ([`docs/bench_data/closedloop_enrico_20261207_171330.csv`](./bench_data/closedloop_enrico_20261207_171330.csv), `N=2,243`, `110.3 s`, `kp=0.035, ki=0.0, kd=0.0275`, `backlash=1.2/1.0, hyst=0.40`):* **`ball_found = 85.9%`**; post-run MATLAB audit by Enrico (`origin/exp/2026-12-06-pid-sizing`, `ANALISI_banco_0712.md`) proved `PWM` (`uart_ack_rtt_ms >= 0`) was active only during `t = 7.1–70.7 s` (`N = 1,302` active frames, oscillating `~90–110 mm` p2p), whereas the subsequent stationary position at `(125.1, 133.1) mm` occurred after PWM had been disarmed (`t_uart_write_ms = 0`).
  - *Run #2 with integral & higher gain ([`docs/bench_data/closedloop_enrico_20261207_172313.csv`](./bench_data/closedloop_enrico_20261207_172313.csv), `N=837`, `41.5 s`, `kp=0.050, ki=0.006, kd=0.038, integral_limit=200.0`, `backlash=1.6/1.4, hyst=0.35`):* `ball_found = 87.8%`, `PWM ON` during `t = 6.6–36.9 s` (`N = 619` active frames); sustained limit-cycle oscillation (`x=[25.7..165.7] mm`, `y=[42.1..177.1] mm`, `~8%` saturation at `±6°`, period `~1.2 s`, plus isolated false-detection velocity spikes before arming).
  - *Handover for Enrico (`exp/2026-12-06-pid-sizing`):* all curated CSVs archived in `docs/bench_data/` with exact MATLAB update instructions in [`docs/handoff_enrico_20261207.md`](./handoff_enrico_20261207.md).

---

## Session 5 — 2026-12-07 Evening (Blue Spherical Ball M3, MATLAB Step 5 Cross-Check & Control Fixes)
Cross-checked Enrico's final MATLAB/Python Step 5 bench study (`origin/exp/2026-12-06-pid-sizing` commit `2ec64f5`: 432-scenario robustness sweep + >50,000 simulations showing no PID reaches `±5 mm` with `≤5 mm` p2p under `~3°` linkage play + stick-slip; **Option A** predicts `4.4 mm` median error and `~8–9 s` settling within `±8 mm`), switched the bench testbed to a **smooth spherical solid blue ball (`>20 mm` diameter)** with updated homography and `ball_hsv`, implemented 3 software fixes (`src/config.py`, `src/control.py`, `src/vision.py`, `src/main.py`, `tools/run_unit_tests.py` — **13/13 PASS**), and ran 3 continuous closed-loop `--open-plate` M3 validation runs (`COM7` + `Camera 1`, strictly filtered by `uart_ack_rtt_ms >= 0` for active `PWM ON`):

- **Implemented Software Fixes (backward-compatible Contract C):**
  1. **`integral_deadband_mm` (`SingleAxisPID.update`):** holds integral when `|error_mm| < 5.0 mm` (Enrico Step 5 Option A) so `ki = 0.008` does not hunt inside the backlash deadband.
  2. **`BallJumpGate` (`src/vision.py`, `max_jump_mm = 25.0`, `confirm_frames = 2`):** rejects isolated single-frame false-detection jumps (`-Kd·v` saturation spikes) with zero lag while confirming legitimate hand repositioning on 2 consecutive coherent frames.
  3. **Backlash direction retention across failsafe (`DecoupledDualPID.reset(reset_backlash=False)`):** keeps peak/valley backlash compensator direction across vision/geofence failsafe resets in `src/main.py` (full reset only on disarm/`PWM OFF`).

- **Measured M3 `--open-plate` Runs (Blue Spherical Ball, `5.5 V / 1.5 A` PSU):**
  - *Run #3 — Pre-fix Enrico baseline ([`docs/bench_data/closedloop_enrico_20261207_175831.csv`](./bench_data/closedloop_enrico_20261207_175831.csv), `0.025/0.003/0.025`, `intLim=200`, `deadband=0`, `backlash=3.0/3.0, hyst=0.20`, `trim=(2.0°, -0.9°)`):* `PWM ON` `106.3 s` (`N=2,112`, `1,942` active frames, `0` drops after `t=13 s` except `14/1,937` missed frames `0.7%`, saturation `3` roll / `2` pitch frames). Steady Y centered (`ey = -0.1 mm` mean), **steady X offset `ex = -25.2 mm` mean** (`last 20s: ex=-24.9 mm, ey=+1.0 mm, radial median=26.6 mm`) because `ki*intLim = 0.60°` saturated against the stale `-0.9°` pitch trim (measured true level trim: **`roll = +1.92°`, `pitch = +0.28°`**), plus `172/175` `>2°` compensator flips driving a `~40–55 mm` p2p orbit (`T ≈ 1.3 s`).
  - *Run #4 — Post-fix Option A ([`docs/bench_data/closedloop_enrico_20261207_182009.csv`](./bench_data/closedloop_enrico_20261207_182009.csv), `0.025/0.008/0.025`, `intLim=200`, `deadband=5.0`, `backlash=3.2/2.8, hyst=0.20`, `max_jump_mm=25.0`, `trim=(2.0°, -0.9°)`):* `PWM ON` `115.5 s` (`N=2,288`); excluding initial border-target transitions (`t < 58 s` toward `(146.4, 67.8)` where the ball fell twice), the **clean center-target window (`t = 58.0–128.0 s`, `69.9 s`, `N = 1,382` frames)** achieved **`0` lost frames, `0` failsafes, `0` saturations**, centered mean errors **`ex = -0.29 mm` / `ey = -0.61 mm`**, and cut last-20 s median radial error almost in half from `26.6 mm` to **`14.4 mm`** (`std = 11.5 / 9.1 mm`, residual orbit `56.9 / 40.8 mm` p2p, `T ≈ 1.3–1.4 s`, `|vx| <= 252.1 mm/s`). Confirmed true physical level trim: **`roll = +1.84°`, `pitch = +0.28°`**.
  - *Run #5 — Lowered backlash + lowered gain + exact trim ([`docs/bench_data/closedloop_enrico_20261207_182819.csv`](./bench_data/closedloop_enrico_20261207_182819.csv), `0.020/0.006/0.024`, `deadband=5.0`, `backlash=2.6/2.2, hyst=0.25`, `trim=(+1.85°, +0.28°)`):* `PWM ON` **`123.4 s`** (`N=2,445` active frames, **`0` lost, `0` failsafe, `0` saturations**, `|vx| <= 114.3 mm/s`, `|vy| <= 104.1 mm/s`), `ex = +0.3 mm`, `ey = +1.7 mm`, last-20 s radial median **`15.2 mm`**. Reducing backlash below the `~2.8–3.3°` mechanical band caused a ~4 s stick-slip stall near the target (`t = 58.4–65 s`, `ey ≈ +9.0–9.3 mm`) followed by a breakaway kick when the integral ramped past static friction.
- **Experimental Hardware Conclusion & Next Hardware Requirements:**
  - Runs #3–#5 experimentally confirm Enrico's >50k-sim conclusion: software/vision is rock-solid (`2+ min` zero-drop/zero-failsafe tracking, `<1 mm` mean centering, `14.4 mm` median error under Option A), and remaining `~40–55 mm` p2p hunting vs stick-slip stalls is strictly bounded by today's **`~2.8–3.3°` linkage play + `5.5 V / 1.5 A` PSU under-current**. Restored best config in `config/system_config.json` (**Option A `0.025/0.008/0.025` + `deadband=5.0` + `backlash=3.2/2.8, hyst=0.20` + exact measured trim `+1.85° / +0.28°`**).
  - *Next hardware steps before M4 labyrinth runs:* (1) upgrade PSU from `1.5 A` to **`≥ 3 A`**; (2) tighten pushrod linkage play (`~3° → <0.5°`); (3) build final cardboard/MDF board with matte-black wall tops (`wall_mode="otsu"`), `38–42 mm` corridors for the `>20 mm` blue ball (`maze.ball_radius_mm` updated to `10.5–11.0 mm`), and tightened blue `ball_hsv` hue/saturation bounds so walls/shadows cannot match `ball_hsv`.

---

## Session 6 — 2026-12-13 (Post-Shimming Phone Backlash/Trim/Gain Characterization & Real Ball Radius)
Merged Enrico's `exp/2026-12-13-phone-backlash` (`7efbc1e`: real caliper ball radius `maze.ball_radius_mm = 10.05`, Ø `20.1 mm`, `4.35 g` → `1.02 g/cm³` solid sphere confirming $K_g = 5/7\,g$; plus `tools/measure_backlash_phone.py`). Hardened `tools/measure_backlash_phone.py` for iPhone Wi-Fi power-save latency (`~820 ms` single-request spikes observed on `http://192.168.1.134`): added 5-attempt HTTP retry (`timeout=3.0 s`) and a thread-safe `50 ms` ESP32 watchdog keepalive thread so slow Wi-Fi packets never abort the sweep or trigger ESP32 `WD`.

- **Phone Accelerometer Staircase Measurement (`phyphox` *Acceleration with g*, iPhone `http://192.168.1.134`, `COM7`, `--span 3.0 --step 0.1 --settle 0.4 --sample 0.3`, 183 steps/axis, 180° phone-flip bias removal: `bias x/y = +0.52° / +1.57°`):**
  - **Roll:** `backlash_roll_deg = 2.24°` (down `-30%` from `~3.2°`), gravity-level center `roll_trim_deg = +1.18°` (was `+1.85°`), tilt gain **`1.23`**, max stick-slip step **`0.59°`** (phone axis `x`, sign `-1`).
  - **Pitch:** `backlash_pitch_deg = 3.10°` (was `2.80°`), gravity-level center `pitch_trim_deg = +0.63°` (was `+0.28°`), tilt gain **`1.16`**, max stick-slip step **`0.51°`** (phone axis `y`, sign `+1`).
  - **Archived data & hysteresis plot:** [`docs/bench_data/backlash_phone_20261213_113254.csv`](./bench_data/backlash_phone_20261213_113254.csv) and [`docs/bench_data/backlash_phone_20261213_113254.png`](./bench_data/backlash_phone_20261213_113254.png).
  - **Updated `config/system_config.json`:** `roll_trim_deg = 1.18`, `pitch_trim_deg = 0.63`, `backlash_roll_deg = 2.24`, `backlash_pitch_deg = 3.10`, `maze.ball_radius_mm = 10.05`. *(Note: the ~170–220 g iPhone load can slightly amplify MG945 stick-slip and offset trim if off-center — verify zero-ball level trim and M3 `--open-plate` behavior next.)*
- **Recalibrated Vision (`tools/calibrate_vision.py`, current lighting):** automatic 4-marker homography `H` updated; `ball_hsv` narrowed to pure saturated blue (`H=90..130, S=90..255, V=50..255`, zero overlap with matte-black walls/shadows).
- **M3 `--open-plate` Verification ([`docs/bench_data/closedloop_enrico_20261213_120605.csv`](./bench_data/closedloop_enrico_20261213_120605.csv), `COM7` + `Camera 1`, Option A + Dec 13 `backlash=2.24/3.10°`, `trim=+1.18/+0.63°`):**
  - Loop timing (`N = 2,386`, `20.41 FPS`, `1,916` PWM-active frames): `t_proc_ms = 3.67 ms`, `t_frame_to_cmd_ms = 8.44 ms`, `uart_ack_rtt_ms = 4.63 ms` mean.
  - *Center hold (`(104.0, 98.5) mm`, `64.4 s`, `N = 1,288`):* `2` lost frames, `1` failsafe, `0` saturations; after `5 s`: `mean(ex, ey) = (+0.85, -1.00) mm`, median radial error **`17.6 mm`** (`std = 14.7 / 12.4 mm`, `p2p = 63.8 / 55.2 mm`), steady command mean `roll=+0.88°, pitch=+0.60°` (confirming `pitch_trim=+0.63°`).
  - *`61.6 mm` diagonal step (`→ (141.9, 49.9) mm`, `19.8 s`, `N = 385`):* reached `≤ 10 mm` in **`1.42 s`**, **`0` lost frames, `0` failsafes, `0` saturations**; after `5 s`: `mean(ex, ey) = (-1.09, +2.51) mm`, median radial error **`13.4 mm`** (`std = 11.5 / 11.2 mm`, `p2p = 53.2 / 47.8 mm`).
  - *`102 mm` step near border (`→ (156.0, 150.6) mm`):* accelerated to `190 mm/s` and rolled off the borderless plate (prevented by physical perimeter walls + shorter waypoints in M4).
  - *M4 Prep:* raised `planner.acceptance_radius_mm` `8.0 → 14.0 mm` in `config/system_config.json` to match M3's `13–17 mm` median accuracy without code edits before first M4 cardboard-maze trials.
- **Unified 2-Tab Studio, Shadow-Free Adaptive Maze Segmentation & Dynamic Per-Frame `H(t)` (`src/main.py`, `src/ui_calibration.py`, `src/vision.py`, `src/planner.py`, `src/control.py`):**
  - **Unified GUI:** merged Vision/Maze Calibration (Tab 1: Raw Webcam + `4/4` marker counter + `4-Click H` + HSV + live `otsu`/`adaptive`/`manual_thresh`/`hsv` sliders + `Reconnect Cam`) and Solver M3/M4 (Tab 2: live Open-Plate/Maze switch + Quick Bench Tuning `Roll/Pitch ±0.1°`, `Accept[mm]`, `BkR/BkP`, `IntLim` + auto PWM disarm on Calibration tab) sharing a single `ThreadedCamera` and `EnricoESP32Actuator`.
  - **Adaptive Wall Segmentation & Speckle Filter:** global `otsu` included directional shadows from the tall cardboard walls (blocking narrow corridors); switched to `wall_mode = "adaptive"`, `adaptive_c = 24`, `safety_margin_mm = 0.0`, `los_min_clearance_mm = 0.5`, plus a `< 35 px²` connected-component speckle filter in `VisionPipeline.segment_maze` → completely shadow-free, speckle-free wall map ([`docs/bench_data/m4_walls_bin_20261213.png`](./bench_data/m4_walls_bin_20261213.png)). *(Note: the single upper-right physical corridor gap measures `~21.6 mm` vs `20.1 mm` ball diameter, pinching by 1 grid cell at `ball_radius_mm=10.05`; all other corridors — top-left, center, bottom-right — solve cleanly in `17–49 ms`.)*
  - **Dynamic Per-Frame Homography `H(t)` Bench Verification ([`docs/bench_data/closedloop_enrico_20261213_125144.csv`](./bench_data/closedloop_enrico_20261213_125144.csv), `N = 1,972`, `20.41 FPS`, `backlash=3.0/3.1°`, `integral_limit=200`, `geofence=0`):**
    - Fast local-ROI 4-marker tracker (`VisionPipeline.update_dynamic_homography`) locked onto the tilting board on every frame at **`t_rectify_ms = 2.34 ms` mean** (`2.74 ms` p95), keeping total PC processing at **`t_proc_ms = 4.87 ms`** (`uart_ack_rtt_ms = 4.84 ms` mean) and eliminating the `10–14 mm` static-`H` tilt parallax shift.
    - *M4 Navigation Progress:* cleared **4 consecutive waypoints (`wp#1 → wp#5`) in `12.6 s`** (`t = 30.6–43.2 s`) before overshooting a turn at `81 mm/s` into the right side corridor (`(165.5, 78.4) mm`), where the lack of auto-replanning left the ball pushing against the dividing wall for `20 s`.
  - **Off-Path-Only Auto-Replan Fix (`logs/closedloop_enrico_20261213_125649.csv` → post-fix `src/main.py`):**
    - Tested initial auto-replan (`N = 2,612`, `20.41 FPS`, `t_rectify_ms = 2.46 ms`, `t_proc_ms = 5.27 ms`): `off-path` (`> 30 mm` from active segment for `1.5 s`) worked cleanly, while a `stalled` (`3.0 s`) trigger accidentally wiped the integral every `3 s` before static-friction breakaway. Removed the `stalled` reset so auto-replan triggers **strictly on `off-path`** (`point_to_segment_dist_mm > 30 mm` for `1.5 s`, `3.0 s` cooldown), leaving the integral intact while overcoming friction on-path; verified **16/16 unit tests PASS**.
    - *DirectShow Camera Note:* moved `actuator.connect()` before `open_camera()` and added warm-up black-frame auto-recovery in `src/main.py`; `GENERAL WEBCAM` can still occasionally enter a `1000 ms` black-frame UVC stall after repeated DirectShow open/close cycles (cleared by a 3 s USB replug or brief Windows Camera open/close, and avoided during sessions by keeping the unified 2-tab Studio open).
- **M4 Review Alignment (`docs/2026-12-13-vision-maze-review`), Carrot Pure Pursuit (`P1+P3`), `adaptive_c=30`, `P4` Goal Hold & Controlled Backlash Sweep (`0.0° / 1.5° / 3.0°`):**
  - **Upper-Right Corridor Unblocked (`adaptive_c: 24 → 30`):** Profile analysis of `logs/last_rectified_clean.png` showed that `adaptive_c=24` thresholded both the black wall tops (`gray 26–37`) and the perspective-visible brown cardboard side bases (`gray 78–94`), adding `+5.4 mm` phantom wall thickness and pinching the `~25–26 mm` upper-right mouth to `18.5 mm < 20.1 mm`. Raising `adaptive_c = 30` removes the brown side-face shadow cleanly and solves all 4 maze quadrants (`TL`, `UR`, `BR`, `MidTop`) with full `ball_radius_mm = 10.05` and zero wall leaks.
  - **Waypoints Baseline ([`docs/bench_data/closedloop_enrico_20261213_142638.csv`](./bench_data/closedloop_enrico_20261213_142638.csv), `N=1,645`, `20.41 FPS`, `t_proc=5.34 ms`, `ACK=4.79 ms`, `100.0%` ball tracking, `0` failsafe, `backlash=3.0/3.1°`, `BkHyst=0.20°`, `IntLim=200`):** exposed both waypoint launch (`169.4 mm/s` across `wp#2→wp#3`) and severe backlash noise chatter (`265` roll + `241` pitch `>2°` flips in `65 s` = **`7.8 flips/s`**) because `±0.3 mm` Dynamic-`H` jitter produced `0.30°` p-p D-term noise exceeding `backlash_hysteresis_deg = 0.20°`.
  - **First Carrot Pure Pursuit + `BkHyst = 0.50°` + `P4` Goal Hold ([`docs/bench_data/closedloop_enrico_20261213_143226.csv`](./bench_data/closedloop_enrico_20261213_143226.csv), `N=3,521`, `20.42 FPS`, `t_proc=6.12 ms`, `ACK=4.95 ms`, `L=32 mm`, `IntLim=200`):**
    - Cut `>2°` backlash chatter by **5.3×** (`7.8 → 1.48 flips/s`, zero false flips while stationary).
    - Achieved **first real M4 `GOAL REACHED`** (`t = 101.6 → 107.2 s`, `5.6 s` travel `(47.5, 28.8) → (90.5, 103.0) mm`, then held goal for `15 s` with `P4` PID hold), plus `BL → TL` reached `94%` (`16.5 mm` from goal in `9.0 s`).
    - Diagnosed 3 concrete issues from the CSV: (1) `IntLim=200` capped `roll_cmd` at `+5.00°` for `22 s` without reaching `±6.0°`; (2) `BacklashCompensator` anchored to `trim + P` on arming instead of `trim` (`3–5 s` dead startup lag); (3) unclamped `L=32 mm` carrot turned 90° corners early (`min_clr = 7.4 mm`), pulling the ball diagonally into vertical walls. Fixed (2) and (3) via **trim-anchored `BacklashCompensator`** and **LOS-clamped `CarrotTracker`** (`src/control.py`), and raised `IntLim = 350`.
  - **Controlled 3-Way Backlash Comparison (`BL → TL [28.0, 26.0] mm`, identical Option A `0.025/0.008/0.025`, `IntLim=350`, `Carrot L=32 mm`, `BkHyst=0.50°`, `adaptive_c=30`):**
    - *Caveat (physical bench floor):* post-test inspection revealed the **white paper base sheet is slightly lifted/warped right in the `BL` starting zone**, adding an uphill lip against `-Y` startup that heavily biases breakaway times in all 3 runs; in Run 2 (`1.5°`) the table was manually nudged at `t ≈ 50 s` after a `38 s` stall.

| Backlash [°] | CSV (`docs/bench_data/`) | FPS / `t_proc` / `ACK` | `>2°` Flips [/s] | Max `roll_cmd` [°] | Behavior & Honest Notes |
| :---: | :--- | :---: | :---: | :---: | :--- |
| **`0.0 / 0.0`** | [`closedloop_enrico_20261213_144602.csv`](./bench_data/closedloop_enrico_20261213_144602.csv) | `20.36` / `4.99 ms` / `4.59 ms` | `0.00` | `-2.42°` | Crawled to `18%` after `~22 s`, then stalled `32 s` at `-2.42°` ceiling (cannot clear deadband + lifted paper) |
| **`1.5 / 1.5`** | [`closedloop_enrico_20261213_144951.csv`](./bench_data/closedloop_enrico_20261213_144951.csv) | `20.40` / `5.48 ms` / `4.81 ms` | `0.21` | `-3.14°` | Stalled `38 s` at `0%` (`-3.14°` ceiling); **table manually nudged at `t≈50 s`**; later entered top-left U-pocket `(49, 51)` |
| **`3.0 / 3.0`** | [`closedloop_enrico_20261213_145327.csv`](./bench_data/closedloop_enrico_20261213_145327.csv) | `20.41` / `5.76 ms` / `4.85 ms` | `0.69` | `-3.82°` | **Autonomous breakaway** at `-3.41°` in `10.6 s` (no nudge), climbed corridor in `2.8 s`; entered top-left U-pocket `(49, 51)` |

  - **Cross-Wall Projection & Wall-Blocked Auto-Replan Fix (`src/control.py`, `src/main.py`, post-Run-3):**
    - Both Run 2 and Run 3 entered the dead-end U-pocket `(49.5, 50.9) mm` where `CarrotTracker` projected across the ceiling wall onto `89–90%` (`e = 27.5 mm < 30 mm`), preventing auto-replan. Fixed `CarrotTracker.update()` to require free LOS on candidate projection segments (never jumping across walls) and expose `has_path_los = False` when wall-separated; updated `src/main.py` auto-replan to fire after `1.2 s` on `off-path > 25 mm` **or** `wall-blocked` (`not has_path_los`, red HUD line). Verified offline on `logs/last_rectified_clean.png` at `(49.5, 50.9) mm` (no cross-wall jump, immediate downward escape target, valid A\* escape path) and **17/17 unit tests PASS** + `Cursori_labirinto.py --autotest` OK.
  - **Live `wall-blocked` Auto-Replan, 3-Way Controller Comparison (`Classic PID` / `Smooth PID` / `Cascade Vel`), and Phase-Margin Stabilization (`src/control.py`, `src/main.py`, **18/18 unit tests PASS**):**
    - *Live `wall-blocked` replan verification ([`docs/bench_data/closedloop_enrico_20261213_150556.csv`](./bench_data/closedloop_enrico_20261213_150556.csv), `N=1,513`, `20.38 FPS`, `t_proc=5.51 ms`, `ACK=4.69 ms`, `Classic PID` + `3.0°` trim-anchored backlash):* starting off the lifted `BL` sheet at `(117, 161) mm`, broke away in `< 2 s` and cleared `40%` of the longest route twice in `~12 s`; repositioning behind walls at `t=64.7 s` cleanly triggered `AUTO-REPLAN (wall-blocked)` in `1.28 s`; both tries exited the open right perimeter doorway at `x ≈ 200 mm, y = 85–91 mm`.
    - *3-Way Live Controller A/B/C ([`docs/bench_data/closedloop_enrico_20261213_151821.csv`](./bench_data/closedloop_enrico_20261213_151821.csv), `N=3,514`, `20.40 FPS`, `t_proc=5.47 ms`, `ACK=4.92 ms`, `kp=0.025, ki=0.008, kd=0.025`, `BkRamp=1.5°`, `BkHyst=0.35°`):* experimentally exposed a textbook control instability — a continuous ramp inverse of `b = 3.0°` over `BkRamp = 1.5°` has slope $1 + b/\text{ramp} = 3.0\times$, multiplying the velocity-loop gain to $K_{\text{eff}} = 0.025 \times 3.0 \times 1.16 \times 122.3 = 10.64\text{ rad/s}$, exceeding the stability limit $\pi/(2 L_{\text{tot}}) \approx 8.7\text{ rad/s}$ for total loop lag $L_{\text{tot}} \approx 180\text{ ms}$ (`110 ms` hardware + `35 ms` LPF + `25 ms` ZOH). Result: `Smooth PID` saturated `190` times (`375 mm/s`, `5.59 flips/s`, `rms(Δcmd)=2.69 °/fr`); `Cascade Vel` (`Vmax=45 mm/s`) cut chatter to `0.38 flips/s` (`2` sat, `0.65 °/fr`) but still oscillated at `T ≈ 1.1 s` (`±115 mm/s`); `Classic PID` stalled at `9%`.
    - *Phase-Margin-Safe `Cascade Vel` Stabilization ([`docs/bench_data/closedloop_enrico_20261213_152521.csv`](./bench_data/closedloop_enrico_20261213_152521.csv), `N=2,311`, `20.41 FPS`, `t_proc=8.03 ms`, `ACK=4.59 ms`, `kp=0.015, ki=0.006, kd=0.012, BkRamp=3.0°, BkHyst=0.35°, Vmax=45 mm/s`, $K_{\text{eff}} = 3.4\text{ rad/s} \ll 8.7\text{ rad/s}$, ~`+55°` phase margin):* **`100.0%` ball tracking (`932/932`), `0` saturations, only `3` `>2°` flips in `46.7 s` (`0.06 flips/s`, −99%), `rms(Δcmd) = 0.34 °/fr`**, achieved **`GOAL REACHED`** (`(88, 22) → (90.5, 103.0) mm`), and settled dead-still at **`6.8–7.5 mm` from the goal (`v = 0.9 mm/s`)** for the final `10 s`. Pausing into `HOLD` (`roll_trim = +1.18°`) at `t=113.9 s` caused immediate uphill rollback (`-16 mm` in `1.5 s`), proving true zero-ball level trim (without the `~200 g` iPhone load) is `roll_trim ≈ +2.5–2.8°` (since balanced hold occurred at `roll_cmd = +4.34°`, center `+2.84°`).
    - *Multi-Route `Cascade Vel` Test ([`docs/bench_data/closedloop_enrico_20261213_153033.csv`](./bench_data/closedloop_enrico_20261213_153033.csv), `N=3,832`, `20.42 FPS`, `t_proc=5.65 ms`, `ACK=4.76 ms`, `0.17 flips/s`, `5` sat):* `wall-blocked` auto-replan + `TL → Center` achieved **`GOAL REACHED`** in `1.2 s` (`t=40.7–41.9 s`), followed by pre-settling oscillation from the stale `+1.18°` `roll_trim`; on the 169-pt full-maze route, two `30 s` stalls occurred against walls at `(116.8, 168.7)` (`pitch=-3.48°`) and `(194.8, 99.7)` (`pitch=+4.67° / roll=-2.70°`), identifying 3 physical causes for next session: (1) `IntLim=350` with `ki=0.006` caps command below `±6.0°`; (2) glossy hot-glue beads along cardboard wall bases + lifted `BL` paper sheet pin the ball even on visibly tilted plates; (3) delayed braking (`110 ms`) adds to elastic wall rebounds.
- **CSV Schema & `wp_idx` Semantics (Updated 2026-12-13, Enrico Instruction 0):**
  - `wp_idx` holds the active pruned waypoint index (`0..N-1`) in **Waypoints** mode (`use_carrot = 0`), and holds **rounded path progress percentage** (`0..100`, `int(round(carrot.progress_pct))`) in **Carrot Pure Pursuit** mode (`use_carrot = 1`).
  - Appended 20 self-describing columns to `src/logger.py:CSV_COLUMNS` (`controller_mode`, `use_carrot`, `kp`, `ki`, `kd`, `integral_limit`, `backlash_roll_deg`, `backlash_pitch_deg`, `backlash_hysteresis_deg`, `backlash_ramp_deg`, `cascade_v_max_mm_s`, `lookahead_mm`, `goal_reached`, `has_path_los`, `replan_event`, `goal_x_mm`, `goal_y_mm`, `roll_trim_deg`, `pitch_trim_deg`, `stiction_ff_deg`), preserving all 26 original columns in exact order for backward compatibility with MATLAB scripts and `docs/review_20261213_csv_metrics.py`.

---

## Session 7 — 2026-12-13 Evening (New Bare-MDF Maze Recalibration, Instruction 0 Verification & Fluidity / Stick-Slip Analysis)
Merged `origin/docs/2026-12-13-vision-maze-review` (`b944182`, bringing in `docs/review_followup_20261213_csv.md` and `docs/review_20261213_csv_metrics.py`), replaced the lifted-paper maze with a **new closed-perimeter cardboard maze mounted directly on the bare `220×220 mm` fibreboard/MDF plate** (no paper sheet underneath, 4 red `~10×10 mm` corner markers centered on the outer corners), and implemented Enrico's **Instruction 0** self-describing CSV metadata + **Stribeck/Coulomb static-friction feedforward** (`stiction_ff_deg` + `150 ms` breakaway integral decay in `src/control.py:_update_cascade_vel`, backward-compatible default `0.0`).

- **Bare-MDF Vision Calibration & Closed-Perimeter Border Fix (`src/config.py`, `src/vision.py`, `config/system_config.json`):**
  - **Metric Scale Cross-Check (`220×220 mm`):** 4/4 red markers locked automatically (`edges = [635.7, 634.8, 691.7, 645.0] px`, Dynamic `H(t)` = **`1.98 ms`**). Pure-blue `ball_hsv` (`H=90..130, S=90..255, V=50..255`) detected the Ø `20.1 mm` blue ball cleanly on bare MDF (`area = 1625 px`, `circularity = 0.814`, equivalent diameter `45.49 px` = **`20.01 mm`** at `220×220 mm` → **`0.4%` metric accuracy**).
  - **Wall Segmentation (`adaptive_c = 30` + `close_outer_border = true`):** Because the corner markers sit centered on the outer perimeter walls (`x/y = 0` and `499 px`), `cv2.adaptiveThreshold` border replication dropped the 4 physical outer walls. Added backward-compatible `maze.close_outer_border` (default `False`, `True` in `config/system_config.json`) reinforcing a 3-px perimeter before `R_ball = 10.05 mm` dilation → **single connected free-space component (`47.5%`)**, zero wood-grain noise/shadows, and **5/5 multi-quadrant routes (`TL→BR`, `BL→TR`, `TL→BL`, `BL→Center`, `BR→TL`)** solved cleanly along corridor centerlines ([`docs/bench_data/m4_mdf_maze_routes_20261213.png`](./bench_data/m4_mdf_maze_routes_20261213.png)).
  - **DirectShow Warm-Up Hardening (`src/main.py:open_camera`):** Removed ignored `CAP_PROP_FPS` write and drained up to 5 warm-up frames before attempting a DirectShow reopen, preventing repeated `1.00 Hz` black-frame UVC stalls between runs (`172516` opened cleanly at `20.42 FPS` on first try).
  - **Offline Verification:** **19/19 unit tests PASS** (`tools/run_unit_tests.py`, including self-describing CSV round-trip, `np.genfromtxt` metrics compatibility, and Stribeck FF deadband/rolling/bleed checks) + `Cursori_labirinto.py --autotest` OK.
- **Zero-Ball Bare-MDF Level Trim & Instruction 0 Live Acceptance ([`docs/bench_data/closedloop_enrico_20261213_170143.csv`](./bench_data/closedloop_enrico_20261213_170143.csv)):**
  - Measured true zero-ball level trim directly on bare MDF in `HOLD` mode: **`roll_trim_deg = +0.48°`**, **`pitch_trim_deg = +0.63°`** (confirming Enrico's warning that the earlier `~+2.5°` estimate was an artifact of the lifted `BL` paper sheet).
  - Live controller switch (`cascade_vel` 3,906 rows → `classic_pid` 2,608 rows), all 6 `replan_event` frames, both `goal_reached` transitions (`t=184.9 s` and `t=331.0 s`), and all 20 metadata columns recorded cleanly at **`20.43 FPS`** (`t_rectify = 2.24 ms`, `t_proc = 5.42 ms`, `ACK = 4.85 ms`). Both full-maze `TL → BR` diagonal traversals reached **`GOAL REACHED`** with `0` saturations during travel.
- **Controlled Fluidity & Stick-Slip A/B/C Study on Full-Maze `TL → BR [196, 196]` (`220×220 mm` Bare MDF, `roll_trim=+0.48°, pitch_trim=+0.63°`):**
  - Full-file metrics reproducible via `python docs/review_20261213_csv_metrics.py docs/bench_data/closedloop_enrico_20261213_17*.csv`; active-travel column isolates `TL → BR` until first `goal_reached == 1`.

| Test / CSV (`docs/bench_data/`) | `Cascade Vel` Parameters | Full-File (`review_20261213_csv_metrics.py`) | Active `TL→BR` Travel (`flips`, `rms Δcmd`, `sat`, `stalled`) | Visual & Engineering Verdict |
| :--- | :--- | :--- | :--- | :--- |
| **Baseline** [`170143.csv`](./bench_data/closedloop_enrico_20261213_170143.csv) *(cascade seg.)* | `BkRamp=3.0°`, `Vmax=45`, `0.015/0.006/0.012`, `IntLim=350`, `FF=0.0°` | *(mixed file: `351.5 s`, `0.23/s`, `439` sat, `52%`, `29.2 s`, `193 mm/s`)* | **`GOAL REACHED`** (`107.9 s`, `0.10/s`, `0.34 °/fr`, **`0` sat**, `41.8%` stalled, `9.9 s` max, `168 mm/s` peak) | Very calm & smooth plate motion; slow `6–10 s` waits after every stop |
| **Test 1** [`171820.csv`](./bench_data/closedloop_enrico_20261213_171820.csv) | `BkRamp=1.5°`, `Vmax=60`, `0.018/0.012/0.012`, `IntLim=400`, `FF=0.0°` | `120.9 s`, `0.45/s`, `58` sat, `6%` stalled, `3.5 s` max, `142 mm/s` | **`GOAL REACHED`** (`61.0 s`, `0.69/s`, `0.75 °/fr`, `0` travel / `58` hold sat, `32.7% ≥ 80 mm/s`, `15.1 mm` med / `61 mm` max hold) | **Rejected visually:** faster `6%` metric came from continuous visible oscillation (`flips 7×`, `rms 2.2×`, nervous hold) |
| **Test 2 (Preferred)** [`172516.csv`](./bench_data/closedloop_enrico_20261213_172516.csv) | `BkRamp=3.0°`, `Vmax=45`, `0.015/0.006/0.012`, `IntLim=350`, **`FF=1.0°`** | `184.3 s`, **`0.08/s`**, **`0` sat**, `43%` stalled, `31.3 s` max, `180 mm/s` | **`GOAL REACHED`** (`88.6 s`, **`0.08/s`**, **`0.33 °/fr`**, **`0` sat**, first 85% in `48 s` with `4–5 s` stalls, then one `31.3 s` pin at `(162.4, 143.6)`) | **Best visual & motor behavior:** ultra-smooth, zero oscillations/saturations, halved normal stalls; exposed physical surface limit + Goal-Hold rebound latch |
| **Multi-Route D3 Proof** [`174004.csv`](./bench_data/closedloop_enrico_20261213_174004.csv) | Same as Test 2 (`BkRamp=3.0°`, `Vmax=45`, `0.015/0.006/0.012`, `FF=1.0°`) | `174.2 s`, **`0.07/s`**, **`0` sat**, **`23%` stalled**, **`8.6 s` max**, `161 mm/s (n=2)` | **2× consecutive `GOAL REACHED`:** `BR→TL` (`67.0 s`, `rms=0.34 °/fr`, `1` replan) + `TL→BL` (`~73 s`) at `20.42 FPS` (`t_rect=3.00 ms`, `ACK=4.80 ms`) | **Best overall run yet:** halves stalled time (`23%`), zero saturations, proves multi-route generalization (`TL→BR`, `BR→TL`, `TL→BL`) on bare MDF |

- **Key Scientific Conclusions (Session 7 — Ready for Delivery 3 & Team Discussion):**
  1. **Control-law verdict:** **`Cascade Vel` with `BkRamp = 3.0°`, `0.015/0.006/0.012`, `Vmax = 45`, `stiction_ff = 1.0°` (Test 2, `172516`)** delivers the cleanest, calmest actuation (`0.08 flips/s`, `0.33 °/fr`, `0` saturations across 184 s) while cutting normal stalls roughly in half (`4–5 s` vs `9–17 s`) compared to `FF = 0`. Narrowing `BkRamp` to `1.5°` and raising gains (`171820`) cuts stall percentage only by exciting visible back-and-forth oscillation.
  2. **Physical root cause of remaining stick-slip (`150–180 mm/s` breakaways):** In `172516.csv` (`t = 90–118 s`), the ball remained **completely stationary (`v < 2 mm/s`) for 28 s at `(162.4, 143.6)` while `roll_cmd` sat at `+5.55°` (`+5.07°` above trim → `> 3.5°` real plate tilt after backlash)**, breaking away at `180 mm/s` only once sideways `pitch` reached `-2.1°`. Physical inspection confirms the raw unvarnished fibreboard/MDF surface is both **rough** (high static-to-kinetic friction ratio $\mu_s \gg \mu_k$) and **slightly bowed/crowned in the center**. Once a ball breaks free from a `~3.5°` static-friction threshold, net rolling acceleration (`~350–400 mm/s²`) over the `~110 ms` hardware+camera delay + `3°` backlash reversal physically forces a `140–180 mm/s` speed burst before the plate can counter-tilt. **Further smoothness gains now require a flat, low-friction rolling surface (e.g., rigid smooth acrylic/laminate sheet bonded flat) rather than more aggressive controller gains.**
  3. **Software edge case spotted in `172516.csv` (`t = 121.5–184 s`):** Entering the `BR` goal corner at `91 mm/s` triggered `goal_reached = True`, after which the ball rebounded off the perimeter wall back to `y = 133 mm`; because `CarrotTracker.goal_reached` stays latched permanently, the controller pulled straight toward `(196.9, 196.9)` across walls instead of unlatching and replanning. Next quick fix: unlatch `goal_reached` if `dist(ball, goal) > 35 mm` or `not has_path_los`.

---

## Session 8 — 2026-12-13 Late Evening (Enrico Follow-up 2 Path-Frame Control, Slow-Ramp vs Direct-Jump Servo Check, 5 V / 3 A PSU & Wall-Rebound Limit-Cycle Analysis)
Merged `origin/docs/2026-12-13-vision-maze-review` (`c40e33a`, `docs/review_followup2_20261213_mdf.md` + `docs/review_20261213_travel_metrics.py`), implemented all 5 points of Enrico's **Path-Frame Control** behind a live toggle (`path_frame_control`, `v_min_mm_s`, `rolling_ff_deg`, `cross_deadband_mm`, `goal_brake_zone_mm`, plus `CarrotTracker.tangent_at`, `is_straight_ahead`, 1-step breakaway integral reset, CSV columns `path_frame_control, rolling_ff_deg, u_along, u_cross`, and 4 dedicated unit tests → **20/20 unit tests PASS**), and upgraded the servo rail supply from `5.5 V / 1.5 A` to **`5 V / 3 A`** (smartphone charger).

- **Hardware Diagnostic — Slow Ramp (`0.02°/fr`) vs Direct 1-Frame Jump (`±3.5°` from trim, `COM7` + webcam optical marker shift, `5.5 V / 1.5 A` PSU):**
  - Executed controlled 34 s preload-matched A/B bench check to verify whether MG945 servos stall under slow micro-steps (`0.02°/fr`):
    - **`ROLL +3.5°`:** Slow ramp = `7.61 px` mean (`10.73 px` max) vs Direct jump = `8.51 px` mean (`13.64 px` max) → only **`−11%` (`~0.3–0.4°`)** lag.
    - **`PITCH −3.5°`:** Slow ramp = `10.95 px` mean (`12.54 px` max) vs Direct jump = `11.90 px` mean (`14.64 px` max) → only **`−8%` (`~0.3°`)** lag.
  - **Conclusion:** Servos & PSU do **not** freeze under slow ramps; the apparent plate freeze in `175732.csv` was caused purely by the `IntLim = 350` integral ceiling freezing `pitch_cmd` flat at `-3.45°` (`u_along = +2.58°` max with `stiction_ff = 0` & `rolling_ff = 0`).
- **Path-Frame Control Bench Progression (Bare `220×220 mm` MDF, `roll_trim = +0.48°, pitch_trim = +0.63°`):**

| Run / CSV (`docs/bench_data/`) | Setup & PSU | `review_20261213_csv_metrics.py` | Key Segment Metrics & Honest Observations |
| :--- | :--- | :--- | :--- |
| **PF v1 (ceiling-capped)** [`175732.csv`](./bench_data/closedloop_enrico_20261213_175732.csv) | `Path-Frame ON`, `IntLim=350`, `RollFF=0.0°`, `5.5 V / 1.5 A` | `191.5 s`, `0.03/s`, `0` sat, `10%`*, `4.1 s` max | Froze at `(64.4, 191.0)` (`21%`) for `~150 s` because `u_along` hit hard ceiling `+2.58°` (`pitch_cmd = -3.45°`). *Note:* `10%` stall metric is an artifact of `±0.3 mm` Dynamic-`H` jitter intermittently exceeding `5 mm/s` (`p90 = 5.7 mm/s`). |
| **PF v1 (unlocked)** [`181150.csv`](./bench_data/closedloop_enrico_20261213_181150.csv) | `Path-Frame ON`, `IntLim=600`, `RollFF=0.8°`, `Vmax=45`, `5.5 V / 1.5 A` | `123.4 s`, `0.37/s`, `102` sat, **`3%` stalled**, **`3.4 s` max**, **`132 mm/s`** (`n=2`) | **Route 1 (`Bot→TL`): `GOAL REACHED` in `23.3 s` (`0` sat)**; `Brakes = 18.9%`, `Minor>major = 26.6%`. Visually too aggressive (`v_max = 258 mm/s`, `98` sat on tight U-pocket) and oscillated around goal due to `stiction_ff = 1.0°` leaking inside `goal_brake_zone_mm`. |
| **PF v2 (working baseline)** [`182041.csv`](./bench_data/closedloop_enrico_20261213_182041.csv) | `Path-Frame v2` (zero `stiction_ff` in brake zone, `brake_zone=45 mm`, `RollFF=0.4°` straights only, `0.7·Vmax` corner brake, `IntLim=480`, `Vmax=42`), **`5 V / 3 A` PSU** | `526.0 s`, **`0.10/s`**, `351` sat *(349 in Seg 0)*, `47%`, `32.5 s`, `164 mm/s` (`n=19`) | **3× clean `GOAL REACHED` with dead-still hold & `0` sat:** Seg 1 `TL→UR` (`46.4 s`, `0.02/s`, `rms=0.23`, hold `8.9 mm / 0.7 mm/s`); Seg 3 `BR→BL` (`35.3 s`, `0.04/s`, `rms=0.25`, `v_max=129`, hold `0.6 mm/s`); Seg 4 `BL→Tight U-Pocket` (`37.6 s`, `0.09/s`, `rms=0.28`, `v_max=133`, hold `12.0 mm / 1.0 mm/s`). Seg 6–7 (`classic_pid` / `smooth_pid` at `(40, 75)`) stalled completely for `73 s` (`v_max = 17 mm/s`). |

- **Root-Cause Diagnosis of Two Remaining Phenomena in `182041.csv` (For Next Session — Code Kept Untouched at Working PF v2):**
  1. **Wall-Rebound + Delayed-Braking Limit Cycle (`Seg 2`, `t = 205.0–212.0 s`, exact `1.6 s` period):** Detailed frame-by-frame inspection of `t = 205.00..206.95 s` (`26` sharp wall rebounds in Seg 2) shows the exact mechanism observed live by the team:
     - Ball hits the top wall at `y = 15.7 mm` (`vy = -141 mm/s`), rebounding `+Y` (the **desired** direction!) with the plate still tilted `+4.5°` → launches to `+124.8 mm/s`.
     - Because `+124.8 > Vmax = 42 mm/s`, the velocity loop reverses `roll_cmd` to **`-2.12°`** (`u_along = -1.10°`) to brake.
     - Over the `110 ms` delay + `3°` backlash + slight uphill central MDF bowing at `y ≈ 68 mm`, that `-2.12°` backward tilt **over-brakes and reverses the ball back into the top wall at `-152.3 mm/s` (`t = 206.52 s`)**, sustaining a `1.6 s` limit cycle in narrow corridors.
     - *Control-theory verdict on removing velocity control:* **Removing velocity damping (`kd = 0`) would destabilize the double-integrator plant** ($\ddot{x} = K_g\theta$, $-180^\circ$ phase). The clean fix is **asymmetric / non-reversing braking** along the path (when `v_along > 0` in the desired direction, cap reverse braking at `0°` or `-0.4°` so the controller never flips the `3°` backlash backward to reverse the ball!) + a **`150–200 ms` wall-rebound hold guard** (`[S2]` CDC 2024) on sharp velocity sign flips + a flat/smooth rolling surface.
  2. **1-Frame Jitter False Integral Reset (`Seg 5`, `t = 444.1 → 450.1 s`):** At `(39.8, 76.4) mm`, `u_along` climbed to `+2.11°` (`cmd = +4.04°`), then a single `±1 mm` Dynamic-`H` jitter frame spiked `v_along > 15 mm/s` and triggered the 1-step breakaway reset (`cmd` dropped back to `+1.20°`). Next-session fix: require `v_along > 20 mm/s` **and** `≥ 4 mm` real displacement from standstill before resetting the integral (plus clicking `Recalibrate H (c)` so `t_rectify` returns from `8.2 ms` full-frame fallback to `2.3 ms` ROI tracking).

---

## Procedure — Total Command-to-Vision Delay (Tilt-Step Test, `tools/test_step_latency.py`)
*Added 2026-12-05 by Krystian Adrian Maron (`feat/validation-step-latency`). **Measured 2026-12-07** on `COM7` + `Camera 1` (`36/40` valid detections, `0` invalid, `4` timeouts; overall **median `109.0 ms`**, **mean `118.3 ms`**, std `63.0 ms`, min `63.3 ms`, p95 `195.8 ms`, max `431.6 ms`).*

**What it measures.** Per trial, `delay_ms` = PC arrival time of the first webcam frame in which a user-selected ROI on the platform edge changes beyond its measured noise, minus the time the `T` step command was written. It includes serial + ESP32 + PWM period + servo + mechanics + camera exposure/readout + USB/driver, and does **not** separate camera latency from servo latency. Single-trial resolution is limited by the frame period; the random 1–2 s hold before each step de-correlates the command from the camera phase, so the mean over many trials is the meaningful figure.

**Prerequisites.** Ball **removed** from the plate; SW1 closed; ESP32 `e0r2` on `COM7` (`tarato=1`, `ik_ok=1`); webcam index `1` mounted in its run position; same lighting/exposure as the closed-loop run.

**Offline self-check (no hardware):** `python tools/test_step_latency.py --selftest` → `SELFTEST PASSED.`

**Bench run:** `python tools/test_step_latency.py --port COM7 --camera 1`
1. Drag a box on a sharp feature of the platform edge (marker or edge); ENTER. If no motion is detected, fix a small tall object (a few cm) on the plate edge and select it.
2. Press `r` in the live window to arm PWM and start. `SPACE`, `q`, `ESC` or closing the window with the X button = stop PWM and end the run; the CSV of the completed trials is written.
3. Default: `±3.0°` steps from trim, 10 trials per (roll/pitch × up/down) = 40 trials, threshold = noise mean + 6·std (floor 2.0 gray levels), timeout 1.5 s.

**Outputs (`logs/`):** `step_latency_<stamp>.csv` (one row per trial: `trial, axis, direction, delta_deg, t_cmd_s, ack_rtt_ms, t_frame_s, delay_ms, frames_after_cmd, frames_skipped, baseline_n, noise_mean, noise_std, threshold, peak_score, detected, valid, note`), `step_latency_<stamp>_summary.txt` (settings, seed, ROI, per-group N / misses / invalid / mean / std / p95 / max) and `step_latency_<stamp>_evidence.png` (ROI before | after | 4× difference for the first detected trial). A detection is accepted only when two consecutive frames are above threshold; `delay_ms` is the arrival time of the first of them, i.e. a threshold-crossing time that depends on ROI, step size and `k`. `valid=0` trials are excluded from the statistics; `note` lists every reason, separated by `;`: `pre_trigger` (something moved in the ROI during the hold), `few_baseline` / `no_baseline_frames` (fewer than 5 noise samples), `frame_drop` (a camera frame was lost between command and detection, which would bias the delay by one frame period), `send_stall` (the command loop paused for more than 2 command periods). `detected=0` with `note=timeout` = no motion seen within the timeout. `ack_rtt_ms` is polled inside the detection loop and is therefore an upper bound, not comparable with the synchronous `4.60 ms` ACK RTT of §1.1.3.

| Group | N | Misses | Median [ms] | Mean [ms] | Std [ms] | P95 [ms] | Max [ms] | CSV |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| roll / up (`+3°`) | 9 | 1 | 104.8 | 101.2 | 16.7 | 119.4 | 121.9 | `logs/step_latency_20261207_163813.csv` |
| roll / down (`-3°`) | 8 | 2 | 133.0 | 137.1 | 28.4 | 180.1 | 189.9 | `logs/step_latency_20261207_163813.csv` |
| pitch / up (`+3°`) | 9 | 1 | 82.2 | 130.3 | 115.1 | 311.7 | 431.6 | `logs/step_latency_20261207_163813.csv` |
| pitch / down (`-3°`) | 10 | 0 | 99.9 | 107.9 | 43.8 | 176.8 | 213.5 | `logs/step_latency_20261207_163813.csv` |

### Path-frame recovery on COM3

13 December 2026, Enrico Ganora, `fix/path-frame-rebound` from `84c3ca7`. ESP32 e0r2, camera 1, new local homography, unchanged Path-Frame v2 gains. The [CSV through the first stop](bench_data/closedloop_enrico_20261213_193118_first_stop.csv) preserves the original rows. Active writes span 98.9849–203.7850 s. The next logged frame at 205.049 s is disarmed. All 2,144 active frames tracked the ball, with zero failsafe flags and zero commands at ±6°. Times below start at the first logged frame for each requested goal.

| Requested goal (mm) | Start (s) | Observed outcome |
|---|---:|---|
| (179.52, 41.36) | 98.9849 | Blocked for 14.2 s until the target changed. The [wall map](bench_data/m4_193118_walls.png) misses the left end of the horizontal wall just above the [blue ball](bench_data/m4_193118_ball.png). The exported camera frame and cached mask may come from different frames. |
| (194.04, 183.92) | 113.2099 | Reached after 23.47 s. Path LOS lost at 136.841 s, replanned at 138.106 s, reached again after 24.99 s. |
| (66.88, 51.04) | 144.3129 | Reached after 27.97 s. Hold released at 194.778 s with LOS still clear, after drifting beyond 35 mm. Reacquired at 195.913 s. |

Enrico confirmed both completed legs ran without touching the ball or board. These are two distinct arrivals. Repeat entries after recovery count once per leg. Check the wall mask with the ball clear of the walls before arming. Investigate integral buildup during prolonged goal hold. There was no matched baseline comparison. In the previous 182041 log at 449.2999 s, both logged velocities were zero at the command drop, so the jitter explanation remains unconfirmed.

### Stall boost on COM3

13 December 2026, Enrico Ganora. [Run 194149 through 120.054 s](bench_data/closedloop_enrico_20261213_194149_first_goal.csv), camera 1, ESP32 e0r2 and the same COM3 calibration. During Path-Frame travel only, speed below 5 mm/s for 1 s selects a 3× increment of the along-path integral. Existing effort, cross steering, integral limit (480), tilt limits and the 45 mm goal brake zone are unchanged. `stall_boost=1` indicates selection during active PWM control, including when the integral has already reached its cap. Missing tracking, motion or a frame gap above 250 ms interrupts the timer.

- At 20 Hz with a stationary ball, straight path and 32 mm target error, the simulated longitudinal command reached 3° in 3.60 s versus 8.85 s at baseline. This measures controller output only.
- First active write at 19.7026 s. The target changed to (152.24, 110.44) mm at 22.1036 s. First goal flag at 94.6139 s, 72.51 s after selection. Enrico confirmed autonomous completion. There were two replans, zero missing detections, zero failsafe flags and zero ±6° commands from arm to arrival. Boost was selected on 477 of 1,531 frames.
- First 4 mm of net movement took 12.13 s from arming. Boost was selected for 3.33 s. Fourteen samples reached 5 mm/s while still within 1 mm of the initial position. At 54% progress the ball remained within 1 mm of (175.44, 146.32) mm from 68.0701 to 91.6855 s, with the longitudinal command plateauing near 3.7°. The run does not establish a speedup over a matched baseline.
- Goal hold released at 113.158 s and recovered at 114.0857 s. No boost was selected during goal hold. Count this as one distinct completed route.

## Phone camera latency (iPhone 16, iMuninn 0.4.0) - 2026-12-15

Branch `exp/2026-12-15-phone-webcam`. No servo, no maze. iPhone on USB through the Apple Mobile Device service (`tools/usbmux.py`), camera mode, auto exposure.

**Capture timestamp to decoded frame on the PC** (`tools/phone_camera.py`, N=600 per row, clock error about 1 ms):

| Format | FPS | Median ms | p95 ms | Max ms |
|---|---|---|---|---|
| 640x480@60 | 60.0 | 38.1 | 40.3 | 42.3 |
| 1280x720@60 | 60.1 | 39.3 | 42.2 | 53.6 |
| 1920x1080@60 | 60.1 | 44.8 | 48.1 | 59.8 |
| 1920x1080@120 | 119.9 | 44.7 | 61.6 | 80.8 |
| 1280x720@30 | 30.0 | 47.5 | 51.0 | 393.3 |

Where in the exposure the phone takes the timestamp is not documented.

**Screen to frame** (`tools/measure_flash_latency.py`, 1280x720@60, handheld, 90 Hz laptop display included): median **79.6 ms**, p95 90.9, min 69.8, max 92.1, N=50/50.

**No comparison with `GENERAL WEBCAM` yet.** Its 63.4 ms is one reading from a different tool (`measure_cam_latency.py`). Run `measure_flash_latency.py --camera N` on the same PC and screen. The stopwatch tool gave about 95-127 ms with the phone (5 readable shots of 12, full screen), because its clock only advances after each video redraw.

**Decoder.** On a synthetic 720p stream `imuninn.video.H264Decoder` held back 9 frames; `LowDelayDecoder` holds 0.

---

## iPhone USB 60 Hz Closed-Loop Maze Bench (`COM7`, `1440x1080@60`) - 2026-12-18

Branch `feat/iphone-studio-integration` (`config/phone_config.json`, `stabilization=off`, `lens=wide`, 1-in-flight ACK UART pacing + ball cast-shadow filter).

- **Archived CSV:** [`docs/bench_data/closedloop_enrico_20261218_162258.csv`](./bench_data/closedloop_enrico_20261218_162258.csv) (`N = 7,985`, duration `134.4 s`).
- **Loop & UART Latency:** **`59.30 Hz`** effective loop rate; `uart_ack_rtt_ms` (`N = 4,647`) **`18.70 ms`** mean / **`36.55 ms`** p95 / **`95.49 ms`** max (down from `244.85 ms` mean / `890.22 ms` max before 1-in-flight ACK pacing).
- **Control & Motion Metrics (`review_20261213_csv_metrics.py`):** `0.06 flips/s`, `0` saturations, `0` replans, `70%` stalled (`76.3 s` longest stall on bare MDF), peak speed `112 mm/s` (4 breakaways, max `122.9 mm/s`), `1× GOAL REACHED` (Seg 3 `(144, 14) mm`).
- **Observation:** Serial queue lag and runaway `300+ mm/s` shots are resolved; remaining bottleneck is static-friction stall ceiling on bare MDF (`76.3 s` longest stall).

## Bench procedure — Kalman, optical tilt feedback and unstick pulses

1. Remove the ball, open SW1 and keep PWM off. Mount the iPhone in its run position and keep the same lens, format, framing and marker settings for all runs. On a second phone, start phyphox **Acceleration with g** and enable remote access. From this worktree run `python -m tools.camera_tilt --phyphox http://PHONE-IP:8080`. The probe defaults to `config/phone_config.json`. Use `--config` for the same preset as the solver, or `--phone usb|IP` / `--camera INDEX` for a video source override.
2. Keep the second phone face up with its top toward the top of the image for the first eight captures. In each pose hold the plate still within its free play and press Space with four fresh markers. Follow the prompts for reference rest, top, bottom, left, right, both diagonal tilts and rest again. For the ninth capture, rotate the phone in-plane by 180° while leaving it face up. The camera accounts for any change of the plate pose during the flip. The tool fits height on CSV pose indices 1–4 and checks indices 5–7. Keep the CSV with the generated `config/tilt_calibration.json`. A new JSON is saved only with nine poses, a single frame size, and every held-out axis error at or below 0.5°.
3. Use `python -m src.main --config config/phone_config.json` with the bench port and calibrated firmware selected. Keep PWM off while checking marker lock, the wall overlay and the signed tilt telemetry. Use the same maze layout, marked start position, goal and path-frame settings across runs. Reset to the marked start with PWM off between attempts. Arm manually after clearing the plate area. Stop with Space or SW1 if the ball leaves the intended route, feedback trips, or the plate moves unexpectedly.
4. Run **A ×3** with all three checkboxes off, **C ×3** with all three on, then **B ×3** with only Kalman on. For C, confirm valid tilt in the GUI before arming, and record any feedback auto-off reason. For each run preserve its CSV and record time to goal, stopped time using a common displacement criterion, breakaway peaks, replans and failsafes. Use `cmd_sent` with the command and pulse columns to distinguish UART writes from control evaluations.

| Mode / trial | CSV | Time to goal (s) | Stopped time (s) | Peak breakaway speed (mm/s) | Replans / failsafes / notes |
| :--- | :--- | ---: | ---: | ---: | :--- |
| A1 | | | | | |
| A2 | | | | | |
| A3 | | | | | |
| C1 | | | | | |
| C2 | | | | | |
| C3 | | | | | |
| B1 | | | | | |
| B2 | | | | | |
| B3 | | | | | |

**Kalman defaults (provisional).** Offline replay of `closedloop_enrico_20261218_162258.csv`: second differences of the raw position while the ball was stopped give a white noise of 0.020-0.028 mm, so `kalman_sigma_r_mm` is 0.03. With `kalman_sigma_a_mm_s2` 50 the velocity lags a non-causal local quadratic fit by about 26 ms (logged EMA about 40 ms), and the speed RMS while stopped is 1.5 mm/s (EMA 1.2 mm/s). The ball moved for only a few seconds of that run. No ground-truth velocity is available.

---

## Dec 18 Evening Bench & Forensic Comparison vs Dec 13 (`84c3ca7` / `182041.csv`)

1. **Mechanical Backlash & Loaded Trim Sweep (`181044`):** [`backlash_phone_20261218_181044.csv`](./bench_data/backlash_phone_20261218_181044.csv) / [`backlash_phone_20261218_181044.png`](./bench_data/backlash_phone_20261218_181044.png) (`N = 186` per axis, `span ±3.0°`, `step 0.2°`):
   - **Roll:** `backlash_roll_deg = 2.26°` (Dec 13: `2.24°`), `gain = 1.09` (Dec 13: `1.23`), `max stick-slip step = 0.42°`, phone-loaded `trim = +1.36°`.
   - **Pitch:** `backlash_pitch_deg = 2.99°` (Dec 13: `3.10°`), `gain = 1.10` (Dec 13: `1.16`), `max stick-slip step = 0.55°`, phone-loaded `trim = +1.64°`.
   - **Important physical note:** Phone weight (~180 g) on the plate deflects the linkage by ~`+0.7–1.0°` (same loaded vs unloaded shift seen in Dec 13 Session 6: `+1.18°` with phone vs `+0.48°/+0.63°` zero-ball unloaded), so unloaded zero-ball trim must always be verified in `HOLD` without the phone.
2. **Kalman + Unstick Pulses (`171231`):** [`closedloop_enrico_20261218_171231.csv`](./bench_data/closedloop_enrico_20261218_171231.csv) (`N = 10,154`, `172.3 s`, `58.92 Hz`, `ACK = 22.37 ms` mean / `42.93 ms` p95, `t_optical = 26.33 ms`): `2` completed legs (`91.9 s`, `22.3 s`; `3` goal transitions), `0` sat, `3` replans, `1.28 flips/s`, `44.5%` stalled overall (`16.0%` / `3.8 s` max Leg 1; `38.6%` / `5.3 s` max Leg 2).
3. **Final Integration Run (`181112`):** [`closedloop_enrico_20261218_181112.csv`](./bench_data/closedloop_enrico_20261218_181112.csv) (`feat/final-integration-kalman-unstick`, `trim=+1.36/+1.64`, `bk=2.26/2.99`): `N = 14,809`, `251.9 s`, `58.75 Hz`, `ACK = 18.08 ms` mean / `35.30 ms` p95, `t_optical = 25.65 ms`, `115` drops (`0.78%`), `22` sat, `11` replans, `0.83 flips/s`, `52.5%` stalled, `1× GOAL REACHED` (`174.49 s`), `cmd_sent = 7,737 / 14,809` (`30.7 Hz` actual UART rate).
4. **Forensic Root Causes of Regression vs Dec 13 (`84c3ca7` / `182041.csv`):**
   - **Active corner braking removed in `f18c08f`:** `lo_lim = -lim` above `0.7·Vmax` (`29.4 mm/s`) was replaced by `lo_lim = 0.0` up to `140 mm/s`. Active braking frames while moving (`v > 20 mm/s`, `u_along < -0.1°`) dropped from **`29.2%`** (`182041.csv`) to **`5.5%`** (`181112.csv`), increasing corner overshoots (`off-path 50–77 mm`) and `11` replans.
   - **Unstick square-wave kicks multiplied backlash reversals:** `0.43 flips/s` overall (`0.02–0.09 flips/s` on completed legs in `182041.csv`) vs **`1.28 flips/s`** (`171231`) and **`0.83 flips/s`** (`181112`).
   - **Loaded vs unloaded trim offset:** Phone-loaded `+1.36° / +1.64°` tilts the plate backward when the ~180 g phone is replaced by the `4.35 g` ball.
   - **60 Hz UART collisions with ESP32 `e0r2` 50 Hz `ledc_update_duty()`:** `ACK` RTT rose `4×` from **`4.8 ms` mean / `5.9 ms` p95** (`20.4 Hz` webcam, `182041`) to **`18.1–22.4 ms` mean / `35.3–42.9 ms` p95** (`59 Hz` iPhone, `30.7 Hz` irregular `cmd_sent`).
   - **~10% mechanical tilt gain drop:** `roll 1.23 → 1.09`, `pitch 1.16 → 1.10`.
   - **Recommended next bench check:** Test restoring `84c3ca7` (`Path-Frame v2` with `0.7·Vmax` active corner braking, no `unstick_pulses`, zero-ball `HOLD` trim) paired with real `backlash_roll = 2.26°` and ~20–25 Hz UART send pacing.


## Relative mode bench procedure

**Two fixes after the first bench attempt (offline only so far).** (1) Auto-level no longer stops or waits 40 s: after 25 s the drive starts and every axis that has not converged keeps acquiring at full rate while driving. A ball stuck in both directions of one axis makes the routine rock the other one. (2) In Relative mode the unstick pulses never give up: after 3, 4 and 5 deg ahead they also push backwards and sideways, skipping directions blocked by a wall. `unstick_max_failures` still applies to the other modes. `tools/sim_maze.py` now includes a high-friction case.

Bench validation is pending. Verification used simulation, archived captures and synthetic frames with the mock actuator.

1. Use one closed-frame maze, one ball and one marked start, goal and open-area placement for every run. Prepare Studio with PWM off. Confirm the ball, walls and geofence in the rectified view. Keep the hardware power cut accessible. Keep hands clear before arming.
2. Run the current controller five times on the marked route at the phone preset. Run Relative mode five times on the same route at 60 mm/s. Set the goal with left-click and the start with right-click. Place the ball in the marked open area while disarmed. Arm and press **Auto-level**. The routine rocks the ball, travels to the marked start, then drives to the goal. Record placement-to-goal and start-to-goal times separately.
3. Disarm and shim the base by about 1 degree. Record the measured direction and angle. Repeat five Relative runs from the same placement. Keep the preset, route and speed the same.
4. Save the run CSVs and record auto-level duration, level and SD, first entry within 14 mm of the goal, peak speed and fraction of time below 5 mm/s. Count timeouts and safety stops as failures. Use **STOP PWM** for a lost ball, a loose wall, or motion outside the intended envelope.

**Fix after runs 190811 and 192721 (offline only so far).** The wall picture at `adaptive_c = 15` shows the walls 2 to 8 mm thick instead of 4 mm, because the camera also sees their side faces. On the map rebuilt from that picture the ball centre was inside the forbidden band for 24% and 37% of the auto-level time, usually by 1 to 2 mm and by up to 7 mm. `DirectionField` now steers from the nearest cell with a route when the ball, start or goal is within 10 mm of it. Arrival is still measured from the selected point. The level estimator also uses motion along a touched wall, at a quarter of the weight.

**Calibrate level / Start run.** **Calibrate level** rocks the ball with 1, 1.5, 2 and 2.5 deg steps and fits level, gain and friction together, instead of assuming 122.3 mm/s2 per degree. It saves the level only if both axes reach an SD of 0.25 deg within 60 s; otherwise the previous level stays. **Start run** drives straight to the start and goal from the saved level, as many times as needed. Every **Start run** that reaches the goal adds its motion to the data since the last calibration and refits the level. Interrupted runs are ignored, and a run whose own level differs by more than 1 deg plus twice its SD is not learned and raises a warning. Calibrate again after moving the base or restarting Studio. **Auto-level** keeps the previous behaviour. Bench acceptance: five calibrations in a row with the base still must agree within 1 deg on each axis.

Bench result (2026-12-18 23:10, `COM3`, commit `402ac09`, 60 mm/s): 6 of 8 calibrations saved, in 16 to 31 s. Pitch spread 0.51 deg (median +0.62); roll spread 1.01 deg (median +1.88), just outside the limit. Both failures started within 15 mm of the left edge and kept the previous level. Four **Start run** drives on three different routes all reached the goal in 14.5, 20.2, 15.6 and 42.8 s (start included).

Learning from runs (2026-12-18 23:40, `COM3`, commit `e8584d0`, 60 mm/s): one calibration, then 11 of 11 **Start run** drives reached the goal. The saved level moved from +1.92 / +0.22 to +1.59 / +0.59 deg and changed by at most 0.02 deg over the last three runs. No run raised the moved-base warning. Drive time did not improve: on the first route (8 runs) it stayed between 21.6 and 42.9 s.

**Delay prediction.** `relative_predict` (checkbox **Delay prediction**, on by default since 2026-12-19, after the bench result below) adds to the measured velocity the acceleration of the commands sent in the last `relative_delay_s`, using the calibrated level and gain. It acts only in **Start run**. In simulation the median speed falls from 147 to 93 mm/s and impacts from 206 to 111 per minute with similar drive time, and it still helps with a true delay of 0.12 to 0.26 s.

Bench result (2026-12-19 00:07, `COM3`, commit `c02654f`, 60 mm/s): 14 alternated runs on one route, 7 with and 7 without, all reached the goal. Medians without / with prediction: speed 118 / 80 mm/s and p90 speed 205 / 142 mm/s (p = 0.0006, exact permutation test on means), time moving away from the aim point 41 / 33% (p = 0.006), command at the 6 deg limit 23 / 3%. Drive time did not change (27.2 / 26.0 s, p = 0.82). Time below 10 mm/s rose from 1 to 6%.

### Relative mode bench runs (`COM7`, iPhone `1440x1080@60`, `adaptive_c = 15`, `60 mm/s`)

| Run / CSV (`docs/bench_data/`) | Commit | FPS / Drops / ACK (mean / p95) | Auto-level outcome (`Level R / P`, `SD`) | Travel outcome | Peak speed / `< 5 mm/s` / Sat |
| :--- | :--- | :--- | :--- | :--- | :--- |
| [`190811.csv`](./bench_data/closedloop_enrico_20261218_190811.csv) | `6e92a0a` | `59.45 Hz` / `0.09%` / `9.59 / 16.62 ms` | `Level X` `12.12 s` (`+1.67°`, `SD 0.19°`); `Level Y` hit `40.0 s` cap → `(+0.86°, +1.56°)`, `SD (0.32°, 0.15°)` | `To start`: **`1.40 s`** → `(24.7, 11.3)`; `To goal`: **`3.13 s`** → `(172.7, 47.8)`, then **`No route`** at `(174.3, 44.6)` | `382.0 mm/s` / **`0.9%`** / `221` |
| [`192721.csv`](./bench_data/closedloop_enrico_20261218_192721.csv) | `63fb832` | `57.72 Hz` / `2.28%` / `9.31 / 16.15 ms` | `Level X` handed over at **`24.99 s`** cap → `(+0.28°, +2.22°)`, `SD (0.95°, 0.54°)` | **`No route`** 1 frame after handover at `(23.7, 24.7)` (ball then rolled onto Start `+` at `(11.6, 24.8)`) | `306.4 mm/s` / `4.2%` / `698` |
| [`195023.csv`](./bench_data/closedloop_enrico_20261218_195023.csv) | **`87b135e`** | `58.99 Hz` / `0.65%` / `14.77 / 34.44 ms` | `6×` `24.99 s` handover → converged while driving to **`Roll = +1.33° ± 0.16°`, `Pitch = +1.61° ± 0.29°`** (best `SD 0.13° / 0.13°`) | **`6/6 GOAL REACHED`**, zero `No route`, zero `LIMIT_STOP` (`To goal`: `5.65, 8.79, 30.93, 68.04, 70.33, 7.39 s`; median **`19.86 s`**, mean **`31.86 s`**) | `434.9 mm/s` (`402.3` `To goal`) / **`4.0%`** `To goal` / `1,628` `To goal` |

- **Screen recordings (kept locally in `logs/`, excluded from git due to GitHub size limits):** `screen_relative_20261218_190810.mp4` (`412.5 s`, `86.34 MB`), `screen_relative_20261218_192721.mp4` (`114.4 s`, `27.25 MB`), and `screen_relative_20261218_195023.mp4` (`534.8 s`, `153.30 MB`).
- **6/6 Autonomous Routes Summary (`195023.csv` on `87b135e`):**
  1. `TL → (150.5, 14.1)`: `To goal` **`5.65 s`** (`0.6%` stalled), `level = (+1.14°, +1.12°)`, `SD (0.18°, 0.19°)`
  2. `Top-R → BL (23.8, 202.0)`: `To goal` **`8.79 s`** (`0.0%` stalled), `level = (+1.34°, +1.59°)`, `SD (0.24°, 0.20°)`
  3. `BL → Center-R (148.7, 108.7)`: `To goal` **`30.93 s`** (`0.3%` stalled), `level = (+1.11°, +1.98°)`, `SD (0.15°, 0.15°)`
  4. `Center-R → (150.5, 14.1)`: `To goal` **`68.04 s`** (`0.8%` stalled), `level = (+1.51°, +1.61°)`, `SD (0.13°, 0.13°)`
  5. `Top-R → Upper-L (62.0, 48.4)`: `To goal` **`70.33 s`** (`9.9%` stalled), `level = (+1.37°, +1.92°)`, `SD (0.13°, 0.14°)`
  6. `Upper-L → BR (204.2, 206.8)`: `To goal` **`7.39 s`** (`0.0%` stalled), `level = (+1.53°, +1.47°)`, `SD (0.30°, 0.21°)`
- **Root cause verified in both runs + recordings:**
  1. **`DirectionField.aim()` (`src/planner.py:265–304`) aborts on wall touch:** when the ball touches a wall-inflated cell (`190811` at `(174.3, 44.6) mm`, `192721` at `(23.7, 24.7) mm` — literally `12 mm` from the Start `+` marker), `_nearest_free_cell(..., max_radius=3)` finds a free cell `cell`, **but line 293 still tests `self.visible(pos, points[i])` from the occupied `pos` itself**, so every candidate fails and `aim()` returns `None`. `RelativeController.step()` then immediately cancels the run with `"No route"`.
  2. **`RelativeController.begin()` (`src/relative.py:31–34`) rejects near-wall placements/clicks:** requires exact `free(start)` and `free(goal)` without snapping to the nearest free cell, producing `"Place ball in free space and select a reachable start and goal"` during subsequent attempts in `190811` (visible in the recording at `t = 255 s`).
  3. **What worked well:** the `25 s` auto-level handover in `63fb832` fired cleanly at `24.99 s`; in `190811`, `To start` (`1.40 s`) + `To goal` (`3.13 s`) moved briskly with only `0.9%` stalled time (`< 5 mm/s`).

### Relative mode bench runs on Enrico's PC (`COM3`, iPhone `1440x1080@60`, `adaptive_c = 15`, code `812fe7d`)

Session CSV `closedloop_enrico_20261218_203205.csv` (45 MB, kept locally in `logs/`, not in git). One session, goal at `(158, 18) mm`, level estimated again before every run. **9 of 10 valid runs reached the goal: 4/5 at 60 mm/s, 5/5 at 100 mm/s.**

| Run | Start `t_s` | Speed | Outcome | Drive (s) | Path (m) | Median / peak speed (mm/s) | Command at 6 deg limit |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | 667 | 60 | Goal reached | 26.7 | 3.4 | 112 / 382 | 20% |
| 2 | 886 | 100 | Goal reached | 27.1 | 4.6 | 155 / 401 | 37% |
| 3 | 1094 | 60 | Goal reached | 56.8 | 5.2 | 82 / 417 | 14% |
| 4 | 1240 | 100 | Goal reached | 46.6 | 6.6 | 126 / 450 | 31% |
| 5 | 1358 | 60 | Goal reached | 21.3 | 2.8 | 127 / 366 | 24% |
| 6 | 1578 | 60 | Goal reached | 42.4 | 6.3 | 127 / 458 | 25% |
| 7 | 1685 | 100 | Goal reached | 25.6 | 3.7 | 136 / 377 | 31% |
| 8 | 1833 | 60 | No route | 12.0 | 1.6 | 123 / 336 | 25% |
| 9 | 2134 | 100 | Goal reached | 18.9 | 2.6 | 126 / 361 | 32% |
| 10 | 2213 | 100 | Goal reached | 17.8 | 3.0 | 157 / 425 | 29% |

- **Not counted:** two runs ended in Failsafe because the program itself froze: 7.4 s at `t_s` 767 (the window was being moved) and 0.67 s at `t_s` 2044 (cause not confirmed). Do not move the window while driving.
- **Run 8:** a dark speck about 1 mm wide at `(99, 147) mm` was segmented as a wall. Reproduced offline on an earlier photo: the speck disappears at `adaptive_c` 16 and 17 with the walls intact; from 18 one wall on the right starts to lose pixels.
- **Frame rate:** one lost corner marker forces a full-frame search on every frame (23 to 30 FPS). With `LOCKED (4/4)` the same PC runs at 60 FPS.
- **Limits:** ball placement was not the same in every run and drive times overlap, so 60 and 100 mm/s cannot be ranked. The shim test was not run.

### Final version bench runs (`COM3`, iPhone `1440x1080@60`, `adaptive_c = 15`, 60 mm/s) - 2026-12-22

| Session | Code | Calibration | **Start run** outcome | Drive (s) |
| :--- | :--- | :--- | :--- | :--- |
| `125449`, `130345` | `df14d4b`, before the clean-up | 2 of 2 | **7/7 Goal reached** | 28.3, 14.0, 32.0, 31.3, 39.0, 22.7, 32.1 |
| `135008` | first version of the new window | failed | none | - |
| `135928` | `a5a8137`, new window | 45.3 s, SD 0.24 / 0.17 deg | **0/3, No route** | stopped after 4.8, 9.1, 5.9 |
| [`141210.csv`](./bench_data/closedloop_enrico_20261222_141210.csv) | `90b7305`, route fix | 59.5 s, SD 0.24 / 0.18 deg | **2/2 Goal reached** | 35.9, 31.1 |

- **`135008`:** drawing the image in a large window took about 30 ms and the loop fell from 60 to about 17 Hz. This may be why the calibration failed; it was not tested separately. The image is now painted by Windows directly (about 2 ms) and the loop stays at 60 Hz.
- **`135928`, No route:** the start was in the top-left corner. The ball rolled on and touched the outer wall, which is drawn too thick because of the camera height. The nearest free cell was 10.3 to 10.7 mm away and the limit was 10 mm. The ball now looks up to 20 mm away, and beyond 10 mm it takes only a cell it can reach without crossing a wall.
- **`141210`, two routes:** start `(26, 21)` to goal `(158, 115)`, then start `(159, 16)` to goal `(67, 54)` mm. During the drives: 60 Hz, capture to PC 32.4 ms median (34.5 ms p95), processing 4.4 ms median (5.4 ms p95).
- Only `141210.csv` is in git; the other session files are kept locally.
