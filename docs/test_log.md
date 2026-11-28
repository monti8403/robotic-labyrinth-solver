# Experimental Test Log & Hardware Calibration Diary

Use this log to record every physical measurement, hardware parameter, failure mode, and experimental benchmark. These raw numbers feed directly into **Delivery 3** (replacing all Delivery 2 estimates) and the weekly project *Actas*.

---

## Session 1 — 2026-11-28 (Pre-Integration Bench: Servos, Limits & USB Webcam)

### 1.1 ESP32 + Servo Calibration (Firmware `Labirinto_ESP32 e0r0`)
*Procedure reference: `firmware/enrico_esp32_e0r0/Design_firmware_e0r0.md` §8*

| Parameter | Servo 0 (X / Pitch side) | Servo 1 (Y / Roll side) | Notes |
| :--- | :--- | :--- | :--- |
| Serial Port (COM) | `COM7` (Lorenzo PC, CP210x) | `COM7` (Lorenzo PC, CP210x) | |
| GPIO Pin Verified | `25` (confirmed X / Servo 0) | `26` (confirmed Y / Servo 1) | Confirmed live with free servos |
| `NEUTRO_US` (level board) | TBD µs | TBD µs | Measured with spirit level / phone inclinometer |
| `US_PER_GRADO` | ~11.1 µs/deg (est. from ~40–45° / 500 µs) | ~11.1 µs/deg (est. from ~40–45° / 500 µs) | Precision measurement pending |
| `VERSO` (+1 / -1) | TBD | TBD | Positive = horn tip moves UP |
| `MIN_US` (safe limit) | TBD µs | TBD µs | Stop at first sign of binding/buzzing, back off 50 µs |
| `MAX_US` (safe limit) | TBD µs | TBD µs | Stop at first sign of binding/buzzing, back off 50 µs |
| Safe `TILT_MAX_DEG` | TBD ° | TBD ° | Target: ±6.0° without binding or PSU drop |
| `--prova` Protocol Check | 7/8 PASS (Enrico `f2dad66`, step 4 FAIL due to ~40 ms `ledcWrite` stall) | — | Run with servos OFF (SW1 open) |

#### 1.1.2 Host Integration & ACK Latency Benchmark (Lorenzo, `COM7`, SW1 OPEN)
Verified `src/actuator.py` (`EnricoESP32Actuator`) against live `Labirinto_ESP32 e0r0` (`gpio=25,26`, `neutro=1500,1500`, `tarato=0`, `ik_ok=1`) at 20 Hz command rate (`50 ms` send interval, servos unpowered). Cross-references Enrico's `exp/2026-11-28-servo-bench` (`f2dad66`) finding that `ledcWrite()` blocks ~40 ms on ESP32 Arduino core 3.3.12 (`board_ms` step deltas observed at `40–80 ms`):

| Phase (`seq` ACK) | N | Mean RTT [ms] | Std [ms] | P95 RTT [ms] | Max RTT [ms] | `board_ms` Delta Range [ms] |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| Steady (`1500, 1500`) | 60 | 62.62 | 11.47 | 80.32 | 82.48 | mean `50.85` (`40–80`) |
| Ramping (`1500 -> 1520`) | 15 | 65.08 | 11.48 | 82.21 | 83.91 | mean `51.43` (`40–80`) |

**Live Servo Motion Check (SW1 CLOSED, free horns):**
- Confirmed `Servo 0 = GPIO25` (X) and `Servo 1 = GPIO26` (Y).
- Under `e0r0`'s `10 µs/step` ramp, static friction causes breakaway only after ~`150–170 µs` (`~1–2°` initial jump), whereas direct jumps move cleanly and a full `+500 µs` sweep (`1500 -> 2000 µs`) produces `~40–45°` horn rotation (`~11.1 µs/deg`). This confirms PWM scaling is healthy and directly validates Enrico's planned `e0r1` revision (direct step in `S` mode + non-blocking LEDC update).

### 1.2 Physical Board & Maze Measurements
| Dimension | Measured Value [mm] | Notes |
| :--- | :--- | :--- |
| Platform outer size | 220 × 220 | 6 mm fibreboard |
| Corner markers center-to-center distance | TBD × TBD | Target: 200 × 200 mm (10 mm inset from edges) |
| Maze wall thickness & height | TBD × TBD | Top edges colored matte black for Otsu |
| Narrowest corridor width | TBD | Must exceed `2 * R_ball + margin` |
| Ball diameter & material/color | TBD | Record solid vs hollow for inertia factor ($5/7$ vs $3/5$) |

### 1.3 USB Webcam Bench Verification
| Metric | Measured Value | Notes |
| :--- | :--- | :--- |
| Camera model & index | `GENERAL WEBCAM` (`VID_1B3F&PID_2002`), index `1`, `CAP_DSHOW` | Index `0` is laptop built-in webcam (29.9 FPS). `CAP_MSMF` hangs on Cam 1 -> must use `CAP_DSHOW` |
| Resolution & measured FPS | `1280×720 @ 20.38 FPS` (`N=45`, `bright=139.0`) | Frame interval: mean `48.90 ms`, p95 `60.39 ms`, max `63.86 ms`. Hardware USB cap ~20 Hz (matches 50 ms servo cadence; PID & LPF use real `dt_s`) |
| Visual barrel distortion check | Very low (straight ceiling edges) | Pure 2D projective homography `H` sufficient; re-verify once mounted over board |
| Marker HSV range `[H,S,V]` | TBD | Calibrated under lab lighting |
| Ball HSV range `[H,S,V]` | TBD | Calibrated with real ball or stand-in object |

---

## Session 2 — 2026-11-29 (First Complete Closed-Loop Integration Test)
*(To be filled during full system test)*
- End-to-end latency CSV file: `logs/...`
- Measured mean / p95 / max PC processing time: TBD ms
- Measured UART + ESP32 ACK latency: TBD ms
- PID tuned gains (`Kp`, `Ki`, `Kd`) and LPF cutoff `f_c`: TBD
- Maze completion times & success rate across configurations: TBD
