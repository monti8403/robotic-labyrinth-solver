# Experimental Test Log & Hardware Calibration Diary

Use this log to record every physical measurement, hardware parameter, failure mode, and experimental benchmark. These raw numbers feed directly into **Delivery 3** (replacing all Delivery 2 estimates) and the weekly project *Actas*.

---

## Session 1 — 2026-11-28 (Pre-Integration Bench: Servos, Limits & USB Webcam)

### 1.1 ESP32 + Servo Calibration (Firmware `Labirinto_ESP32 e0r0`)
*Procedure reference: `firmware/enrico_esp32_e0r0/Design_firmware_e0r0.md` §8*

| Parameter | Servo 0 (X / Pitch side) | Servo 1 (Y / Roll side) | Notes |
| :--- | :--- | :--- | :--- |
| Serial Port (COM) | TBD | TBD | |
| GPIO Pin Verified | 25 (TBD) | 26 (TBD) | Confirm which axis moves |
| `NEUTRO_US` (level board) | TBD µs | TBD µs | Measured with spirit level / phone inclinometer |
| `US_PER_GRADO` | TBD µs/deg | TBD µs/deg | Measured with pushrod detached |
| `VERSO` (+1 / -1) | TBD | TBD | Positive = horn tip moves UP |
| `MIN_US` (safe limit) | TBD µs | TBD µs | Stop at first sign of binding/buzzing, back off 50 µs |
| `MAX_US` (safe limit) | TBD µs | TBD µs | Stop at first sign of binding/buzzing, back off 50 µs |
| Safe `TILT_MAX_DEG` | TBD ° | TBD ° | Target: ±6.0° without binding or PSU drop |
| `--prova` Protocol Check | PASS / FAIL | — | Run with servos OFF (SW1 open) |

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
| Camera index & backend | Index `1` (external USB), `CAP_DSHOW` | Index `0` is laptop built-in webcam (29.9 FPS). `CAP_MSMF` hangs on Cam 1 -> keep `CAP_DSHOW` |
| Resolution & measured FPS | `1280×720 @ 20.5 FPS` (dark table) | Re-test under bright overhead lighting (auto-exposure lowers FPS in dark scenes) |
| Visual barrel distortion check | TBD (pending overhead mount) | Check straight board edges with `calibrate_vision.py` key `g` |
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
