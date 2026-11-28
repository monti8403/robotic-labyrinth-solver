# Experimental Test Log & Hardware Calibration Diary

Use this log to record every physical measurement, hardware parameter, failure mode, and experimental benchmark. These raw numbers feed directly into **Delivery 3** (replacing all Delivery 2 estimates) and the weekly project *Actas*.

---

## Session 1 — 2026-11-28 (Pre-Integration Bench: Servos, Limits & USB Webcam)

### 1.1 ESP32 + Servo Calibration (Firmware `Labirinto_ESP32 e0r2`)
*Procedure reference: `firmware/enrico_esp32_e0r0/Design_firmware_e0r0.md` §8*

| Parameter | Servo 0 (X / Pitch side) | Servo 1 (Y / Roll side) | Notes |
| :--- | :--- | :--- | :--- |
| Serial Port (COM) | `COM7` (Lorenzo PC, CP210x) | `COM7` (Lorenzo PC, CP210x) | |
| GPIO Pin Verified | `25` (confirmed X / Servo 0) | `26` (confirmed Y / Roll side) | Confirmed live |
| `NEUTRO_US` (level board) | `1456 µs` | `1558 µs` | Measured on mounted flat platform |
| `US_PER_GRADO` | `11.1 µs/deg` (provisional) | `11.1 µs/deg` (provisional) | From `~45° / 500 µs` sweep |
| `VERSO` (+1 / -1) | `-1` | `-1` | Increasing µs moves horn tip DOWN |
| `MIN_US` (safe limit) | `1000 µs` | `1000 µs` | Full `1000–2000 µs` clear of mechanical limits on mounted platform |
| `MAX_US` (safe limit) | `2000 µs` | `2000 µs` | Full `1000–2000 µs` clear of mechanical limits on mounted platform |
| Safe `TILT_MAX_DEG` | `6.0°` | `6.0°` | `±6°` requires `~±350 µs` (`[1106..1806]`, `[1208..1908]`), safely inside `[1000..2000]` |
| `--prova` Protocol Check | **8/8 PASS** (`e0r2`, `COM7`) | — | Run with servos OFF (SW1 open); `ACK` RTT `4.07 ms` steady / `3.86 ms` stepping |

#### 1.1.3 Mounted Flat-Platform Tilt & Full `±6.0°` Envelope Verification (`e0r2`, `COM7`, SW1 CLOSED)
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
