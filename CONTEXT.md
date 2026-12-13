# Project Shared Context & Living Memory (`CONTEXT.md`)

> **Single Source of Truth** for all 6 CDIO team members **and any AI coding assistants** working on this repository.  
> **Rule:** Before making changes, read Sections 2–4 below. After completing any meaningful work, append a row to **Section 6 (Decision & Change Log)** and update **Section 5 (Hardware Status)** if physical measurements changed.

---

## 1. Project Identity & Delivery 3 Requirements
- **Project:** Autonomous Modular Robotic Labyrinth Solver (2-DOF Tilting Platform)
- **Course:** *Visión por Computador* — Máster Universitario en Automática y Robótica (ETSII – UPM)
- **Professor:** Dr. Ramón A. Suárez Fernández
- **Primary Course Textbook:** Richard Szeliski, *Computer Vision: Algorithms and Applications*, 2nd ed., Springer, 2022 (`http://szeliski.org/Book/`)
- **Delivery 3 ("Documentación final. Defensa y evaluación") Mandatory Rules:**
  - Strict **English PDF** report + **technical demonstration videos** + **oral defense**.
  - **Zero fabricated estimates or unverified citations**: Every latency number, accuracy figure, and PID plot must come from real experimental runs logged in `logs/` and summarized in `docs/test_log.md`.
  - Must include **real experimental validation**, **generalization across modular maze layouts**, and an explicit **State-of-the-Art (SotA) comparison** (see `docs/references_and_sota.md`).

---

## 2. Locked-In Architectural Decisions & Professor Feedback (Post-Delivery 2)

1. **Corner Fiducials (No ArUco):** Professor explicitly stated ArUco + color fallback is overkill. We use **only 4 identical matte colored corner markers** (recommended: bright blue `12×12 mm` squares/circles inset cleanly at the 4 corners), detected via HSV + spatial moments and ordered geometrically `[TL, TR, BR, BL]` to compute a static 2D projective homography `H` via DLT (`cv2.getPerspectiveTransform`, Szeliski Ch. 2.1 & 8.1, Hartley & Zisserman Ch. 4). A manual 4-click fallback exists in `tools/calibrate_vision.py` (`m`) solely for pre-marker bench tests.
2. **Lens Distortion:** Initial bench inspection of the external USB webcam (`GENERAL WEBCAM`) showed negligible radial barrel distortion; pure 2D projective homography `H` is used. Optional Zhang undistortion hooks remain supported in `src/vision.py` if ever needed.
3. **Maze Wall Segmentation:** Thin cardboard maze walls painted **matte black on the top edge** against a **white paper sheet base**, enabling clean automatic binarization via **Otsu's method** (`wall_mode: "otsu"`, Otsu 1979; directly taught in lectures) + morphological closing (Szeliski Ch. 3.3), paired with **red corner markers** and a **solid blue ball (`>20 mm`)** so markers, walls, and ball remain color-disjoint.
4. **Safety Inflation & Cost-Weighted A\* (Fixing D2 Eq. 5):**
   - Obstacle dilation (`R_ball + safety_margin`) runs at **full rectified resolution (`500×500 px`, `0.4 mm/px`)** before downsampling to a **`100×100` (`2 mm/cell`)** occupancy grid + exact Euclidean Distance Transform (`cv2.distanceTransform`, Felzenszwalb & Huttenlocher 2012, Szeliski Ch. 3.3).
   - Wall-clearance penalty is strictly non-negative and accumulated **inside `g(n)`** (`g(n) = g(p) + d(p,n) + w_dist / (1 + D(n))`), keeping Euclidean heuristic `h(n)` strictly admissible (Hart, Nilsson & Raphael 1968).
5. **Ball Tracking & Low-Pass Filtering:** HSV gating (supports red Hue wrap-around `h_low > h_high`) + morphological open/close + area/circularity filter + spatial moments (`cv2.moments`). Position/velocity filtered via a **1st-order digital IIR low-pass filter (EMA)** parameterized by physical cutoff frequency `f_c` (`alpha = 2*pi*f_c*dt / (1 + 2*pi*f_c*dt)`, Åström & Hägglund 2006; Oppenheim & Schafer 2010 — correcting D2's misattribution to Hu 1962).
6. **Actuation Abstraction (`src/actuator.py`):** Decoupled `Actuator` interface supporting:
   - `enrico` (active bench backend: `firmware/enrico_esp32_e0r0/Labirinto_ESP32.ino`, onboard closed-form IK + ramp + watchdog + `ACK <seq>` latency measurement),
   - `zephyr` (adapter ready if team switches to Manuel's ESP32 Zephyr + PCA9685 firmware),
   - `mock` (`--dry-run` without hardware).

---

## 3. Team Ownership Map & Parallel Work Boundaries

To avoid merge conflicts and silent regressions while working in parallel, edit **only** your owned paths on a dedicated branch (`feat/`, `fix/`, `exp/`, `docs/`):

| Team Member | CDIO Role | Primary Owned Paths | Cross-Review Required When... |
| :--- | :--- | :--- | :--- |
| **Lorenzo Montineri** | Software, Vision & Logic Manager | `src/`, `tools/`, `config/system_config.json`, `docs/references_and_sota.md` | Serial protocol, axis signs, or IK constants change |
| **Enrico Ganora** | Technical Project Manager (Hardware & Bench FW) | `firmware/enrico_esp32_e0r0/`, mechanical/electrical calibration constants | Changing serial commands, `CFG`/`TEL` fields, or kinematic geometry |
| **Manuel Sánchez Monge** | Firmware & Actuation Manager | `firmware/zephyr_pca9685/` (when added), `src/actuator.py` (`ZephyrPCA9685Actuator`) | Updating Zephyr shell commands or servo pulse/angle calibration |
| **Krystian Adrian Maron** | Testing & Validation Manager | `docs/test_log.md`, experimental benchmarks & validation scripts | Recording hardware measurements, friction/overshoot tests |
| **Pietro Gaidano** | Documentation Manager | `docs/`, `README.md`, Delivery 3 report & demo videos | Syncing finalized measurements & references into D3 PDF |
| **Edgar Jimenez Tapia** | Project Manager | `docs/` (Actas, Gantt, hours audit), PR coordination | Milestone sign-offs and `main` release tagging |

---

## 4. Frozen Interface Contracts (`v1.0`)

> **CRITICAL RULE:** Any modification to Contracts A, B, or C below is a **breaking interface change**. The author **MUST**:
> 1. Increment the contract version (e.g., `v1.0 -> v1.1`),
> 2. Open a Pull Request (never push directly to `main`),
> 3. Explicitly notify the dependent subsystem owner (Lorenzo ↔ Enrico/Manuel) and update `Section 6`.

### Contract A — Serial Protocol (`Enrico ESP32 e0r0`, `115200 8N1`, ASCII `\n`-terminated)
- **PC → ESP32:**
  - `?` → Request configuration (`CFG ...`)
  - `A` → Enable PWM starting at neutral (`OK A`)
  - `P` → Disable PWM, GPIO LOW (`OK P`)
  - `S <us0> <us1> [seq]` → Raw microsecond servo targets (clipped to `[MIN_US, MAX_US]`, ramped)
  - `T <roll_deg> <pitch_deg> [seq]` → Platform tilt targets in degrees (onboard IK + `±TILT_MAX_DEG` clamp + `[MIN_US, MAX_US]` clamp; refused with `ERR NOCAL` if `tarato=0`)
- **ESP32 → PC:**
  - `READY Labirinto_ESP32 <ver>`, `IK ok` / `IK FAIL ...`
  - `CFG ver=... gpio=... neutro=n0,n1 min=m0,m1 max=M0,M1 uspg=... verso=... tilt_max=... rampa=... wd_ms=500 tarato=0|1 ik_ok=0|1`
  - `TEL arm=1 modo=N|S|T rich=... us=... th=... clip_us=... clip_tilt=... irr=... wd=...` (~10 Hz)
  - `ACK <seq> <t_ms>` (emitted when command with `[seq]` is first written to LEDC — used by `src/logger.py` for real end-to-end latency profiling)
  - `WD` (500 ms watchdog triggered → ramps back to neutral), `OK ...`, `ERR <reason>`
- **Safety Invariants:** Board boots **STOPPED** (no PWM). Watchdog timeout = `500 ms`. Physical power cut remains hardware switch **SW1**.

*(Alternative Backend — Zephyr/PCA9685: `115200 8N1`, `servo all <a0> <a1> <a2> <a3>\n` and `servo centerall\n`, with host-side IK in `src/actuator.py`.)*

### Contract B — Coordinate Frames, Signs & CAD Kinematics (`Design_e1r0`)
- **Rectified Vision Frame (`src/vision.py`):** `500×500 px` canvas representing `board_mm × board_mm` (default `200×200 mm`, `0.4 mm/px`). Origin `(0, 0)` at Top-Left marker (`TL`), `+X` right, `+Y` down.
- **Physical Platform & Servo Frame (`Labirinto_ESP32.ino`):**
  - `Servo 0` = `+X` side (`GPIO25`), `Servo 1` = `+Y` side (`GPIO26`).
  - `roll > 0` raises `+Y` edge; `pitch > 0` lowers `+X` edge.
  - Mapping between image `(ux, uy)` and physical `(roll, pitch)` is configurable without code edits via `control.invert_x`, `control.invert_y`, `control.swap_xy` in `config/system_config.json`.
- **Provisional CAD IK Geometry [mm] (must stay identical between `Labirinto_ESP32.ino` and `src/actuator.py:closed_form_ik_deg`):**
  `Z_ASSE_INF=-18`, `DIST_ASSI=36`, `R_ATTACCO=100`, `Z_ATTACCO=18`, `R_ALBERO=80`, `Z_ALBERO=-21`, `BRACCETTO=20`, `ASTA=57`.

### Contract C — Runtime Configuration (`config/system_config.json`)
- All hardware indices, HSV thresholds, physical board/ball dimensions, PID gains, LPF cutoff `f_c`, and serial settings live in `config/system_config.json` (parsed by `src/config.py`). Never hardcode bench-calibrated values in Python source files.

---

## 5. Current System & Hardware Bench Status
- **Software Pipeline (`src/`, `tools/`):** Implemented & unit-tested offline (`tools/run_unit_tests.py` PASS; `Cursori_labirinto.py --autotest` PASS).
- **External USB Webcam (`GENERAL WEBCAM`, `VID_1B3F&PID_2002`):**
  - Verified on Lorenzo's PC at **index `1`** under **`CAP_DSHOW`** (`CAP_MSMF` hangs on Windows — do not use).
  - Native `1280×720` measured at **`20.38 FPS`** (`mean 48.90 ms`, `p95 60.39 ms`, `bright 139.0`). Very low barrel distortion observed visually. Matches `50 ms` (`20 Hz`) firmware control cadence; LPF & PID use actual measured `dt_s`.
  - *2026-12-06/07 driver & latency check (`CAP_DSHOW`):* `GENERAL WEBCAM` streams `'MJPG'` by default (`20.52 FPS`, `dt_mean = 48.74 ms`), ignores `CAP_PROP_BUFFERSIZE=1` (`-1`, handled by `ThreadedCamera`: `t_queue_ms = 0.78 ms`, `t_frame_to_cmd_ms = 4.84 ms`), and **ignores OpenCV `CAP_PROP_AUTO_EXPOSURE` / `CAP_PROP_EXPOSURE` writes** (locked at `-1.0` / `-4.0`, unchanged brightness). Optical+display+USB probe (`tools/measure_cam_latency.py`, `N=1`) measured **`63.4 ms`** (`~50–55 ms` pure camera latency), matching Enrico's Step 4 `L_cam = 61 ms` calibration.
- **ESP32 Firmware & Servo Calibration:** **`e0r2` CALIBRATED & VERIFIED (`COM7`)** — `NEUTRO_US={1456, 1558}`, `VERSO={-1, -1}`, `MIN/MAX=1000..2000 µs`, `TARATURA_MISURATA=true`. `--prova` **8/8 PASS**; true `ACK` RTT `4.60 ms` mean; smooth `±6.0°` full-envelope test (`OR-02 / PR-07`) **PASS** (`[1114..1799]`, `[1210..1908] µs`, zero `clip_us/irr/wd`).
  - *Baseline `e0r0` diagnostics (Enrico):* identified ~40 ms `ledcWrite` stall on core 3.3.12 (`#1`) and ~100 µs directional neutral under slow ramp (`#2`), both fixed in `e0r2` (`docs/test_log.md` §1.1.1–1.1.3).
  - *Physical Bench & Servo Limits (Updated 2026-12-13 after linkage shimming):* Bench PSU is **`5.5 V / 1.5 A`** (tight for two MG945 servos). Post-shimming `phyphox` phone-accelerometer staircase characterization (`docs/bench_data/backlash_phone_20261213_113254.csv` / `.png`, 180° flip bias removal) measured **`backlash_roll_deg = 2.24°`** (down from `~3.2°`), **`backlash_pitch_deg = 3.10°`** (was `2.80°`), gravity-level trim **`roll_trim_deg = +1.18°`, `pitch_trim_deg = +0.63°`**, real tilt gain **`1.23` (roll) / `1.16` (pitch)**, and max stick-slip step **`0.59°` / `0.51°`** under phone load.
- **Final Hardware Configuration (Locked 2026-12-07 / Updated 2026-12-13):**
  - **Ball:** **Solid spherical blue ball (Ø `20.1 mm`, `4.35 g` → `1.02 g/cm³`)** — solid-sphere plant gain $K_g = \frac{5}{7}g \approx 122.3\text{ mm/s}^2/^\circ$ confirmed; `maze.ball_radius_mm = 10.05` locked in `config/system_config.json`.
  - **Mechanics / Servo Arms:** Replacing servo arms/linkages (`braccetti`) to eliminate the `~3.1–3.3°` roll / `~2.6–2.9°` pitch backlash. *(Action required on swap: if `BRACCETTO`/`ASTA` lengths differ from Contract B `20/57 mm`, bump Contract B `v1.0 -> v1.1` in both `Labirinto_ESP32.ino` and `src/actuator.py`; regardless, immediately re-run `tools/level_platform.py` and step down `backlash_roll_deg`/`backlash_pitch_deg` from `3.2/2.8°` to match the new reduced gap.)*
  - **Maze Board:** **White paper sheet base** (`208×197 mm`), red corner markers (`marker_hsv`), and **thin cardboard walls with matte-black painted tops** (`maze.wall_mode = "otsu"`). Before running M4, tighten `ball_hsv` onto **saturated blue only** (`calibrate_vision.py`, raising `h_low`/`s_low` above 0) so `detect_ball` ignores the black wall tops, and verify wall continuity in `3: Maze Preview` against `morph_open`/`morph_close_px`.

### Next Session Starting Point (Resume Here)
- **Current Branch:** `exp/2026-12-02-paper-maze-e2e` (merged `exp/2026-12-13-phone-backlash` `7efbc1e` + Dec 13 phone measurements active in `config/system_config.json`: `maze.ball_radius_mm=10.05`, `roll_trim_deg=+1.18°`, `pitch_trim_deg=+0.63°`, `backlash_roll_deg=2.24°`, `backlash_pitch_deg=3.10°`, Option A PID `0.025/0.008/0.025` + `deadband=5.0`, `maze.wall_mode="otsu"`).
- **What Has Been Done (Up to 2026-12-13):**
  1. **UI Polish & Responsiveness (DONE 2026-12-03):** Clarified `w` (*Wall Mode*: `hsv`, `otsu`, `adaptive`, `manual_thresh`) and eliminated main-thread UI lag across `src/ui_tk.py`, `src/main.py`, `tools/calibrate_vision.py`, `tools/level_platform.py`, and `tools/measure_cam_latency.py` via `ThreadedCamera`, deferred atomic window presentation (`present_window`), cached overlays, and asynchronous A* + disk exports.
  2. **MATLAB Step 5 Cross-Check (`origin/exp/2026-12-06-pid-sizing`, Enrico `2ec64f5`):** Verified `control.py` within `0.02°` against Dec 7 logs (filtering active PWM via `uart_ack_rtt_ms >= 0`, correcting the earlier PWM-off reading of Run #1 `171330.csv`), ran >50k sims + 432 scenarios proving `~3°` play + stick-slip prevents any PID from holding `±5 mm / ≤5 mm` p2p, and proposed **Option A** (`kp=0.025, ki=0.008, kd=0.025, integral_limit=200, backlash=3.2/2.8, hyst=0.20` + `±5 mm` integral deadband).
  3. **Evening Bench Validation (`docs/test_log.md` §Session 5):** Implemented **S1** (`integral_deadband_mm=5.0`), **S2** (`BallJumpGate`, `max_jump_mm=25.0`), and **S3** (`reset_backlash=False` on failsafe) — **13/13 unit tests PASS** (`tools/run_unit_tests.py`). Tested the `>20 mm` solid blue ball across 3 archived CSVs (`175831`, `182009`, `182819`): **Option A (`182009`, `t>=58 s`, `69.9 s` clean window)** held **`0` lost frames, `0` failsafes, `0` saturations**, centered mean error **`-0.29 / -0.61 mm`**, and `14.4 mm` median radial error, while reduced backlash (`182819`, `2.6/2.2`) caused a 4 s stick-slip stall at `+9.3 mm` followed by a breakaway kick.
  4. **Post-Shimming Phone Backlash/Trim/Gain Run (`docs/test_log.md` §Session 6, 2026-12-13):** Merged Enrico's `exp/2026-12-13-phone-backlash` (`ball_radius_mm = 10.05` + `tools/measure_backlash_phone.py`), hardened `measure_backlash_phone.py` with HTTP retries + thread-safe `50 ms` ESP32 keepalive for iPhone Wi-Fi, measured `roll backlash = 2.24° / trim = +1.18° / gain = 1.23` and `pitch backlash = 3.10° / trim = +0.63° / gain = 1.16`, archived CSV+PNG in `docs/bench_data/`, and updated `config/system_config.json`.
- **What Is Left To Do (Next):**
  1. **Vision Calibration & M3 Verification (`config/system_config.json`):** Run `tools/calibrate_vision.py` on the final board (recalibrate `H`, **narrow `ball_hsv` to pure blue** so it ignores black wall tops, verify continuous black cardboard wall segmentation in `wall_mode="otsu"` in `3: Maze Preview`), then validate M3 `--open-plate` stability with the new `backlash` (`2.24/3.10°`) and `trim` (`+1.18/+0.63°`, checking no phone-weight offset).
  2. **M4 Modular Labyrinth & Delivery 3:** Run >=2 modular M4 maze layouts, merge verified branches to `main`, capture Delivery 3 demo videos, and finalize the English PDF report.

---

## 6. Append-Only Team Decision & Change Log

> **Copy this row template for every significant commit/PR:**  
> `| YYYY-MM-DD | Your Name | branch-name | Area | What you changed / measured | None / Contract X v1.x |`

| Date | Author | Branch | Area | Summary of Changes / Measurements | Interface Impact |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 2026-11-28 | Lorenzo Montineri | `main` (`019d716`) | Software / Docs | Initialized modular repo (`src/`, `tools/`, `config/`, `docs/`), copied Enrico's `Labirinto_ESP32 e0r0`, verified all primary academic & SotA references (`docs/references_and_sota.md`), fixed D2 Eq. (5) A\* cost in `g(n)` and LPF `f_c` formulation; all unit tests PASS | Established Contracts A, B, C (`v1.0`) |
| 2026-11-28 | Lorenzo Montineri | `main` (`72ff3b3`) | Repo / Vision | Added `CONTRIBUTING.md` (team Git workflow), set `camera.index=1` (`CAP_DSHOW`) in `config/system_config.json`, pushed repo to GitHub | None |
| 2026-11-28 | Lorenzo Montineri | `exp/2026-11-28-hardware-bench` (`e0fb7dd`) | Hardware Test | Benchmarked external USB webcam (`GENERAL WEBCAM VID_1B3F&PID_2002`): `1280×720 @ 20.38 FPS`, low visual distortion, `CAP_DSHOW` mandatory | None (recorded in `docs/test_log.md`) |
| 2026-11-28 | Lorenzo Montineri | `docs/shared-context` | Governance | Added `CONTEXT.md` (shared memory & frozen interface contracts) and `AGENTS.md` (AI assistant instructions) | Frozen Contracts `v1.0` published |
| 2026-11-28 | Enrico Ganora | `feat/hardware-design-e1r0` | Hardware | Added `hardware/`: mechanical CAD `Design_e1r0` (full assembly F3D/GLB with 37 components, central joint, servo links, servo brackets) and KiCad wiring schematic e0r1 (ERC 0 violations), with `hardware/README.md` (key dimensions, validated fits, known limits). Same design shared with the team on 2026-11-10 | None (dimensions match Contract B v1.0) |
| 2026-11-28 | Enrico Ganora | `exp/2026-11-28-servo-bench` | Hardware Test / Firmware | Flashed `Labirinto_ESP32 e0r0` and ran `--prova` (7/8 PASS). Measured a ~40 ms blocking `ledcWrite` on core 3.3.12 (#1) and observed a direction-dependent servo neutral of ~100 µs (#2). Added `firmware/enrico_esp32_e0r0/diagnostics/` and filled `docs/test_log.md` §1.1 / §1.1.1. Firmware unchanged | None (a future fix removing the `S` ramp will need Contract A v1.1) |
| 2026-11-28 | Lorenzo Montineri | `exp/2026-11-28-hardware-bench` | Actuator / Bench | Set `COM7` in `config/system_config.json`; verified `EnricoESP32Actuator` against `e0r0` (`IK ok`, SW1 open) and measured `ACK` RTT (`62.62 ms` steady, `65.08 ms` ramping, `board_ms` deltas `40–80 ms` confirming Enrico's `f2dad66` `ledcWrite` stall finding) | None |
| 2026-11-28 | Lorenzo Montineri | `exp/2026-11-28-hardware-bench` | Servo Bench | Confirmed `Servo 0=GPIO25 (X)`, `Servo 1=GPIO26 (Y)`; `+500 µs` (`1500->2000 µs`) sweeps `~40–45°` (`~11.1 µs/deg`), `150–170 µs` breakaway under `e0r0` ramp vs clean direct jumps (validates `e0r1` direct step & non-blocking LEDC) | None |
| 2026-11-28 | Lorenzo Montineri | `feat/firmware-e0r2` | Firmware / Tools | Added `firmware/enrico_esp32_e0r2/` (non-blocking ESP-IDF LEDC, direct S/T response + watchdog-only ramp, updated `Cursori_labirinto.py`) and `tools/test_platform_motion.py` (`--max-deg` flat platform bench sweep) | None (preserves Contract A & B `v1.0`) |
| 2026-11-28 | Lorenzo Montineri | `feat/firmware-e0r2` | Firmware / Bench | Flashed `e0r2` on `COM7` (SW1 open): `--prova` **8/8 PASS**; `ACK` RTT dropped from `62.62–65.08 ms` (`e0r0`) to **`4.07 ms` steady / `3.86 ms` stepping** (`board_ms` deltas `50–52 ms`) | None |
| 2026-11-28 | Lorenzo Montineri | `feat/firmware-e0r2` | Firmware / Calibration | Recorded mounted flat-platform calibration in `e0r2`: `NEUTRO_US={1456, 1558}`, `VERSO={-1, -1}`, `MIN/MAX=1000..2000 µs` (no mechanical binding), `TARATURA_MISURATA=true` | None (preserves Contract A & B `v1.0`) |
| 2026-11-28 | Lorenzo Montineri | `feat/firmware-e0r2` | Bench / Validation | Added `tools/test_max_tilt_envelope.py` (cosine-eased 8-pose `±6.0°` + circular test): **PASS** (`N=474`, true `ACK` RTT `4.60 ms` mean / `6.59 ms` p95, servo `us` `[1114..1799]` / `[1210..1908]`, zero flags) | None |
| 2026-11-28 | Lorenzo Montineri | `main` | Integration / Handover | Merged `feat/hardware-design-e1r0`, `exp/2026-11-28-servo-bench`, `exp/2026-11-28-hardware-bench`, and `feat/firmware-e0r2` into `main`; added Next Session Starting Point checklist for the team | Contracts A, B, C (`v1.0`) preserved |
| 2026-12-02 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Vision / Control / Tools | Prepared M0 paper-maze end-to-end test: added `wall_mode="hsv"` (cyan walls) & `"adaptive"`, marker/wall exclusion in `detect_ball`, Opening→Closing morphology, software trim (`roll_trim_deg`, `pitch_trim_deg`), borderless geofence + `--open-plate`, `tools/level_platform.py`, red/cyan/black 14 mm preset in `system_config.json`, unit tests, and NotebookLM course alignment in `docs/references_and_sota.md` | Contracts A & B (`v1.0`) preserved; Contract C backward-compatible additive fields |
| 2026-12-02 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Bench / Control / Docs | Added rectangular `208×197 mm` isotropic rectification, calibrated real-frame HSV (`A=785, C=0.86` ball; cyan maze), toggleable geofence (`g`), `HOLD` vs `STOP PWM` separation, guided 4-direction breakaway stiction + true-zero trim + axis-sign inference (`b`) in `tools/level_platform.py`, raised `tilt_max_deg=6.0` (baseline PID `0.18/0.01/0.12`), and logged M1 dry-run timing breakdown (`4.16 ms` pure PC proc, `36.54 ms` capture wait) in `docs/test_log.md` | Contracts A & B (`v1.0`) preserved; Contract C backward-compatible |
| 2026-12-02 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Bench / Data | Added degenerate-quad guard in `detect_colored_markers`, recorded M2 trim (`roll=+2.0°`, `pitch=-0.9°`, `invert_x=true`, `invert_y=true`) in `config/system_config.json`, and archived first real closed-loop run `docs/bench_data/closedloop_enrico_20261202_190233.csv` (`N=1,457`, `4.47 ms` pure PC proc) in `docs/test_log.md` | Contracts A, B, C (`v1.0`) preserved |
| 2026-12-02 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Bench / Data | Archived exact 4-direction breakaway stiction (`+4.40/-0.40°` roll, `+0.20/-2.00°` pitch -> `stiction_roll=2.40°`, `stiction_pitch=1.10°`) in `docs/bench_data/stiction_summary.json` and screenshot A\* waypoints in `docs/bench_data/screenshot_waypoints.json`; added clean maze/waypoint export and optical camera latency probe | Contracts A, B, C (`v1.0`) preserved |
| 2026-12-02 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | UI / Tools | Created shared dark resizable Tkinter+Pillow UI (`src/ui_tk.py`) with draggable splitters and English legends; upgraded `tools/calibrate_vision.py` (single 3-pane window), `tools/level_platform.py`, `src/main.py` (operational controls only), and `tools/measure_cam_latency.py` | Contracts A, B, C (`v1.0`) preserved |
| 2026-12-02 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Handover / Docs | Updated `CONTEXT.md` §5 with exact resume point, remaining M3/M4 & MATLAB tasks, and UI backlog (clarify `w` wall-mode toggle; fix UI/goal-click lag in `level_platform.py` & `src/main.py`) | None |
| 2026-12-03 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | UI / Tools | Added `ThreadedCamera`, `present_window`, change-guarded widgets, and debounced resize in `src/ui_tk.py`; clarified `w` Wall Mode UX in `tools/calibrate_vision.py`; added async A* + disk export, cached overlays, and instant Goal-click feedback in `src/main.py`; updated `tools/level_platform.py`, `tools/measure_cam_latency.py`, and unit tests (`test_threaded_camera`) | Contracts A, B, C (`v1.0`) preserved |
| 2026-12-04 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Vision / Camera | Added `CAP_DSHOW -> CAP_ANY` fallback in `src/main.py:open_camera`; benchmarked Samsung S23 USB-C + DroidCam v7 (`1280×720`: `N=150` sustained `24.48 FPS`, `40.86 ms` mean / `48.89 ms` p95, `MSMF` delivered empty green buffer) and decided to retain `GENERAL WEBCAM` (`docs/test_log.md` Session 3) | None (Contracts A, B, C `v1.0` preserved) |
| 2026-12-04 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Simulation / Planning | Reviewed Enrico's MATLAB `e0r2` simulation (`origin/exp/2026-12-02-pid-simulation`), documented findings & next bench checklist in `docs/sim_review_e0r2.md` and `CONTEXT.md` §5, and decided to drop Unity simulation in favor of MATLAB `e0r3` + bench tests | None |
| 2026-12-05 | Krystian Adrian Maron | `feat/validation-step-latency` | Validation / Tools | Added `tools/test_step_latency.py` (tilt-step command-to-first-moving-frame total delay, ROI frame-difference detection, per-trial CSV + summary + evidence image, offline `--selftest`) and its procedure in `docs/test_log.md`; results still to be measured | None |
| 2026-12-06 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Vision / Control / Logger | Fixed 3 issues flagged by Krystian's review: reset LPF via `step_ball_filter` on re-acquisition / large dt gaps (prevents false velocity spikes), switched `segment_maze` ball masking to circular `detect_ball` contour (preserves black Otsu walls), and added truthful CSV timing columns (`t_queue_ms`, `t_proc_ms`, `t_frame_to_cmd_ms`) + bounded `EnricoESP32Actuator` ACK polling in `src/main.py` & `src/logger.py` with unit tests | Contracts A, B, C (`v1.0`) preserved; CSV additive columns backward-compatible with MATLAB `e0r2` |
| 2026-12-07 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Vision / Tools / Bench | Measured post-`ThreadedCamera` `GENERAL WEBCAM` latency (`63.4 ms` optical+display+USB probe, `t_frame_to_cmd_ms = 4.84 ms`, `20.52 FPS`), verified `CAP_DSHOW` ignores OpenCV exposure overrides (`-1.0`/`-4.0`), fixed silent Windows non-ASCII `cv2.imwrite` failures (`save_image_unicode` / `cv2.imencode`) in `src/vision.py`, `src/main.py`, `tools/measure_cam_latency.py`, and `tools/test_step_latency.py` + unit test, and aligned M3 bench plan with Enrico's `exp/2026-12-06-pid-sizing` | None (Contracts A, B, C `v1.0` preserved) |
| 2026-12-07 | Lorenzo Montineri (with team) | `exp/2026-12-02-paper-maze-e2e` | Bench / Control | Ran `tools/test_step_latency.py` (`36/40` valid: overall median `109.0 ms`, mean `118.3 ms`), measured static-`H` tilt shift (`1.4 mm` roll `+6°`, `11.2 mm` mean / `13.9 mm` max pitch `+6°`) and optical `0.1°` ramp reversal deadband (`~3.1°` roll, `~2.6–2.9°` pitch + `0.3–0.6°` stick-slip steps; physical linkage play confirmed on `5.5 V / 1.5 A` PSU). Added peak/valley `BacklashCompensator` (`backlash_roll_deg`, `backlash_pitch_deg`, `backlash_hysteresis_deg`) in `src/control.py` + `src/config.py` + unit test; validated live on `0.1°` ramp (`roll 3.1°→1.3°` at `b=2.0°`, `pitch ~2.7°→0.8°` at `b=1.8°`, zero over-compensation) and set M3 starting PD (`0.035/0.0/0.0275`) in `config/system_config.json` | Contracts A & B (`v1.0`) preserved; Contract C backward-compatible additive fields (`default=0.0`) |
| 2026-12-07 | Lorenzo Montineri (with team) | `exp/2026-12-02-paper-maze-e2e` | Bench / Handover | Added brief-dropout command hold (`src/main.py`) + motion-blur `ball_hsv` tuning (`v_high=105`, `min_circularity=0.30`); ran M3 `--open-plate` on new solid polystyrene black ball (`171330` PWM ON `7.1–70.7 s`, `0.035/0.0/0.0275`; `172313` limit-cycle `0.050/0.006/0.038`). Archived 5 curated CSVs in `docs/bench_data/` and wrote [`docs/handoff_enrico_20261207.md`](./handoff_enrico_20261207.md) for MATLAB `state_model` retune | Contracts A, B, C (`v1.0`) preserved |
| 2026-12-07 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Control / Vision / Bench | Cross-checked Enrico's MATLAB Step 5 (`2ec64f5`) and implemented **S1** (`integral_deadband_mm` in `SingleAxisPID`), **S2** (`BallJumpGate` single-frame outlier filter in `src/vision.py` & `src/main.py`), and **S3** (`pid.reset(reset_backlash=False)` across failsafe in `src/control.py` & `src/main.py`), with unit tests (**13/13 PASS**). Bench-validated `>20 mm` spherical blue ball across 3 archived CSVs (`175831`, `182009`, `182819`): Option A (`182009` clean center window `69.9 s`) zeroed mean error (`-0.29 / -0.61 mm`, `14.4 mm` median radial error, zero saturation/failsafe); lower backlash (`2.6/2.2`, `182819`) stalled on stick-slip. Restored Option A + exact measured trim (`roll=+1.85°, pitch=+0.28°`) in `config/system_config.json` and documented results in `docs/test_log.md` Session 5 | Contracts A & B (`v1.0`) preserved; Contract C backward-compatible additive fields (`integral_deadband_mm`, `max_jump_mm`) |
| 2026-12-07 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Architecture / Config | Locked final hardware target in `CONTEXT.md` §2/§5 and set `maze.wall_mode="otsu"` in `config/system_config.json`: solid blue spherical ball (`>20 mm`), replacement servo arms to cut mechanical backlash (check `BRACCETTO`/`ASTA` vs Contract B and re-tune `trim`/`backlash_*`), thin cardboard walls with matte-black painted tops on white paper base (`calibrate_vision.py` needed next to narrow `ball_hsv` onto pure blue and lock `ball_radius_mm`) | Contracts A, B, C (`v1.0`) preserved (flagging Contract B bump if new `BRACCETTO`/`ASTA` geometry differs) |
| 2026-12-13 | Enrico Ganora | `exp/2026-12-13-phone-backlash` | Bench / Config | Set `maze.ball_radius_mm = 10.05` (caliper Ø 20.1 mm, 4.35 g → 1.02 g/cm³ solid ball, $K_g = 5/7\,g$ confirmed). Added `tools/measure_backlash_phone.py`: phyphox remote accelerometer on the plate + 0.1° up/down/up staircases per axis → backlash loop width (command deg), gravity-level trim at band center (180° phone flip removes sensor bias) and tilt gain; `--selftest` on a synthetic play model PASS. Run after the Dec 13 linkage shimming to retune `backlash_*` and `*_trim_deg` | Contracts A, B, C (`v1.0`) preserved (geometry unchanged) |
| 2026-12-13 | Lorenzo Montineri | `exp/2026-12-02-paper-maze-e2e` | Bench / Tools / Config | Merged `exp/2026-12-13-phone-backlash` (`7efbc1e`), hardened `tools/measure_backlash_phone.py` for iPhone Wi-Fi latency (5-attempt HTTP retry + thread-safe 50 ms ESP32 keepalive thread; `--selftest` PASS), ran full `--span 3.0 --step 0.1` sweep (`roll: b=2.24°, trim=+1.18°, gain=1.23, max_step=0.59°`; `pitch: b=3.10°, trim=+0.63°, gain=1.16, max_step=0.51°`), archived `docs/bench_data/backlash_phone_20261213_113254.{csv,png}`, updated `config/system_config.json` and `docs/test_log.md` Session 6 | Contracts A, B, C (`v1.0`) preserved |
