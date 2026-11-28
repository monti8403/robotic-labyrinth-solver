# Autonomous Modular Robotic Labyrinth Solver

**Course:** Visión por Computador — Máster Universitario en Automática y Robótica (ETSII – UPM)  
**Professor:** Dr. Ramón A. Suárez Fernández  
**Repository Purpose:** Complete, reproducible software, calibration tools, firmware integration, real-time logging, and verified literature references for Delivery 3 (Final Defense & Evaluation).

## Repository Structure

```text
Consegna Finale/
├── config/
│   └── system_config.json        # All physical dimensions, HSV bounds, PID gains, serial settings
├── docs/
│   ├── references_and_sota.md    # Verified academic citations & State-of-the-Art comparison
│   └── test_log.md               # Chronological bench test diary (for Actas & Delivery 3)
├── firmware/
│   └── enrico_esp32_e0r0/        # ESP32 Arduino firmware (closed-form IK, ramp, watchdog, ACK latency) + Cursori GUI
├── logs/                         # Experimental CSV timing & trajectory logs (generated at runtime)
├── src/
│   ├── config.py                 # Dataclasses + JSON config persistence
│   ├── actuator.py               # Abstract Actuator interface (Enrico ESP32, Zephyr PCA9685, Mock)
│   ├── vision.py                 # Homography (4 colored markers), Otsu/HSV maze segmentation, ball tracking + 1st-order LPF
│   ├── planner.py                # 100x100 Cost-Weighted A* (EDT penalty accumulated in g(n)) + LOS pruning
│   ├── control.py                # Decoupled Dual-Axis Digital PID (derivative-on-measurement, anti-windup, ±6° clamp)
│   ├── logger.py                 # Real per-stage latency & closed-loop state CSV profiler
│   └── main.py                   # Real-time 30 Hz closed-loop runner + failsafe watchdog + debug HUD
└── tools/
    ├── check_hardware.py         # Detect available COM ports and USB webcams (FPS/resolution check)
    └── calibrate_vision.py       # Interactive webcam calibration: exposure/distortion check, 4 markers (or 4-click), HSV sliders
```

## Quick Start

1. **Create virtual environment & install dependencies:**
   ```powershell
   python -m venv .venv
   .\.venv\Scripts\Activate.ps1
   pip install -r requirements.txt
   ```

2. **Bench Step 1 — Verify Hardware & Servo Mechanical Limits (Enrico's Firmware):**
   - Flash `firmware/enrico_esp32_e0r0/Labirinto_ESP32/Labirinto_ESP32.ino` to ESP32.
   - Run protocol check with **servos OFF** (SW1 open):
     ```powershell
     python firmware/enrico_esp32_e0r0/Cursori_labirinto.py --prova COM3
     ```
   - Calibrate neutral, µs/deg, direction, and safe mechanical limits using the GUI:
     ```powershell
     python firmware/enrico_esp32_e0r0/Cursori_labirinto.py COM3
     ```
   - Follow `firmware/enrico_esp32_e0r0/Design_firmware_e0r0.md` §8 and record all measured values in `docs/test_log.md`.

3. **Bench Step 2 — Webcam & HSV Calibration:**
   ```powershell
   python tools/check_hardware.py
   python tools/calibrate_vision.py --camera 0
   ```
   - Use `m` for manual 4-click corner calibration (before gluing markers) or automatic detection of 4 colored corner markers.
   - Tune HSV trackbars for corner markers and ball, inspect Otsu wall segmentation, and press `s` to save into `config/system_config.json`.

4. **Bench Step 3 — Run Closed-Loop System:**
   - Dry-run without ESP32 hardware (vision + A* + PID + CSV profiling):
     ```powershell
     python -m src.main --camera 0 --dry-run
     ```
   - Live closed-loop with ESP32 (`enrico` protocol):
     ```powershell
     python -m src.main --camera 0 --backend enrico --port COM3
     ```
   - Emergency stop at any time: press **`SPACE`** or **`q`** (immediately commands neutral / stop), or open hardware switch **SW1**.
