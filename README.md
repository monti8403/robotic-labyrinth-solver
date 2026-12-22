# Autonomous Modular Robotic Labyrinth Solver

**Course:** Visión por Computador — Máster Universitario en Automática y Robótica (ETSII – UPM)  
**Professor:** Dr. Ramón A. Suárez Fernández  
**Repository Purpose:** Complete, reproducible software, calibration tools, firmware integration, real-time logging, and verified literature references for Delivery 3 (Final Defense & Evaluation).

A camera looks at a 220 x 220 mm labyrinth from above. The program finds the walls and the ball, plans the way to the goal and tilts the plate with two servos, 60 times a second.

![Run screen](docs/img/studio_run.png)

**How the code works:** [study guide, PDF in Italian](docs/Guida_codice_labirinto_e1r0.pdf), with the vision chapter linked to the course lessons.

## Quick Start (Windows)

1. Install Python 3.10 or newer.
2. Connect the iPhone by USB, open the iMuninn app and connect the ESP32 by USB.
3. Double-click `Labyrinth_Studio.bat`. The first start installs the packages and takes a few minutes. The ESP32 port is found automatically.
4. On the **Run** screen:
   1. Clear hands and shadows from the plate and press **Rescan walls**.
   2. Choose the points with **Set start** and **Set goal**, then click on the image.
   3. Turn on the servo power (SW1) and press **Arm servos**.
   4. Put the ball at least 30 mm from the edge and press **Calibrate level** (up to 60 s). Repeat it after moving the base or restarting the program.
   5. Press **Start run**. The ball goes to the start first, then to the goal.

**STOP** or the space bar turns off the servo pulses at any time. SW1 cuts the servo power.

The **Vision** screen shows each step live (markers, top view, walls, ball) with its settings: HSV ranges, threshold method, clean-up, ball shape. Changes act at once and are kept with **Save**.

![Vision screen](docs/img/studio_vision.png)

Other ways to start it:

```powershell
.\Labyrinth_Studio.bat --camera 0                                              # USB webcam instead of the iPhone
.\.venv\Scripts\python.exe -m src.main --config config\phone_config.json --dry-run  # no ESP32
.\.venv\Scripts\python.exe tools\run_unit_tests.py                             # offline tests
```

Messages go to `logs/studio.log`, and every session writes a CSV with one row per frame in `logs/`.

## First-time ESP32 setup

Flash `firmware/enrico_esp32_e0r2/Labirinto_ESP32_e0r2/Labirinto_ESP32_e0r2.ino`. With SW1 open, check the protocol:

```powershell
python firmware/enrico_esp32_e0r2/Cursori_labirinto.py --prova COM3
```

Run the same command without `--prova` to check neutral, direction and limits. The procedure is in `firmware/enrico_esp32_e0r0/Design_firmware_e0r0.md` §8.

## Repository Structure

```text
├── Labyrinth_Studio.bat      # Starts the program
├── config/
│   ├── phone_config.json     # Final configuration (iPhone), used by the launcher
│   └── ...                   # Webcam and big-ball presets, one archived bench preset
├── src/
│   ├── main.py               # Studio: per-frame loop, safety, commands to the ESP32
│   ├── vision.py             # Homography from 4 markers, walls, ball detection, Kalman filter
│   ├── planner.py            # Direction field from every cell to the goal
│   ├── relative.py           # Level calibration, then drive to start and goal
│   ├── level.py              # Level, gain and friction from the ball motion; delay prediction
│   ├── control.py            # Roll and pitch, backlash compensation, unstick pulses
│   ├── actuator.py           # ESP32 link, simulated board
│   ├── ui_run.py, ui_vision.py, theme.py, ui_tk.py   # Interface and camera thread
│   └── config.py, logger.py  # JSON configuration, CSV log
├── tools/                    # iPhone capture, latency and backlash measurements, simulator, tests
├── firmware/                 # ESP32 programs: enrico_esp32_e0r2 is the one in use
├── hardware/                 # CAD and wiring
└── docs/                     # Study guide, test log, bench data, references
```

## Results

With the calibrated level, 38 of 41 **Start run** drives reached the goal on the same labyrinth. The 3 failures had one cause, now fixed; the final version has been run 2 times, both to the goal. Details and earlier tests are in [`docs/test_log.md`](docs/test_log.md).
