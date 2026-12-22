# Labyrinth Studio: simplified GUI (approved by Enrico, 2026-12-22)

**Why.** Final version for the delivery: easy to start, simple to use, and able to show and explain the computer vision to the professor, live and in the delivery video.

**Goals**
- One double click starts it. A missing phone or ESP32 is explained in the window and can be retried; it never closes the program.
- `Run` screen: board view, readiness checklist, Arm, Calibrate level, Start run, speed, set start/goal, STOP always visible.
- `Vision` screen: every vision setting in use, with the live result of each pipeline step (camera and markers, rectified view, masks, walls, inflated map, ball). Manual HSV tuning for markers, ball and walls. Wall methods Otsu / adaptive / manual / HSV stay, so they can be compared.
- One controller: Relative mode with calibrated level, Kalman filter, delay prediction and unstick pulses, always on.

**Non-goals.** No change to the driving behaviour, firmware or serial protocol. No Qt rewrite.

**Approaches.** CustomTkinter (picked: modern look, same Tk loop and timing) / plain Tkinter (dated sliders) / Qt (rewrite of the control loop host).

**Removed from the code.** Classic/smooth/cascade PID, Path-Frame, Carrot, waypoints, A*, auto-replan, open-plate, Auto-level, trim and backlash tuning widgets, tilt feedback and `tilt.py`, EMA filter, EDT heatmap, the geofence switch (the 5 mm border check stays on), and the two older GUI tools replaced by Studio (`calibrate_vision.py`, `level_platform.py`). Git history keeps them.

**Compatibility.** Old config files still load: removed keys are ignored.

**Checks.** Calibrated runs in the simulator identical before and after; unit tests; GUI test with synthetic frames; screenshots of every screen; bench run by Enrico.
