# Review — Vision, Maze Solving and PID (2026-12-13)

*Author: Enrico Ganora (with Claude). Branch `docs/2026-12-13-vision-maze-review`, based on `exp/2026-12-02-paper-maze-e2e` @ `ff8bf10`. Documentation only: no file in `src/`, `config/` or `tools/` is changed.*

**Scope.** `src/vision.py` (markers, homography, wall segmentation, ball detection, filters), `src/planner.py` (A* and waypoint pruning), `src/control.py` (PID, backlash compensator, `WaypointManager`), the parts of `src/main.py` that connect them, and `config/system_config.json` as used for the M4 labyrinth (black-topped cardboard walls on white paper, `wall_mode = "otsu"`, solid blue ball Ø 20.1 mm).

**Method.** (1) Line-by-line reading of the code at `ff8bf10`. (2) Synthetic tests with the real `VisionPipeline`, planner and config (`docs/review_20261213_synthetic_checks.py`, Section 2). (3) Comparison with 12 published ball-in-maze and ball-on-plate systems; per-source notes, confidence tags and the full comparison tables are in `docs/research_similar_projects_20261213.md` (Section 4 here summarises them).

**Confidence.** Code findings and synthetic tests: verified. Bench numbers: quoted from `docs/test_log.md`. External sources: [P] = paper/thesis text read; [W] = web page or code read through a summarising fetch tool, to be re-opened before quoting numbers in the report.

---

## 1. Summary of findings

| ID | Severity | Area | Finding | Proposed fix |
|---|---|---|---|---|
| V1 | **Critical** | Ball detection | `ball_hsv` (H 0–122, S 0–232, V 0–105) accepts every dark pixel, including the black wall tops. When the ball touches a wall the two blobs merge and **the ball is lost** (test 2.1). | Blue-only window with a saturation floor (black has S ≈ 0); area 900–3 000 px, circularity ≥ 0.6; recalibrate with `calibrate_vision.py`. |
| V2 | **High** | Geometry | The homography is computed once and kept while the plate tilts. Measured apparent shift at ±6°: 1.4 mm roll, **11.2 mm mean / 13.9 mm max pitch** (`test_log.md`, 2026-12-07), comparable to the free width of a corridor. | Re-detect the 4 red markers every frame and recompute H (as in [S1], [S3]); keep the last valid H when a marker is missed. |
| P1 | **High** | Path following | The PID regulates to the next *corner* waypoint, up to 134 mm away (test 2.2) → up to 3.4° of P action. Acceptance radius 8 mm < residual orbit (40–57 mm p-p). The same waypoint-switching PID completed **0 %** of real maze runs at 55 Hz in [S2]. | Moving target ("carrot") on the dense A* path: nearest-point arc length + lookahead L ≈ 20–30 mm ([S1], [S6], pure pursuit [R1]). |
| C1 | **High** | Control | The backlash compensator adds ±b/2 in one step (b = 2.2–3.1°) at every reversal of the command; noisy velocity makes the command reverse often (172 flips > 2° in one run on 2026-12-07). Under-compensation stalls, over-compensation kicks. No source uses this scheme. | Smooth the inverse (ramp instead of step), reduce velocity noise (V4), consider dither; real fix is mechanical/servo (C4). |
| C2 | Medium | Control | Integral Ti = kp/ki ≈ 3.1 s with a ±5 mm deadband. Working classical systems keep Ki = 0 ([S8], [S10]) or slow (Ti = 10 in [S4]); integrator + dead zone "builds up then flings the ball" ([S9]); our own Step 4 simulation showed a 67 mm limit cycle with more integral. | Bench A/B: PD (ki = 0) with trim from the phone measurement vs current PID; keep integral only for slow trim if the group keeps the PID. |
| C3 | Medium | Control | Derivative acts on −kd·v (good for holding a point). With a moving target it brakes the wanted motion too. | With the carrot: D on (v − v_ref), v_ref along the path tangent. |
| C4 | Medium | Hardware | No inner plate-angle loop: open-loop hobby servos with ~3° small-signal deadband (phone sweep 2026-12-13). All the successful systems have one (velocity-mode Dynamixel [S1], [S2]; industrial drives [S4]); [S4] reports control was infeasible until the backlash was removed with gearboxes. | Supply ≥ 3 A; servo with smaller deadband or velocity mode; inclinometer feedback if time allows. |
| V3 | Medium | Geometry | Elevated features (ball centre at +10 mm, wall tops at +h) projected with the plate-plane homography; the camera is clearly oblique. | Measure camera and wall height; add the shift to `safety_margin_mm` or back-project the ball at z = r ([S1]). |
| V4 | Medium | Estimation | Velocity = difference of an EMA output; the ~110–200 ms loop delay is not compensated. No source has a delay as large as ours (theirs: 18–100 ms). | Kalman filter with the tilt as input (ẍ = (5/7)·g·θ, as [S2], [S3]) and forward prediction by the measured delay; simpler alternative: finite difference of the mean of the last 4 positions ([S1] default). |
| P2 | Medium | Planning | One plan per run, no check that the ball is still on the corridor. | Async replan (A* 70–100 ms) on large cross-track error, or periodically (every 5 s in [S6]). |
| P3 | Medium | Planning | Line-of-sight pruning pulls the path to 12.9 mm from wall faces at corners (median 22 mm): 2.9 mm of real clearance for a ball oscillating ±20 mm. | Carrot on the unpruned path (P1) or `los_min_clearance_mm` 6–8 mm. |
| V5 | Medium | Walls | Otsu on wall tops is sensitive to cast shadows and to the visible wall sides. | Diffuse light; check `logs/last_walls_bin.png` before each run; if start/goal fall inside an inflated cell, relax inflation until a path exists ([S6]). |
| V6 | Low | Camera | Exposure cannot be set through DirectShow on this webcam (`test_log.md`); [S1] uses a 55 fps global-shutter camera. No source documents motion-blur handling. | Strong diffuse light; try MSMF or 640×480 at 60 fps if supported; search the ball in a predictive window ([S1], [S4]). |
| P4 | Low | Goal | At `goal_reached` the command goes to neutral and the ball rolls away. | Keep the PID on the goal point, or end in a goal pocket. |
| V7 | Low | Markers | Corner ordering by x+y / x−y fails near 45° of image rotation. | No action with the current mount (~14°). |

Already good and worth keeping: full-resolution inflation before downsampling, exact EDT, admissible A* with the clearance cost inside *g(n)*, diagonal corner-cutting check, asynchronous planning, single-frame jump gate, hold-on-dropout, conditional-integration anti-windup, derivative on measurement, per-frame timing log. On planning our cost-weighted A* on a 100×100 grid is at least as elaborate as the documented demos (90×90 BFS/A* in [S6], RRT* in [S5]).

---

## 2. Evidence from synthetic tests

`python docs/review_20261213_synthetic_checks.py` (no hardware). Images are drawn in the rectified 500×474 px frame (0.416 mm/px): white floor, 3 mm black wall tops, ball Ø 20.1 mm, `ball_radius_mm = 10.05`.

### 2.1 Ball next to a black wall (V1)

Ball BGR (95, 40, 12) → HSV (110, 222, 95), a dark blue inside the current window; wall tops HSV (0, 0, 25).

| Scene | Current `ball_hsv` | Blue-only window (H 100–130, S ≥ 120, V ≥ 40) |
|---|---|---|
| Ball free, 25 mm from walls | found, error 0.2 mm, circularity 0.91 | found, error 0.2 mm |
| Ball touching a wall | **not found** | found, error 0.2 mm, circularity 0.90 |

The window was tuned on 2026-12-07 on open white paper, where nothing else is dark. In the maze the ball touches walls at every corner, so it disappears there and the 500 ms failsafe can trigger. Real thresholds must come from `calibrate_vision.py`; the principle (a saturation floor that black cannot pass) does not depend on them. Expected ball area π·(24.2 px)² ≈ 1 830 px.

### 2.2 Planning on a serpentine maze (P1, P3)

Border plus three 3 mm walls, corridors ≈ 45 mm, start (25, 25) mm, goal (180, 180) mm.

- A* succeeds in **70–100 ms** (2 942 expanded nodes, 231 cells).
- After pruning: 13 waypoints, segments 134, 17, 17, 33, 90, 17, 11, 21, 111, 24, 24, 3 mm.
- Distance from wall faces along the path: median **22.0 mm** (corridor centre ≈ 21 mm), minimum **12.9 mm** at corners.

With kp = 0.025 °/mm a 134 mm target gives 3.4° of P action at the start of each straight; the ball reaches the corner fast and the derivative alone must stop it. A carrot 20–30 mm ahead keeps the P action below ~0.75°.

---

## 3. Details of the main changes

**V2 — per-frame homography.** `main.py` computes H only when `vision.H is None`. The markers are on the plate, so recomputing H each frame maps the plate to the rectified image at the current tilt: walls segmented once stay valid and the ball is measured in the plate frame, which is what the controller needs. It also removes the tilt-correlated fake velocity that a static H feeds to the derivative. Cost: one HSV threshold and `findContours` per frame (few ms, less with windows around the last marker positions). [S3] does exactly this ("the maze is stationary in the rectified images even when the maze is moved"); [S1] goes further with `solvePnP` on a calibrated camera.

**V3 — parallax.** For a point at height *h*, the error after the plate-plane homography is ≈ *h·d/Z* (*d* horizontal distance from the camera nadir, *Z* camera height). From `manual_corners_px` the board is imaged at 1.85 px/mm on the top edge and 2.14 px/mm on the right edge: the camera is oblique. Example with **assumed** Z = 500 mm, d = 150 mm: ball centre (10 mm) → 3 mm, wall top (20 mm) → 6 mm, both above `safety_margin_mm` = 1.5 mm. To measure at the bench: camera height and wall height.

**P1 / P3 / C3 — carrot following.** Keep the dense A* path as a polyline in mm; each frame project the ball on it → arc-length progress *s* (monotone, small backward steps allowed); target = point at *s + L*; near the goal clamp to the goal; feed the existing PID, with D on (v − v_ref). This is the pure-pursuit idea [R1], the nearest-point progress plus 5-point lookahead of CyberRunner [S1], and the "closest cell + 5" target of [S6]. It turns the residual orbit into a cross-track error instead of a stall at a waypoint.

**C1 — backlash compensation.** `BacklashCompensator` switches between −b/2 and +b/2 when the command reverses by more than 0.2°. With b = 3.1° each reversal is a 3.1° step, i.e. a kick at the frequency of the command reversals, which the velocity noise multiplies. The 2026-12-13 phone sweep shows that after a reversal the plate stays still for ~3° of command and then catches up in ~0.5° jumps: a stick-slip deadband, most likely in the servo (on 2026-11-28 the free horns started only after 150–170 µs of slow ramp, ≈ 2.7° of plate). The documented treatments are a constant offset plus saturation [S6], a feed-forward angle map plus disturbance observer [S2], an integral dead zone [S9], and removing the play mechanically [S4]; dither is suggested but not tested in [S4]. A smoother inverse (ramp of the ±b/2 over ~0.5–1° of command) is a small change to try; supply ≥ 3 A and a better servo address the cause.

**C2 — integral.** The group decided to keep a PID. The literature and our own simulations agree that integral action plus a dead zone feeds a limit cycle. A one-run A/B test (ki = 0 vs 0.008, same trim from the phone sweep) would show whether the integral is worth it now that the trim is measured.

**V4 — estimation and delay.** Measured delay: ~110 ms median from command to visible plate motion (`test_log.md`, step test 2026-12-07) and ~150–200 ms to ball acceleration (`HANDOFF_PID_20261207.md`, branch `exp/2026-12-06-pid-sizing`). Every documented system runs at 18–100 ms; the two slowest ([S6] 11–12 Hz, [S8] 10 Hz) call the regime marginal. A Kalman filter with the commanded tilt as input ([S2], [S3]; K_g = 122.3 mm/s²/° for our solid ball) can predict the current state from a ~100 ms-old frame.

---

## 4. Comparison with similar working projects

| Topic | Ours | Similar projects | Gap |
|---|---|---|---|
| Plate tilt in the image | Static H | Markers re-detected every frame; tilt from `solvePnP`; ball back-projected at z = r [S1]; tracked homography [S3] | **Yes** (V2, V3) |
| Ball detection | HSV + circularity, global search | HSV + contour in a predictive window, global search only when lost [S1]; local window [S4]; min enclosing circle [S6] | Small (V1 tuning, windowing) |
| Camera | ~30 fps webcam, auto exposure | 55 fps global shutter, blue markers distinct from the board [S1] | Hardware |
| Velocity | Difference of EMA | Finite difference of mean of last 4 [S1]; Kalman with tilt input [S2], [S3] | Medium (V4) |
| Walls / grid | Otsu + closing + dilation, 100×100, EDT | Binarise + 90×90 max-pool + buffer [S6]; adaptive threshold + inflation [S5] | None; ours is richer |
| Planner | Cost-weighted A*, one plan | A*/BFS replanned every 5 s [S6]; RRT* [S5]; hand-defined path [S1], [S2] | Small (P2) |
| Target selection | Next corner, switch at 8 mm | Nearest-point progress + lookahead [S1]; closest cell + 5 [S6]; 3rd next corner (NMPC) [S2]; switch at 7 mm = PID baseline, 0 % completion [S2] | **Yes** (P1) |
| Inner loop | None (position servos, ~3° deadband) | Velocity-mode motors [S1], [S2]; cascaded industrial drives [S4] | **Hardware** (C4) |
| Controller | Decoupled PID, kp 0.025 °/mm, Ti ≈ 3.1 s, Td = 1 s | RL [S1]; NMPC [S2]; PD with Ki = 0 [S8], [S10]; PID Ti = 10, Td = 1.1 [S4]; PID fails on the real maze in [S2] and [S3] | Structure similar; integral faster (C2) |
| Dead zone / friction | ±b/2 step compensator + integral deadband | Constant offset [S6]; feed-forward map + observer [S2]; integral dead zone [S9]; gearboxes [S4] | C1 |
| Delay handling | None | Recurrent policy [S1]; Kalman [S2], [S3]; 1-frame delay in phase-margin analysis [S8] | V4 |
| Reported result | Open plate: 14.4 mm median radial error, 40–57 mm p-p orbit | Sine path PID 6.0 mm RMS, real maze PID fails, learner 3.8 mm [S3]; 76 % success [S1]; NMPC 28 % vs PID 0 % [S2] | — |

**Reading.** The systems that clearly work on a real maze do two things we do not: they measure the plate (pose every frame, or an inner angle/velocity loop) and they run fast (55 Hz) with model-based or learned control. Classical PID with waypoint switching is reported to fail on the real BRIO maze even at 55 Hz [S2], [S3]. Our maze is simpler (wide corridors, no holes), so a PID is still reasonable, but the gains are not the bottleneck: tilt measurement, target selection, delay and the servo deadband are.

---

## 5. Assessment for the report

*(Ready to paste in the report, English.)*

The vision and planning pipeline follows established practice and is, in some respects, more complete than comparable student and research prototypes: the maze is rectified from four colour markers, walls are segmented automatically with Otsu thresholding and morphology, obstacles are inflated at full resolution before an exact distance transform, and a cost-weighted A* keeps the planned path near the corridor centre while preserving optimality. The main limitations are found at the interfaces between perception, planning and control, not in the individual algorithms. First, the homography is estimated once while the plate tilts by up to ±6°, which shifts the measured ball position by up to 14 mm relative to the wall map; working systems re-estimate the plate pose in every frame [S1], [S3]. Second, the controller is asked to reach corner waypoints in sequence, a scheme that the literature reports as insufficient on real mazes even at 55 Hz [S2]; tracking a target that moves along the path with a fixed lookahead [S1], [S6] is better suited to a system whose residual oscillation is larger than the waypoint acceptance radius. Third, the loop delay of about 110–200 ms is longer than in any documented system, and the hobby servos show a stick-slip dead zone of about 3° without an inner angle loop; the most successful systems rely on velocity-controlled actuators or mechanically stiff drives [S1], [S2], [S4]. These factors, rather than the PID gains, set the residual oscillation of 40–57 mm peak-to-peak measured on the open plate. The proposed corrections — a saturation-based colour window for the ball, per-frame homography, carrot-based path following and a Kalman predictor — are inexpensive and stay within classical, explainable methods.

---

## 6. Priority for the next bench session

1. **V1** — recalibrate `ball_hsv` on the real maze (blue only, saturation floor), narrow area/circularity; check that the ball stays detected while touching each wall. *Do this before any maze run.*
2. **V2** — per-frame homography with fallback to the last valid H.
3. **P1 + C3** — carrot following on the dense path (also fixes P3).
4. **C2** — one A/B run PD vs PID with the phone-measured trim; **C1** — smoothed backlash inverse.
5. Measure camera height and wall height (V3); check `logs/last_walls_bin.png` (V5).
6. **V4 / P2** — Kalman predictor, then replanning, if time allows. Hardware: supply ≥ 3 A (C4).

---

## 7. References

External sources (details and confidence per source in `docs/research_similar_projects_20261213.md`):

- [S1] T. Bi, R. D'Andrea, "Sample-Efficient Learning to Solve a Real-World Labyrinth Game Using Data-Augmented Model-Based Reinforcement Learning", ICRA 2024, arXiv:2312.09906 [P]; code https://github.com/thomasbi1/cyberrunner [W].
- [S2] Gaber, T. Bi, R. D'Andrea, adaptive NMPC for a real-world labyrinth game, CDC 2024, arXiv:2406.08650 [P] (completion table read through fetch [W]).
- [S3] K. Öfjäll, M. Felsberg, "Combining Vision, Machine Learning and Automatic Control to Play the Labyrinth Game", SSBA 2012, arXiv:1604.00975 [P].
- [S4] Persson, Wadman, "Self-Playing Labyrinth Game Using Camera and Industrial Control System", MSc thesis, Lund University, 2014, https://lup.lub.lu.se/student-papers/search/publication/4522749 [P].
- [S5] Avvienash, Maze-Solving-Robot, https://github.com/Avvienash/Maze-Solving-Robot [W].
- [S6] UC Berkeley EE106A/206A final project team 7, https://sites.google.com/berkeley.edu/106206afinalprojectteam7/implementation [W].
- [S8] Micho731, ball-and-plate-pid, https://github.com/Micho731/ball-and-plate-pid [W].
- [S9] mbergerman, "Ball balancing system with PID control", https://mbergerman.github.io/en/ball-balancing-system-pid-control [W].
- [S10] Cornell ECE 5725 Spring 2024, "Ping Pong Ball Balance", https://courses.ece.cornell.edu/ece5990/ECE5725_Spring2024_Projects/01%20Friday%20May%2010/06%20Ping%20Pong%20Ball%20Balance/public/report/index.html [W].
- [R1] R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm", Carnegie Mellon University, CMU-RI-TR-92-01, 1992.

Internal evidence: `docs/test_log.md` (Sessions 4–6), `docs/bench_data/backlash_phone_20261213_113254.*`, `HANDOFF_PID_20261207.md` and `state_model_v2/` on `exp/2026-12-06-pid-sizing`, issue #2 (direction-dependent servo neutral, 2026-11-28).
