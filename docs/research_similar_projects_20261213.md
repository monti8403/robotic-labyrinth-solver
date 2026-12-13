# Similar working projects: vision, maze solving and control (raw research notes)

Date of research: 2026-12-13. Language: English. Purpose: compare with our pipeline (static homography, HSV ball, Otsu walls, cost-weighted A*, LOS waypoints, decoupled PID per axis, ~30 Hz, 110-200 ms loop delay).

## Reading conventions (read this first)

- **[PRIMARY]** = I read the paper/thesis text itself (PDF text extracted locally). High confidence.
- **[FETCH]** = the page/README/code was read through a web-fetch tool that returns an AI summary of the page. Numbers were copied from that summary, not from my own reading of the raw page. Medium confidence. Re-open the URL before quoting in the report.
- **[SNIPPET]** = only a search-result snippet, source not opened (403/404/too large). Low confidence; listed only so you know it exists.
- "Inference" = my own reasoning, never stated by a source.
- Numbers (fps, latency, accuracy, gains) are only given where the source states them. "Not reported" means I looked and did not find it, not that it does not exist.
- One correction found while checking: the fetch summary of the CyberRunner HTML page said "11 million steps"; the PDF text says "1 million time steps (equivalent to 5.05h at 55Hz)". The PDF is right (1e6/55 Hz = 5.05 h).
- **Excluded as evidence:** `github.com/monti8403/robotic-labyrinth-solver` appeared in search. Its README describes exactly OUR pipeline (UPM, Vision por Computador, ESP32 "enrico" firmware, 100x100 cost-weighted A*, LOS pruning, dual PID). It is our own project, not independent evidence.

---

## S1. CyberRunner (ETH Zurich) - Bi & D'Andrea, ICRA 2024

- Paper: https://arxiv.org/abs/2312.09906 (title: "Sample-Efficient Learning to Solve a Real-World Labyrinth Game Using Data-Augmented Model-Based Reinforcement Learning") [PRIMARY]
- Code (AGPL-3.0): https://github.com/thomasbi1/cyberrunner ; docs: https://cyberrunner.readthedocs.io [FETCH]
- Works? Yes, demonstrated: N = 50 runs, 76% success, 15.73 s +/- 0.36 s vs human best 15.95 s (Table I). Video linked from https://www.cyberrunner.ai (https://youtu.be/zQMKfuWZRdA, not watched). Caveat: they report the policy is "greedy" near holes and this causes failures.

**Vision**
- Camera [PRIMARY + docs FETCH]: See3CAM_24CUG, wide-angle, USB3, **global shutter** (docs), 1920x1200 RGB at 55 fps, mounted 20 cm above the plate centre (paper) / ~25 cm (current docs, with Dynamixel XL330 motors). Exposure/gain settings: not reported in paper or hardware docs.
- Ball: blue steel ball (same size/weight/material as the original). Corner markers: blue. Reason given: "great contrast to the mostly green and red dominant color of the labyrinth" [PRIMARY].
- Detection [PRIMARY]: tracking "using predictive windows centered on the previous estimate" of ball and markers; inside the window: hand-tuned HSV mask -> contours -> centre of mass. HSV values not in the paper.
- Code details [FETCH of raw .py files, medium confidence]: ball HSV H 89-121, S 172-255, V 21-255; ball search window ~50 px (150/3) around last position, because processing is on a 3x downscaled image (640 wide); corner windows ~22-50 px; lost corners -> next frame falls back to wider fixed search windows; a robust-Gaussian centroid helper is used (internals not read).
- **Plate tilt handling [PRIMARY]**: markers are re-detected EVERY frame; with a calibrated camera model (OCamCalib fisheye toolbox, MATLAB) and the known marker positions, plate inclination (alpha, beta) is estimated each frame with "infinitesimal plane-based pose estimation". Ball position in the plate frame comes from ball pixel + plate pose + camera model. [FETCH of code]: plate pose via OpenCV `solvePnP` (SOLVEPNP_ITERATIVE) on 4 undistorted corner dots; camera pose is localised once on the first frame from 4 FIXED markers on the outer frame; the 4 plate markers are modelled at height H_BORDERS = 22 mm above the maze plane.
- **Parallax/ball height [FETCH of code]**: ball is back-projected as a ray intersected with the plane at z = ball radius above the plate (R_BALL = 6 mm in code), i.e. explicit ball-height correction. Fact (code): this is done every frame with the current tilt.
- Wall information: not extracted by vision for planning. A hand-defined path is given; walls enter only through a 64x64 RGB rectified patch (6 cm x 6 cm, 1 mm/px per code) around the ball, fed to the RL agent.
- Latency / motion blur: end-to-end latency NOT reported; exposure NOT reported. The paper says velocities are not given to the policy because the recurrent policy infers them from history.

**Estimation (code, [FETCH], medium confidence)**
- ROS node `cyberrunner_state_estimation_node.py` is configured with `fps=55.0`, `estimator="FiniteDiff"`, `FiniteDiff_mean_steps=4`: i.e. the DEFAULT velocity estimate is a finite difference of the mean of the last 4 positions, not a Kalman filter. Alternatives `KF` and `KFBias` exist in `estimator.py`.
- KF: state [x, y, vx, vy], model ddx = -(5/7) g * angle (constant-velocity + plate-angle input, g = 9.81), process noise from an assumed angle sigma of 10 deg (KFBias: 1 deg), measurement sigma 1e-4 (units not shown), no outlier gating; NaN measurement -> skip update.
- Pitfall noted in my read of the code: no latency compensation anywhere in the estimation node; frame published once per camera frame.

**Path representation / progress [PRIMARY]**
- Path = sequence of waypoints connected linearly, chosen to match the path drawn on the board (number of waypoints not stated).
- Progress l(k) = path distance of the path point nearest to the ball. Reward r = l(k+1) - l(k). Deviations from the path are NOT penalised ("the optimal trajectory of the ball does not necessarily coincide with the given path").
- Observation to the policy: ball (x,y), plate angles (alpha, beta), and **n_p = 5 equally spaced points along the path starting at the point closest to the ball** (a lookahead window; they find 5 slightly better than the theoretical minimum of 2).
- Terminal states: ball falls in a hole, or the policy "cheats" by skipping part of the labyrinth (nearest-point progress jumps).

**Control**: not PID. DreamerV3 recurrent policy; action = two angular velocity commands; motors (Dynamixel MX-12W) run their internal velocity-control mode; control rate 55 Hz; ~5 h of real-world training; data augmentation by mirroring the maze (exploits symmetry). Inner servo loop: yes, in the motor (velocity mode). Gains/anti-windup/derivative filter: n/a. Latency handling: implicit (recurrent policy). Backlash/stiction: not modelled, learned; the paper lists stiction, surface irregularities and nonlinear knob-plate coupling as the difficulties.

**Relevance for us**: (1) tilt is measured every frame, ours is not; (2) ball-height back-projection; (3) predictive ROI tracking; (4) global-shutter camera at 55 fps and markers in a colour distinct from board; (5) path progress = nearest-point arc length, with a 5-point lookahead window (a "carrot" set), directly transferable to a classical controller.

---

## S2. Adaptive NMPC for a real-world labyrinth game - Gaber, Bi, D'Andrea (ETH), CDC 2024

- https://arxiv.org/abs/2406.08650 (PDF text read) [PRIMARY]; video referenced in paper: https://youtu.be/2LkszVNbXv8 (not watched)
- Same hardware as CyberRunner: camera 55 Hz, 1920x1200; two velocity-controlled Dynamixel motors; ROS2.
- Works? Yes, but modest: Table II (25 runs each) full completion PID 0%, linear MPC 12%, nonlinear MPC 28%; average distance covered 12.6% / 46.3% / 64.4% of the path; completion time linear MPC 81.0 s, nonlinear MPC 58.0 s (from fetch summary of Table II, [FETCH]; the PDF text confirms the success framing and "the PID shows the correct behavior but is not able to complete the full labyrinth").
- Vision: colour+contour masking of blue ball and corner markers (details deferred to their ref [5]).
- Estimation [PRIMARY]: Kalman filter on a linear model, state [x, vx, y, vy, alpha, beta]; ddx ~ -(5/7) g alpha; plate angles integrated from motor velocity commands (d alpha/dt ~ k1 * omega1, small angle). Latency values: NOT reported; only that strings and springs between knobs and plate cause slippage and delay.
- Path/target selection [PRIMARY]: underlying path = list of corners given to the system. High-level NMPC (N = 100, Ts = 30 ms, ~100 ms solve, ~10 Hz) targets the **third next corner** on the path from the current ball position, receding horizon. Low-level MPC (N = 18, ~5 ms, 55 Hz) tracks the HL path, with the 15th HL point as reference/terminal. The baselines (cascaded PID and linear MPC) follow waypoints and **switch to the next waypoint when the ball is within 7 mm; one waypoint is always chosen so the next one is in line of sight**.
- Control details for the PID baseline: cascaded PID block diagram (Fig. 10: PID x3 + labyrinth + state estimator); gains, tuning method, anti-windup, derivative filter NOT given in the text I read.
- Disturbances [PRIMARY]: Luenberger disturbance observer (gain 0.04 on the two disturbance channels) for the uneven base plate; heuristic freezes the disturbance estimate for one cycle on wall hits (the observer otherwise mistakes wall contact for disturbance); **feed-forward angle map** recorded over 3 forward/backward runs and interpolated (converged after three iterations; they say it is enough to complete full runs without the observer, and best performance combines both).
- Pitfalls they report: uneven base plate causing unexpected angle changes, wood pores increasing static friction, ball-wall bounces highly nonlinear, string/spring slippage and delay. Wall impacts are the main failure mode; HL solver can exceed its 200 ms budget.
- Control summary: structure = 2-layer MPC (inner = motor velocity loop); gains by model (identified k1, k2 not stated); rate 55 Hz LL / ~10 Hz HL; latency: not explicitly compensated (state estimator only); friction/backlash: feed-forward angle map + disturbance observer; accuracy: only completion rates above.

**Relevance**: confirms (a) classical PID with waypoint switching at a few mm fails on the real BRIO maze even at 55 Hz; (b) lookahead of ~3 path corners; (c) a **learned static feed-forward map of plate offsets** is how they treat board irregularities (our analogue: per-position/axis neutral offset and backlash ±b/2).

---

## S3. Öfjäll & Felsberg (Linköping), "Combining Vision, Machine Learning and Automatic Control to Play the Labyrinth Game" (SSBA 2012; arXiv 2016)

- https://arxiv.org/abs/1604.00975 (PDF text read) [PRIMARY]; summary page https://lacuna.tiptreesystems.com/work/combining-vision-machine-learning-and-automatic-control [FETCH]
- Works? Yes on a flat test maze and on the real BRIO maze: RMSOE (RMS orthogonal deviation from the desired path): scenario 1 sine path PID 6.0 / LWPR-2 3.5 / LWPR-4 3.7 mm; scenario 2a PID 15.5 / 11.5 / 6.5 mm; 2b only LWPR-4 (5.6 mm); real maze: PID did not finish (oscillations with increasing amplitude near edges), LWPR-4 3.8 mm (values from the Lacuna summary [FETCH]; the PDF figures agree qualitatively). No fps, no video in what I read.
- Vision [PRIMARY]: top camera (model/fps not stated). Maze assumed planar, lens distortion negligible -> **homography from four coloured markers with known positions, which are detected and tracked** (so the homography follows marker motion; "the maze is stationary in the rectified images even when the maze or camera is moved"). Ball found by **background subtraction in the rectified image** (approximate-median background model) after removing the large differences from the white/black maze contrast.
- Estimation [PRIMARY]: Kalman filter with a linear model of servo (second-order, proportional servo with gearbox) + ball (ddy = c(theta+theta0) - d dy), system identified with standard methods. Direct finite-difference velocity is "drowned in noise" (their words).
- Path/targets [PRIMARY]: deterministic path planning: "a desired ball position is selected from a fixed path depending on the current ball position"; for learning controllers the desired state is a velocity of constant speed directed towards the selected point. They note a "tendency to cut corners" attributable to the path planning algorithm.
- Control: hand-tuned dual PID (one per maze axis; gain values NOT given in the text I read); LWPR inverse-dynamics learner trained online with PID as teacher; PID is the fallback where the learner has no data. Inner servo loop: servos use their own internal proportional loop (modelled in the Kalman filter). Authors' conclusion: both LWPR controllers beat PID in all scenarios, "it should be possible to design a much better traditional controller".
- Pitfalls: nonlinearities near walls/edges, uneven surface changes dynamics by position; PID integral needs time to adjust after the dynamics change.

**Relevance**: closest classical architecture to ours (homography from markers + Kalman + PID on path). Evidence that plain PID oscillates near edges on the real maze.

---

## S4. Persson & Wadman, "Self-Playing Labyrinth Game Using Camera and Industrial Control System", MSc thesis, Lund University, 2014

- https://lup.lub.lu.se/student-papers/search/publication/4522749 ; PDF https://lup.lub.lu.se/student-papers/record/4522749/file/4522762.pdf (full text read) [PRIMARY]
- Works? Yes for ball-position control through the labyrinth with camera feedback (qualitative; plots of setpoint step responses). Path planning (A*) was implemented but NOT used by the clients; a hand-specified setpoint list was used. No video seen.
- Camera: Axis P3367 network camera, up to 1600x1200 at 30 fps; tracking runs ON the camera at 320x240 (3 px/cm): average 19 ms/frame (deadline 33 ms met ~99%), but the measured total cycle time is slightly more than 2x, giving ~20 fps at 95% probability. Camera -> PLC network latency measured: mean ~0.9 ms. "The speed of the tracking algorithm is the major contributor to delays."
- Ball detection: background subtraction (short-term + long-term background models combined), local-window search using image moments (local pixel mass sum M00 as detection criterion instead of a global threshold); typical tracking error 1 px. Kalman prediction "did not improve the localized search" so it was dropped. Weaknesses reported: slow ball is absorbed into the background; light direction biases the centroid to the brighter side of the ball. No homography/plate-tilt compensation reported (camera fixed above a plate that tilts only a few degrees).
- Path/targets: list of waypoints/setpoints; "the setpoint is changed to the next waypoint" when the ball is close enough (error below a threshold) - same scheme as ours.
- **Control [PRIMARY]**: cascaded: servo drives have their own cascaded current/velocity/position loops (bandwidth 250 rad/s for position/velocity, current loop 2000 rad/s); outer ball-position PID (per axis) in the PLC with setpoint weighting, derivative gain limit N, tracking-based anti-windup. Table 5.2: K = 0.08, Ti = 10, Td = 1.1, Tt (reset time) = 30, N = 20, beta = 1, max servo acceleration 120 * 3.6 deg/s^2 (units of K and times not spelled out in the table; positions in pixels per the plots, time presumably seconds - verify before quoting). Gains hand-tuned ("relatively low gain, large derivative gain to prevent overshooting; integral time used primarily to overcome friction"). Plate angle output limit +/-3 deg. A low-pass filter is applied to the measured position before the derivative term. Event-based variant was considered and rejected (integral will not overcome friction if P is too small).
- **Backlash / friction**: "The system in its original state, **without the gearboxes**, would not have made the control feasible. Despite large efforts ... no satisfactory results were achieved. With the gearboxes added, the system performs well." Remaining issue: ball "locked" near the setpoint by friction; authors suggest higher integral gain or dither compensation (not implemented). Manual angle calibration without an inclinometer gave a stationary offset that was "hard to overcome".
- Accuracy: no steady-state error number; plots show long rise times and the locked-position effect.

**Relevance**: the only source that explicitly measures camera latency and states that mechanical backlash made control infeasible until removed; gives a PID with derivative-on-measurement + filtered input + tracking anti-windup.

---

## S5. Avvienash/Maze-Solving-Robot (GitHub), ball-in-maze tilt platform

- https://github.com/Avvienash/Maze-Solving-Robot [FETCH]
- Works? Claims yes: 100% maze-solving success on 3 maze designs (avg 1 min / 2.5 min / 2 min; rerouting needed in 0/5/4 of 10 runs); demo video in repo (Solving.Vids.mp4, not watched). Goal reached within 5 mm tolerance. Evidence is the author's own report.
- Hardware: Raspberry Pi 4 (vision, planning), PSOC 5LP for servos, two Dynamixel AX-12 on a 2-DOF gimbal; Pi Camera V2 16.5 cm above a 15 cm maze, camera "always perpendicular", no homography.
- Ball: black ball on white floor, red walls; ball isolated from the blue/green channel; Gaussian blur + adaptive threshold -> 4-connected blobs -> aspect-ratio and area filters -> centre. Processing on 200x200 downscaled frames: capture ~1 ms, detection <2 ms. Live feed at 30 fps (UI).
- Walls: red channel, blur, adaptive threshold -> binary occupancy map; map inflated to keep clearance.
- Planning: **RRT*** rooted at the goal (tree reusable for replanning), obstacles near the ball removed so the ball is not treated as wall; typical planning time 15-30 s. Path = waypoint list from ball to goal.
- Target selection: advance to next waypoint when within an error threshold; ball far from path -> replan with existing tree; at last waypoint the platform returns to flat; ball lost -> platform to neutral.
- Control: per-axis PID on position error -> servo angle; gains and tuning method not given; servo angle limit +/-50 steps (~+/-14.5 deg); end-to-end latency not reported.
- Pitfalls reported: outdoor light drops ball detection to 65-70% and maze detection to 50%; PID struggles in complex mazes (slow, occasional path deviations); **PID tuning depends on ball size** (retune if the ball changes); wall contact depends on the 6 mm base; suggests MPC as future work.

---

## S6. UC Berkeley EE106A/206A final project team 7 (Sawyer arm tilts a 3D-printed maze)

- https://sites.google.com/berkeley.edu/106206afinalprojectteam7/implementation [FETCH]
- Works? Presented as a working demo (no quantitative results; I did not find the video).
- Setup: Logitech C270 720p at 30 Hz on a tripod above the maze; Sawyer arm joints 6/7 tilt a 5-inch PLA maze (1-inch walls); 14 mm marble.
- Ball: blur -> HSV range (chosen from sample frames) -> erode/dilate -> contours -> **minimum enclosing circle, kept only if radius > 5 px**, every frame. No homography/tilt compensation described.
- Walls: grayscale -> binarize -> **max-pooled into a 90x90 grid**; barrier cells get a buffer of neighbouring cells; if the ball/endpoint fall in a barrier/buffer cell the free space is expanded until a path exists (fix for the "ball in a shadowy corner" case).
- Planning: A* or BFS on the grid, recomputed on the first image and then **every 5 s**. **Target = cell index (closest cell to the ball + 5), capped at the last cell** -> fixed lookahead of 5 cells (grid resolution not stated for the physical cell size).
- Control: PID computing desired accelerations in x and y, converted to joint angles through 2D ball-and-beam dynamics; derivative from a moving average of the n most recent positions; **desired angle saturated at a small value; a small constant angle offset added to overcome joint dead zone**. Loop actually ran at **11-12 Hz**, "too slow to implement model-based controls". Gains not given. No end-to-end latency figure.

**Relevance**: constant-index lookahead (+5 cells), explicit dead-zone offset + saturation, same grid scale as ours (90x90 vs 100x100).

---

## S7. Kapitány & Szabó, "Development of a test bench to solve a simple labyrinth", Design of Machines and Structures 13(2), Univ. of Miskolc, 2023

- https://web.uni-miskolc.hu/dms/docs/DMS_vol13_nr2_2023/Kapitany.pdf ; DOI 10.32972/dms.2023.016 (full text read) [PRIMARY]
- Works? Only for a trivial S-shaped maze. Weak source; useful as a negative example.
- Vision: USB camera + OpenCV; colour filters (white background, dark-grey walls, orange ball); largest contour per colour, bounding rectangle for walls and centre for the ball. First attempt with OV7670 + Arduino Nano failed (image quality/repeatability). Camera in a semi-closed box to isolate from ambient light. No homography, no filter.
- Planning/control: bang-bang style rules comparing the X/Y coordinates of the centres of the wall and ball contours; no PID, no path planning. Future work: divide walls into sub-units and make gaps local goals.
- Lesson stated: colour contrast between ball/walls/base and camera sensitivity were studied first; enclosed lighting used.

---

## S8. Micho731/ball-and-plate-pid (GitHub) - camera-guided PD ball balancer, Raspberry Pi (documented tuning)

- https://github.com/Micho731/ball-and-plate-pid [FETCH]
- Not a maze, but the best documentation of control tuning found. Works? Yes, modest: ball stayed on the plate for 61 s of continuous balance in the demo, but "the ball stays on the plate but keeps moving instead of settling at the centre" (no positional accuracy quantified).
- Vision: colour-based ball detection (HSV re-tune needed with lighting); plate calibrated by clicking centre + four edges + crop box; servo poses (level, top, bottom, left, right) saved to `plate_calibration.json`. Camera fps not stated.
- Control structure: **PD** (Ki = 0 in final tuning; the page says the integral "barely acts"), loop ~10 Hz (100 ms), 3 servos via PCA9685. Final hardware gains: **Kp 0.25, Ki 0, Kd 0.08 in degrees per pixel** (page's wording; the unit of Kd time base not stated). Model-check gains for the plant models were different (Kp 2.5, Ki 0.1, Kd 1.2) and "not comparable to hardware".
- Tuning method: manual with live sliders; model-based tuning only as a next step. Derivative filter: not specified. Anti-windup: not specified. Output limit: servo travel about +/-5 deg around level.
- **Latency treatment**: analysis models "a 1-frame camera delay"; predicts 24 deg phase margin at 10 Hz for the refined model; a "solid-ball" model that predicted good gains was unstable at 10 Hz (-23 deg phase margin). Upgrade path: 30 Hz or more.
- Pitfall: oscillation near the plate edges; fixed by tighter servo-travel clamping and calibrated poses.

---

## S9. mbergerman, "Ball balancing system with PID control"

- https://mbergerman.github.io/en/ball-balancing-system-pid-control [FETCH]
- Works? GIFs of circle tracking; no numeric results.
- Vision: Logitech C920 on a Raspberry Pi 4B; downsize -> Gaussian blur -> HSV mask -> erosion/dilation -> largest contour -> centroid of enclosing circle. Fps/resolution not stated; image-to-plate mapping not described.
- Control: PID per axis; **derivative term uses a 5-tap moving-average low-pass**; integral saturated (anti-windup) and **a dead-zone on the integral input**; gains not given.
- Pitfalls reported: derivative amplifies detection noise -> platform vibration; windup; **actuator dead-zone: "the ball needs a minimum tilt to start moving, so small integral errors build up and then fling the ball once the threshold is reached"**; variable latency listed as a noise source (not quantified).

---

## S10. Cornell ECE 5725 (Spring 2024) "Ping Pong Ball Balance" final report

- https://courses.ece.cornell.edu/ece5990/ECE5725_Spring2024_Projects/01%20Friday%20May%2010/06%20Ping%20Pong%20Ball%20Balance/public/report/index.html [FETCH]
- Works? Yes for centring and catching a thrown ball (3 of 4 goals); no accuracy numbers.
- Vision: Pi camera, 680x480 capture, frames resized to 320x240; code requests FrameRate 100 (no measured fps reported). HSV detection first (orange ball confused with orange pad; white ball lighting-sensitive; circularity filter added), final: MOG2 background subtraction + opening + HoughCircles, then **CSRT tracker** because colour detection was "too slow for a fast-moving ball".
- Control: PID per axis, Kp = 0.2, Ki = 0.0, Kd = 0.8 (error units are pixels, derivative = error - last_error per frame, so Kd is per-frame); output angle = 90 + PID, clipped 40-140 deg; tuned manually over "hours". No derivative filter. Latency not measured. Servos "jittery"; higher-torque servos responded worse.

---

## S11. seniorx52, 2-DOF ball balancing plate (STM32 + OpenCV, PID/PD/LQR)

- https://seniorx52.github.io/Vision-Guided-Ball-Balancing-2DOF [FETCH]
- Works? GIFs (circle tracking, laser tracking, ball catch); only numeric claim "tracking performance up to 60 FPS" without test conditions. No quantitative accuracy.
- Vision: USB webcam, Python/OpenCV, HSV with trackbars; calibration to plate coordinates not described.
- Estimation: **Kalman + EMA** filter; Kalman supplies velocity for the control loop (model/noise not given).
- Control: selectable PID, PD (PV), LQR, custom; STM32F103 (Bluepill) FreeRTOS; 2x MG996R servos at 50 Hz PWM; **EMA filter on the controller output**; gains tunable online (Kp, Ki, Kd, EMA alpha); values not given. Latency not reported.

---

## S12. JasonJZLiu/BallBalancingTable (GitHub)

- https://github.com/JasonJZLiu/BallBalancingTable [FETCH]; video https://www.youtube.com/watch?v=9Cm7HZLUdoY (not watched)
- Works? Video demo linked.
- Raspberry Pi 4 + two MG996R servos (per search snippet) / RealSense D405 or any USB webcam, 60 Hz capture; pipeline: HSV masking -> erode/dilate -> contours -> moments -> PID to servo setpoints. No filtering besides morphology, latency and gains not stated.

---

## S13. Others considered (not usable as evidence)

- schwertJake/Ball-On-Plate-Machine https://github.com/schwertJake/Ball-On-Plate-Machine [FETCH]: the working system uses a resistive touchscreen (running median filter, ~10 ms PID loop); computer vision is only a planned revision, so it gives NO vision evidence. Still shows that a 10 ms loop with direct sensing is the easy regime.
- LKbrilliant Ball-Balancing-Bot https://lkbrilliant.github.io/2017/09/25/Ball_Balancing_Bot [FETCH]: colour tracking + 2 PID + Arduino Firmata; no gains, fps or accuracy on the page.
- Acrome BBT Maze Solver (Q-learning, no camera in current build) https://blog.quakelogic.net/ball-balancing-table-maze-solver-reinforcement-learning/ [FETCH]: maze matrix + Q-learning path, PID per axis; low relevance.
- PSU "RobLab: A testbed for integrated perception, planning, and control" https://pure.psu.edu/en/publications/roblab-a-testbed-for-integrated-perception-planning-and-control/ [SNIPPET only; page returned 403]: reported to use colour thresholds for walls and marble, A* and PID. Authors/year/camera not verified.
- Chalmers marble-maze MSc thesis (publications.lib.chalmers.se record 200498) [SNIPPET only; fetch failed as >10 MB]: MATLAB PID. Not verified.
- Obuda University "plate balancing 2d" tutorial [SNIPPET only; page 404 on fetch]: snippet claims "100 ms loop can only correct disturbances at around 10 Hz". Not verified; do not cite.
- Romeres et al., circular maze (arXiv 1809.04993) [abstract only]: dynamics learning benchmark, camera tracking, no details read.
- Not read: Frid et al. (gain-scheduled LQR, 78%) and Andersen et al. (frequency-domain controller, 75%); both are only known to me through the NMPC paper's summary in a search snippet. Treat as unverified.

---

## CONTROL section (all sources, side by side)

| Source | Structure | Inner plate-angle/servo loop | How gains were obtained | Gain values (units as stated) | Rate | Latency handling | Backlash / deadband / friction | Anti-windup / derivative filter | Reported accuracy |
|---|---|---|---|---|---|---|---|---|---|
| S1 CyberRunner | Recurrent DreamerV3 policy -> motor velocity commands | Yes, motors' own velocity mode | RL (~5 h real) | n/a | 55 Hz | Implicit (recurrent policy from history) | Learned, not modelled; lists stiction/knob coupling | n/a | 76% success, 15.73 s |
| S2 Gaber NMPC | Hierarchical NMPC (HL ~10 Hz, LL 55 Hz); PID and linear MPC baselines | Plate angles from integrated motor velocity (model), motors velocity-controlled | Model-based (k1,k2 not stated) | PID gains not given; observer L = 0.04 | 55 Hz (LL) | KF only; no explicit compensation | Feed-forward angle map (3 runs) + Luenberger disturbance observer; wall-hit freeze heuristic | n/a | PID 0% completion; NMPC 28%; waypoint switch at 7 mm |
| S3 Öfjäll | Dual PID + LWPR learner; Kalman estimator | Servo internal proportional loop, modelled in KF | PID hand-tuned; LWPR online | PID gains not given | not stated | Kalman filter model (position+velocity) | Learned position-dependent offsets; PID oscillates near edges | not stated | RMSOE 6.0 mm (sine, PID), real maze PID fails, LWPR-4 3.8 mm |
| S4 Lund | Outer ball-position PID per axis + inner servo drive cascade (current PI, velocity PI, position PID) | Yes, industrial drive, 250 rad/s | Drive auto-tuned (Mint Workbench); outer PID by hand | K 0.08, Ti 10, Td 1.1, Tt 30, N 20, beta 1; angle limit +/-3 deg | camera ~20 fps (95%) | Measured camera->PLC 0.9 ms; tracking time is main delay; Kalman not used | Gearboxes REQUIRED (no control feasible without); ball "locked" by friction; dither suggested, not done | Tracking anti-windup (Tt), derivative gain limit N, low-pass on position | 1 px tracking error; no steady-state number |
| S5 Avvienash | PID per axis on error to current waypoint | AX-12 servo internal | Manual (not stated) | not given | not stated | none | angle limit +/-14.5 deg; tuning depends on ball size | not stated | 5 mm goal tolerance |
| S6 Berkeley | PID -> desired acceleration -> angle via ball-and-beam model | Sawyer joint controller | Manual | not given | 11-12 Hz measured | none; model-based control judged infeasible at that rate | **Constant angle offset for dead zone + angle saturation** | derivative via moving average | none given |
| S8 Micho731 | PD (Ki off) | Servo open loop (PCA9685) | Manual with live sliders; plant model used for phase margin | Kp 0.25, Ki 0, Kd 0.08 (deg/px) | ~10 Hz | **Models 1-frame delay; phase margin 24 deg refined, -23 deg for naive model** | clamp servo travel +/-5 deg; calibrated poses | not specified | ball stays on plate 61 s, keeps moving |
| S9 mbergerman | PID per axis | servo | Manual | not given | not stated | none | integral dead-zone | integral saturation; 5-tap MA on derivative input | none |
| S10 Cornell | PID per axis | servo | Manual (hours) | Kp 0.2, Ki 0, Kd 0.8 (per-frame derivative, px error) | camera requested 100 fps, loop not measured | none | none | none | qualitative |
| S11 seniorx52 | PID / PD / LQR selectable | servo | Online GUI tuning | not given | not stated | Kalman + EMA | not stated | EMA on controller output | qualitative |

**Observations (facts vs inference)**
- Fact: none of the 11 sources reports an explicit Smith predictor, delay-compensated Kalman prediction, or backlash inverse compensator like our +/-b/2 feed-forward. The documented treatments are: constant dead-zone offset (S6), gearbox fix (S4), static feed-forward angle map (S2), clamp + calibrated poses (S8), integral dead-zone (S9). Our integral deadband +/-5 mm is the S9 idea.
- Fact: the working classical systems keep integral action off or slow: S8 Ki = 0, S10 Ki = 0, S4 Ti = 10 (units to verify) with the stated purpose "overcome friction when reference changes are small".
- Fact: derivative is always applied on measurement/filtered signal when documented (S4: low-pass on position and limited derivative gain N = 20; S9: 5-tap moving average).
- Fact: delay is small elsewhere. Reported loop periods: 18 ms (S1/S2, 55 Hz), 10 ms (S13 schwertJake), ~50 ms (Lund, ~20 fps), 83-91 ms (Berkeley, 11-12 Hz), 100 ms (S8). No source reports a 110-200 ms loop delay like ours; S8 and S6 are closest, and both note the regime is marginal (S8: naive model unstable at 10 Hz; S6: model-based control not attempted).
- Inference (mine): our kd/kp = 1 s and ki/kp = 0.32 1/s (Ti ~ 3.1 s) can be compared with S4 (Td 1.1, Ti 10, if both in seconds): similar derivative time, integral about 3x faster. With a ~110-200 ms delay and a deadband, a sustained limit cycle of the observed size is the expected behaviour of an integrator plus a deadband (S4 and S9 describe the same mechanism), but I have not simulated it.

---

## Vision and planning comparison table

| Technique | Used by | Evidence it works | Relevance for us |
|---|---|---|---|
| Markers re-detected every frame, plate tilt estimated (solvePnP / plane pose), ball back-projected to the plate plane at ball-radius height | S1 (code S1), S2 | Strong: 76% / 15.73 s, 50 real runs | High. Our static homography ignores tilt and ball height. Inference (my estimate, assumptions: camera ~0.5 m above plate, 110 mm half-width, tilt up to ~5 deg): corner-marker image shift ~2 mm and ball-centre offset up to r*sin(tilt) ~0.9 mm + perspective term. Needs our real camera height and tilt range before concluding. Cheap partial fix: re-run getPerspectiveTransform every frame (or every N) from the 4 detected markers (S3 does this) |
| Marker homography updated by tracking markers (not static) | S3 (Linköping) | Real maze, RMSOE 3.8 mm with LWPR | High, low effort; same hardware class as ours |
| Predictive ROI around the previous ball/marker position (~50 px window at 640 px width), global search only when lost | S1, S4 (local window) | Strong (S1) | Medium-high: speed, robustness to false blobs (e.g. red markers, reflections) |
| Global-shutter camera, 55 fps, markers/ball in a hue distinct from the board | S1 | Strong | Medium: ours is a ~30 fps webcam (shutter type unknown; inference: probably rolling). Exposure/motion-blur settings are NOT documented by any source |
| HSV mask + contour/centroid for ball | S1, S5, S6, S8, S9, S12 | Many working demos | Same as ours; extra filters: min enclosing circle with radius > 5 px (S6), aspect-ratio and area (S5), circularity (S10) |
| Background subtraction in the rectified image | S3, S4 | Works but slow ball gets absorbed (S4) | Low: our solid blue ball + HSV is simpler and more robust |
| Wall extraction by binarisation + occupancy grid (90x90, 100x100) with obstacle inflation | S6, S5 (red channel + adaptive threshold), ours | Working demos | Our Otsu + closing + dilation is consistent. Extra idea (S6): if the ball/goal falls into an inflated cell, relax the inflation until a path exists |
| Planner: A*/BFS on grid, replan periodically | S6 (every 5 s), S4 (implemented, unused) | Demo only | Ours is more advanced (EDT-weighted cost). Periodic replanning is a cheap robustness step |
| Planner: RRT* rooted at goal | S5 | Self-reported 100% | Low: slow (15-30 s) |
| Hand-defined waypoints matching drawn path + nearest-point progress (arc length) | S1 | Strong (reward and 5-point lookahead) | High: the controller target can be "nearest point on path + L" rather than "current waypoint within 8 mm" |
| Target = N cells ahead of the closest cell (+5) | S6 | Demo | High, trivial to try |
| Target = third next corner / waypoints with next one in line of sight, switch at 7 mm | S2 (and PID baseline) | PID baseline 0% full completion | Medium: same scheme as ours; even at 55 Hz it did not finish. Suggests the waypoint-chasing PID alone is the limiting factor, not just vision |
| Desired velocity of constant magnitude towards the selected path point | S3 | Real maze with learner | Medium: a velocity-reference (cascaded position->velocity->tilt) structure |
| Kalman filter with plate-angle input (ddx = -(5/7) g alpha) | S1 (code, optional), S2, S3 | Used on the best systems | Medium. Note S1's default is finite difference over 4 samples, not KF |
| Finite-difference velocity over a mean of the last 4 positions | S1 (default estimator in code) | Strong system | High: simple and proven; compare with our 1st-order low-pass + jump gate |
| Moving-average / EMA on derivative or output | S9, S11, S6 | Demos | Compare with ours |
| Feed-forward angle map of board irregularities + disturbance observer | S2 | Improves NMPC | Medium-high for our deadband/tilt offset |
| Remove mechanical backlash at the source | S4 | Enabling condition for the thesis | High: ties to our ~3 deg MG945 deadband (hardware, not software) |
| Velocity-mode inner servo loop (Dynamixel) | S1, S2 | Strong | High (inference): our hobby servos are position-only with deadband, so we lack the inner loop these systems rely on |
| RL / MPC controllers | S1, S2 | 76% / 28% | Out of scope; they exist because PID did not finish the real BRIO maze |

---

## Known pitfalls reported by sources (verbatim themes)

- Board irregularities, wood pores/static friction, string/spring slippage and delay, wall bounces (S2).
- Edge and wall nonlinearities make PID oscillate with growing amplitude (S3).
- Backlash/gear play: control infeasible until gearboxes were added (S4); ball locks near setpoint by friction (S4).
- Dead zone: integral builds up then flings the ball (S9); constant offset needed (S6).
- Derivative amplifies detection noise -> filter it (S4, S9).
- PID gains depend on ball size/mass (S5) and on lighting for HSV (S5, S8, S10).
- Loop rate 10-12 Hz makes model-based design marginal or unstable (S6, S8).
- Slow ball gets absorbed by a background model (S4); light direction biases the centroid (S4).
- Colour trackers too slow for fast balls -> ROI/CSRT tracker (S10).

## Not verified / gaps

- No source gives end-to-end vision-to-actuation latency except S4 (camera->PLC 0.9 ms; frame cycle ~20 fps) and the fact S1/S2 run at 55 Hz.
- No source documents camera exposure time or motion-blur handling for a ball maze.
- CyberRunner HSV ranges and the Gaussian-robust centroid internals (`gaussian_robust.py`, `masking.py`) were not read.
- PID gain values for S2 (PID baseline) and S3 are not in the text I read; may be in ref [5] of S2 or the longer report [1] of S3.
- Videos were not watched (S1, S2, S5, S12), so "works" rests on papers/READMEs.
