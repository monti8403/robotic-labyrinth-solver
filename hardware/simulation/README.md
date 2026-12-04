# MATLAB simulation e0r2: ball, PID and servo commands on the real hardware model

> **Status: draft, still to be reviewed.** The model, its calibration and the suggested gains have not been reviewed by the team yet. Treat the numbers below as preliminary, not as final tuning values.

Owner: Enrico Ganora (Hardware & Integration). Branch `exp/2026-12-02-pid-simulation`, built on `exp/2026-12-02-paper-maze-e2e`.
Script: `simulazione_labirinto_e0r2.m` (MATLAB R2026a, about 1 minute with F5). Figures: `figure_e0r2/`.
Code comments and figure labels are in Italian; this document is the English summary.

## Conclusions

1. **The loop delay is the bottleneck, not the gains.** In the first real closed-loop run (`docs/bench_data/closedloop_enrico_20261202_190233.csv`), the ball reverses its acceleration **231 ms** after the tilt command changes sign. The model reproduces this only with about **150 ms of camera latency**, three times the 50 ms assumed before.
2. **The baseline gains (`kp 0.18, ki 0.01, kd 0.12`) are unstable with this delay.** The model loses the ball on the path, as the real run did (ball lost 1.9 s after arming).
3. **No PD gain set keeps the ball inside the corridor with today's delay.** Over `kp 0.01–0.12`, `kd 0–0.10`, `ki 0`, nothing stays within ±5.5 mm of the A\* path (25 mm corridor, 14 mm ball). The least bad is **`kp 0.08, ki 0, kd 0.07`**: goal in 5.7 s, but 12.3 mm maximum deviation, and it does not reach the goal in the worst case.
4. **With 50 ms of camera latency the same kind of PD works:** `kp 0.08, kd 0.10` stays within 5.5 mm and reaches the goal in 11.1 s.
5. **Open loop (no PID) fails:** tilts computed in advance from the path and sent blind leave the ball off the plate. The 2° backlash eats most of a 2° tilt, and nothing corrects the error.

`ki = 0` everywhere, so the proposed controller is a **PD** (derivative on measured velocity, as in `src/control.py`). The integral term was not swept: with backlash and stiction an integrator tends to hunt around the waypoint, and the baseline `ki 0.01` is small anyway. This is untested.

## How to proceed

1. **Split the 231 ms.** Run `tools/measure_cam_latency.py` to measure the camera latency on its own. The run only gives the total: the model cannot tell camera latency from servos slower under load.
2. **If the camera is the cause, cut the frame buffering.** The likely cause is `cap.read()` returning frames that waited in the driver buffer. Options: `CAP_PROP_BUFFERSIZE = 1` (not honoured by every backend, so check it with the probe), or a grabber thread that keeps only the latest frame. Then log a new closed-loop run.
3. **Measure the backlash on each axis separately** (phone inclinometer, servos powered and still). The pin clearance (Ø5 in Ø6.4 holes) is the main suspect.
4. **For M3 before the delay is fixed:** start from `kp 0.08, ki 0, kd 0.07` rather than the baseline. Expect oscillation and keep `SPACE` ready; on the simulated path this PD still does not stay within 5.5 mm.
5. **Retune in simulation with the new numbers:** set `m.latCam` and `m.gioco` in section 3 and point section 4 to the new CSV.
6. **Investigate the x coupling** (see Validation): command a pure roll tilt with pitch at trim and check which direction the ball takes in the rectified image.

## What the model contains

| Element | Value | Source |
| :--- | :--- | :--- |
| Kinematics | Contract B geometry, closed-form IK identical to the firmware (max difference 4.8e-5°), forward kinematics tabulated | Contract B, `tools/run_unit_tests.py` table |
| Servo command | `NEUTRO_US {1456, 1558}`, `US_PER_GRADO 11.1`, integer µs, 1000–2000 µs, PWM period 20 ms | firmware e0r2 (`US_PER_GRADO` is estimated) |
| Servo speed | 282 °/s | assumption (no load) |
| Backlash | 2° peak-to-peak on roll and pitch, as a play operator | measured with a phone inclinometer (axis not recorded) |
| Ball | hollow 14 mm, inertia factor 3/5, no viscous damping | `docs/test_log.md` |
| Rolling resistance | 0.1° | pitch stiction half-band 1.1° minus half the backlash (1.0°) |
| Trim, signs, clamp | roll +2.0°, pitch −0.9°, `invert_x = invert_y = true`; ±6° clamp after adding the trim | `config/system_config.json`, `src/control.py` |
| Vision | frame period 48 ms, centroid noise 0.1 mm, LPF 4.5 Hz, velocity by difference | measured in the run (median period; noise 0.06–0.08 mm at rest) |
| Controller | `SingleAxisPID` with conditional integration, `axes_to_tilt`, `WaypointManager` (8 mm, starts at index 1), HOLD at goal | replica of `src/control.py` and `src/main.py` |
| Delays | PC 4.5 ms, serial 2.3 ms, camera **150 ms** | measured, measured (half ACK RTT), **calibrated** on the run |

## Validation against the real run

From the first command sent after arming (first row with an ACK, `t_s = 12.58 s`): same start point, waypoints and gains. The plate starts at the first command, because the PWM was off before arming and the ball was held by stiction.

Delay metric: for every sign change of the effective command (pitch and roll relative to trim), the time until the ball velocity reaches its extremum, i.e. until the plate actually crosses level. The same metric is computed on the real run and on the simulation.

| | Command → ball reversal | RMS error x | RMS error y |
| :--- | :--- | :--- | :--- |
| Real run | **231 ms** | | |
| Model, camera 50 ms (previous assumption) | 123 ms | 34.2 mm | 26.1 mm |
| Model, camera 150 ms (calibrated) | **242 ms** | 28.9 mm | 22.8 mm |

- **y:** amplitude and period of the swing are roughly reproduced (`f1_validazione.png`).
- **x:** not reproduced. In the real run the ball moves in x together with y. A rotation of the image axes relative to the plate axes (tested up to ±40°) does not explain it. Possible causes, not verified: paper not flat, pitch trim error, unmodelled coupling.
- Only 1.9 s of data are usable (the ball is lost afterwards), so this is a check of the delay and of the instability, not a precise identification.

## Path test

Path: the A\* waypoints of `docs/bench_data/screenshot_waypoints.json` from the start point (119.4, 93.1) mm, 138 mm to the goal. Lateral margin: (25 − 14)/2 = 5.5 mm, measured as the distance from the A\* polyline.

| Case | Result | Max deviation | Servo X [µs] | Servo Y [µs] |
| :--- | :--- | :--- | :--- | :--- |
| No PID: rest-to-rest profile per segment, 2° peak, inverse dynamics of the nominal model | leaves the plate | — | 1295–1516 | 1336–1556 |
| Baseline PID `0.18 / 0.01 / 0.12` | leaves the plate | — | 1114–1746 | 1210–1786 |
| Least bad PD `0.08 / 0 / 0.07` | goal in 5.7 s | 12.3 mm | 1116–1745 | 1210–1785 |
| same, worst case | does not reach the goal | — | 1114–1744 | 1457–1526 |
| PD `0.08 / 0 / 0.10` with 50 ms camera | goal in 11.1 s | 5.5 mm | 1234–1588 | 1331–1562 |

Worst case: camera 200 ms, servos at half speed, backlash 4.6° roll and 2.0° pitch. That is the backlash that would explain the measured stiction on its own: roll half-band 2.4° vs pitch 1.1°.

In the gain map (`f4_scostamento.png`, right) only three cells reach the goal with the calibrated delay. The 50 ms point sits at the edge of the grid (`kd 0.10`), so a better one may exist beyond it.

Figures:
- `f1_validazione.png`: real run vs model with 50 ms and 150 ms camera latency.
- `f2_percorso.png`: trajectories on the path; the grey band is indicative of the corridor.
- `f3_comandi_servo.png`: µs sent to servo X (pitch) and servo Y (roll), with and without PID.
- `f4_scostamento.png`: lateral deviation over time, and the kp–kd map of the maximum deviation.

## Notes

- **Trim:** the stiction sweep uses the midpoint of the two breakaway angles, which cancels a symmetric backlash. So `roll_trim = +2.0°` is a real level offset, not backlash.
- **Stiction asymmetry:** with 2° of backlash the pitch stiction is fully explained (0.1° left for rolling resistance), the roll stiction is not. Either the roll axis has more play, or the paper is not flat there.

## Limits

- Ideal mechanics apart from backlash: no flexing, no servo deadband, `US_PER_GRADO` estimated.
- The servo speed under load is unknown. The camera latency is calibrated as a total and could partly be servo lag.
- One real run, 1.9 s long. The x-axis behaviour of the real run is not reproduced.
- The corridor margin is measured from the A\* polyline, not from the real wall image.
