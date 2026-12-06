# PID sizing — conclusions and points to discuss

Team meeting, Monday 7 December 2026. Work done by Enrico on 6 December, **in simulation only**: no hardware was available. The full explanation, with theory, figures and every decision, is in the technical report [`PID_sizing_report_e0r0.md`](hardware/simulation/state_model/report/PID_sizing_report_e0r0.md).

## What was done

We built a minimal model of one plate axis (ball + plate + the PID as in `src/control.py`, without the conditional anti-windup and the frame-by-frame α) in MATLAB and Simulink, in four steps:

1. Ball physics.
2. PID without delay.
3. Camera sampling and loop delay, estimated from the 2 December closed-loop log, then the PID gains sized with the course method (transient requirements).
4. Check of those gains with saturation, servo speed and plate backlash, calibrated on the same log.

## Conclusions

1. **Model.** Per axis, the ball acceleration is proportional to the plate tilt: 102.7 mm/s² per degree, for a hollow ball. This is enough to size the PID.
2. **Without delay, every set of gains tried so far is stable.** The 2 December gains are too high for the measured delay (next points): the delay alone is enough to explain the lost ball. Backlash may have contributed (point 7); the model does not reproduce the real oscillation exactly.
3. **Loop delay ≈ 121 ms** (2.5 frames), measured on the first step of the 2 December log: command written → ball seen moving in the frame. The 231 ms used before is the *apparent* delay at command reversals and is not the loop delay. This comes from one run and must be measured on the bench.
4. **The 2 December gains (kp 0.18 / ki 0.01 / kd 0.12) only tolerate 54 ms of delay**, so they are unstable with 121 ms. This matches what we saw.
5. **The gains planned for M3 (kp 0.08 / ki 0 / kd 0.07) sit exactly at the stability limit** (they tolerate 122 ms). In the model they oscillate: 17% overshoot, 37 s to settle.
6. **Proposed gains: kp 0.035 / ki 0.0034 / kd 0.0275**: kp and kd about 5 and 4 times lower, ki about 3 times lower. They were sized for 150 ms, for margin, with overshoot ≤ 10%, and tolerate up to 303 ms of delay.
7. **Backlash is the real blocker.** With the 2° plate backlash, the PID does not move the plate at all while the error is below (b/2)/kp:
   - 29 mm with the proposed gains;
   - 12.5 mm with kp 0.08.

   These are the values with the plate starting in the middle of the gap. A real plate rests on one side, so the dead zone is between 0 (towards the side it rests on) and b/kp (57 mm with the proposed gains) in the other direction.

   The integral cannot help, because `integral_limit` = 25 caps it at 0.085°. With more integral the plate moves, but a **limit cycle of 67 mm peak-to-peak** appears.
8. **Compensating the backlash in software works in simulation.** The command gets an extra ±b/2 in the direction it is moving, so the servo jumps the gap. The system then behaves as if there were no backlash: within ±2 mm of the target in 1.1 s, with a residual oscillation of 1.1 mm peak-to-peak caused by the servo deadband. It still works with 76 ms of extra delay (1.6 s).
9. **More overshoot (more integral) barely changes when the ball arrives.** The three designs share kp and kd, so the ball reaches the target after about 1.1–1.25 s in all of them. The S ≤ 20% and 30% designs take 3.6–3.8 s to enter ±2 mm only because their overshoot (3.6 and 5.5 mm) leaves that band. With the S ≤ 10% design the ball enters at 1.1 s, then stays 1.0–1.5 mm above the target for several seconds: that slow tail is the "6 s settling time" of step 3. More integral only speeds up recovery when the plate is off level by 0.5°: 20 s, then 8 s, then 5 s. So the choice depends on how well the trim is calibrated.
10. **Still open:**
    - From the 2 December log, camera latency and servo speed cannot be separated.
    - At command reversals the model reacts 76 ms earlier than the real run.
    - **Roll servo stiction (hypothesis).** The roll breakaway band is 4.8° against 2.2° on pitch, and the first step suggests the roll backlash is only 1–2°. If ~2.6° of the band is stiction in the servo, no small correction gets through, even with compensation.

## Points to discuss and decide

1. **Bench tests, in this order** (Krystian for testing, Enrico for hardware):
   1. Slow ramp on roll, 0.1° at a time, with a phone on the plate. If the plate moves in 2–3° jumps, the servo stiction is real.
   2. Backlash measured per axis and in both directions.
   3. Total loop delay with `tools/test_step_latency.py`: at least 30 trials, steps of 1° and 4°, both directions.
   4. Camera-only latency with `tools/measure_cam_latency.py` or an LED in the frame, after `ThreadedCamera`.
2. **M3 starting gains.** The current plan says kp 0.08 / ki 0 / kd 0.07, which is at the stability limit. Should M3 start with the proposed gains plus backlash compensation instead?
3. **Backlash compensation in the code** (Lorenzo owns `src/` and `config/`). Is it worth implementing?
   - It needs a measured backlash per axis in `system_config.json`, as a new additive field (Contract C stays backward compatible).
   - It needs hysteresis on the direction, otherwise camera noise makes the servo chatter.
   - It is a few lines.
4. **Integral settings.** Keep `integral_limit` = 25? Integrate only near the waypoint (about ±20 mm, as other projects do)?
5. **Overshoot target.** ≤ 10% (faster arrival) or ≤ 20% (faster trim recovery). Decide after the trim is measured.
6. **Camera latency.** Every millisecond less allows a higher gain. The maximum stable kp is 0.172 at 100 ms, 0.136 at 121 ms, 0.102 at 150 ms and 0.054 at 231 ms. Options: manual exposure, MJPG, more fps, always using the latest frame.
7. **Static homography (for Lorenzo).** When the plate tilts, the maze shifts in the image by up to ~4 mm on roll and ~8 mm on pitch at 6°, while the waypoints stay fixed. Does it matter for path following?
8. **Simulation status.** This model replaces e0r2 for PID sizing. It is the MATLAB "e0r3" planned after Lorenzo's review. Keep it as the reference for Delivery 3 and the oral presentation?

## Where things are (branch `exp/2026-12-06-pid-sizing`)

- `MEETING_PID_sizing.md`: this file.
- [`hardware/simulation/state_model/report/PID_sizing_report_e0r0.md`](hardware/simulation/state_model/report/PID_sizing_report_e0r0.md): the full report, to study for the oral exam.
- [`hardware/simulation/state_model/`](hardware/simulation/state_model/) `passo1` … `passo4`: the MATLAB scripts. Each one rebuilds its Simulink model when run (F5); comments are in Italian. Steps 3 and 4 read the log from `docs/bench_data/`.
