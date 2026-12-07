# PID config for the solid ball — handoff, 7 December 2026

From Enrico to Lorenzo, answering [`docs/handoff_enrico_20261207.md`](https://github.com/monti8403/robotic-labyrinth-solver/blob/exp/2026-12-02-paper-maze-e2e/docs/handoff_enrico_20261207.md). Simulation only: the config below still has to be confirmed on the bench.

## Config to try (no code change)

```json
"kp": 0.025, "ki": 0.003, "kd": 0.025, "integral_limit": 200.0,
"backlash_roll_deg": 3.0, "backlash_pitch_deg": 3.0, "backlash_hysteresis_deg": 0.2
```

Expected from the model (solid ball, measured backlash, step of 30–50 mm, start on either side of the gap):
- nominal: ball within about 6–7 mm of the target, slow residual oscillation of about 12 mm peak-to-peak, no saturation;
- with spread (loop delay 170–270 ms, backlash ±0.25°, trim ±0.25°, servo stick-slip 0.3–0.6°): median 7.5 mm, 90% of cases within 10–12 mm, worst 26–30 mm, never diverging;
- with `ki = 0` the ball stays about 16 mm off target because of the trim error, so the integral is needed.

Why these values:
- **Backlash compensation close to the measured band (3.3° roll, 2.8° pitch) is what removes the limit cycle.** With 1.2/1.0 and 1.6/1.4 the model reproduces today's oscillations. Lowering kp/kd alone does not help.
- **Hysteresis 0.2, not 0.4**: with 0.4 the compensator flips too late and the error grows to 9–10 mm.
- **No PID reaches ±5 mm with ≤ 5 mm peak-to-peak**, in any case. The residual comes from servo stick-slip, not from the gains.

**Second choice** if the oscillation exceeds about 15 mm peak-to-peak: `kp 0.020, ki 0.005, kd 0.024, integral_limit 100, backlash_roll_deg 3.3, backlash_pitch_deg 3.0, hysteresis 0.2`.

**Bench test:** start from the centre (104, 98.5) and give steps of 30–50 mm on each axis. If the pitch makes the plate chatter back and forth near the target, the compensation is too high: lower it to 2.6–2.8.

## What today's data say (checked from the raw CSVs)

1. **PWM was switched off before the end of both runs** (`t_uart_write_ms = 0`, `uart_ack_rtt_ms = -1`). Run #1 is under control only from 7.06 to 70.67 s, run #2 from 6.59 to 36.91 s. The "stable hold at 21/35 mm with command (0.80, −0.15)" of run #1 is with PWM off: that command was never sent.
2. **Run #1 was not stable.** Under control it oscillates 90–110 mm peak-to-peak, with commands up to ±6°. The ball stops off target only after a failsafe, which resets the compensators to direction 0, so the plate sits in the full gap.
3. **In run #2 the integral is not the cause of the limit cycle.** It reaches 127 of 200 (< 0.8°). The cause is under-compensated backlash plus stick-slip, with a long effective delay. In the model, the run #2 gains without backlash or friction are stable.
4. **Delay.** The step test gives 106 ms median (114 ms with the PC time) for the first motion of the plate after a 3° step. In closed loop, the command correlates with the ball acceleration 4–5 frames later (about 200–245 ms): with small commands the servo is slower. The model reproduces both runs only with an effective delay of about 220 ms, the same as the 231 ms "apparent" delay of 2 December. The config was chosen to hold from 170 to 270 ms.
5. **Backlash + friction at reversal:** 3.3° roll, 2.8° pitch (handoff: 3.1 / 2.6–2.9). Stick-slip median 0.42° roll, 0.23° pitch. The timeouts and outliers of the latency test are almost all reversals that stay inside the gap.
6. **PC time frame → command:** 7.8 ms in the runs (handoff: 4.8 ms).

## Suggestions for the code (`src/`, yours to decide)

- **False detections kick the plate.** Run #2 has isolated velocity spikes (vx 414 mm/s with the ball still, t 4.0 and 6.5 s): `-kd·v` saturates the command for one frame. Probably from the looser `v_high 105` / `min_circularity 0.30`. Rejecting position jumps larger than about 15 mm in one frame would remove them.
- **The failsafe resets the backlash compensators to direction 0**, so after a dropout longer than 500 ms the plate stays in the full gap until the command moves by the hysteresis. Keeping the direction across the reset would avoid it.
- **Power supply (hypothesis):** 1.5 A for two MG945, which draw up to 1.2 A each in stall (TowerPro). A supply of at least 3 A is the cheapest test against the stick-slip.

## Where things are

- [`hardware/simulation/state_model_v2/`](hardware/simulation/state_model_v2/): steps 1–4 of the MATLAB model updated for the solid ball (`J = 2/5 m r²`, `Kg = 122.3 mm/s²/°`), with outputs and results in Italian. Gains for the solid ball from the linear design: `0.0294 / 0.0028 / 0.0231` (the 6 December gains × 0.84).
- [`hardware/simulation/state_model_v2/passo5_py/`](hardware/simulation/state_model_v2/passo5_py/): vectorised Python model of one axis that replicates `control.py` (PID, conditional integration, peak/valley `BacklashCompensator`), with servo, stick-slip, backlash, delay, noise and dropouts. `sim.py` has a self-check; `RISULTATI_passo5_py.md` has the results.
- [`hardware/simulation/bench_analysis_20261207/`](hardware/simulation/bench_analysis_20261207/): analysis of today's CSVs (`ANALISI_banco_0712.md`, scripts, reduced CSVs with a `pwm_active` column). The scripts read the raw CSVs from `docs/bench_data/` of `exp/2026-12-02-paper-maze-e2e`.

Still open: a MATLAB cross-check of the config (in progress) and the CSV of the bench test with this config.
