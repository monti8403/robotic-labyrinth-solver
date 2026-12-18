# Follow-up 2026-12-13 (evening): analysis of the 9 afternoon CSVs and next step

Branch reviewed: `exp/2026-12-02-paper-maze-e2e` at `7c56861` (Lorenzo, 15:40).
Data: `docs/bench_data/closedloop_enrico_20261213_{142638,143226,144602,144951,145327,150556,151821,152521,153033}.csv`.
Metrics reproducible with `python docs/review_20261213_csv_metrics.py docs/bench_data/closedloop_enrico_20261213_1[45]*.csv`.

## Results

Active rows = ball found and a target set. Stall = speed < 5 mm/s with the target > 15 mm away for at least 3 s.
Breakaway peak = highest speed in the 1.5 s after a standstill of at least 2 s.

| Run | Setup (from `docs/test_log.md`) | `>2°` command steps [/s] | Saturated frames | Time stalled | Longest stall | Breakaway peak |
|---|---|---|---|---|---|---|
| 142638 | waypoints, hysteresis 0.20° | 6.71 | 1 | 0% | 2.4 s | 96 mm/s |
| 143226 | classic PID + carrot, hysteresis 0.50° | 1.43 | 18 | 43% | 28.1 s | 99 mm/s |
| 144602 | classic, backlash 0.0° | 0.00 | 0 | 71% | 25.8 s | – |
| 144951 | classic, backlash 1.5° (table nudged by hand) | 0.19 | 0 | 57% | 43.0 s | 62 mm/s |
| 145327 | classic, backlash 3.0° | 1.11 | 0 | 38% | 25.8 s | – |
| 150556 | classic, wall-blocked replan | 1.49 | 15 | 38% | 9.8 s | 159 mm/s |
| 151821 | three modes switched live in one file | 1.20 | 195 | 27% | 23.0 s | 211 mm/s |
| 152521 | `cascade_vel`, active preset | 0.08 | 0 | 37% | 19.7 s | 190 mm/s |
| 153033 | `cascade_vel`, long route | 0.12 | 5 | 63% | 28.5 s | 262 mm/s |

## Reading

1. **Command chatter is solved.** The steps above 2° drop from 6.7/s to 0.08/s. The backlash sweep (144602, 144951, 145327) confirms that the ~3° dead zone is real: with 0° or 1.5° of compensation the ball barely starts.
2. **The remaining problem is stick-slip.** The ball is stationary 27–71% of the active time, regardless of the controller. With `cascade_vel` it breaks free at 190–262 mm/s even though `cascade_v_max_mm_s = 45`, because the plate has already tilted by the time the ball moves and the loop reacts about 110 ms later. The "jerks" now happen on a 10–30 s scale instead of 0.3 s.
3. **Stalls end at the controller ceiling.** In 153033 the pitch command stays flat at −4.09° from trim for 28 s. This equals `b/2 + kd·v_max + ki·integral_limit` = 1.5 + 0.54 + 2.1. The integral grows at only about 0.2°/s. Raising `integral_limit` lets the ball break free sooner, but harder; it does not remove the shot.
4. **No preset can be declared better from these runs.** Start and goal differ between runs, the base paper is lifted in BL, the table was nudged by hand in 144951, and in 151821 the modes were switched live. The CSV also does not record the controller or its parameters, so a run cannot be attributed from the file alone.
5. **Two claims should not go into the report as facts:**
   - The ×3 loop gain of the backlash ramp holds only if the compensation exceeds the real gap. It is plausible but unproven.
   - The "true" roll trim of about +2.5° is inferred from a ball resting on the lifted paper. Measure it with the ball on the open plate before changing `roll_trim_deg`.

## Instruction for the next session (Lorenzo)

0. **Make every CSV self-describing, before the next A/B runs.** Today the log does not record which controller or parameters were active, and modes are switched live inside one file (e.g. `151821`). Runs therefore cannot be compared from the CSV alone, and `GOAL REACHED` cannot be verified.
   - In `src/logger.py`, append to `CSV_COLUMNS`. Keep the existing order and add these at the end: `controller_mode, use_carrot, kp, ki, kd, integral_limit, backlash_roll_deg, backlash_pitch_deg, backlash_hysteresis_deg, backlash_ramp_deg, cascade_v_max_mm_s, lookahead_mm, goal_reached, has_path_los, replan_event`.
   - In `src/main.py`, fill them every frame in the row dict near line 1120, from `cfg.control`, `cfg.planner`, `use_carrot_now`, `goal_reached_now` and `carrot.has_path_los`. Set `replan_event` to 1 on the frame an auto-replan fires and 0 otherwise; the reason string is optional.
   - In `docs/test_log.md`, document the existing `wp_idx` semantics: in carrot mode it already holds `progress_pct` (rounded).
   - Acceptance:
     - one unit test that a `RunLogger` row with the new keys writes and reads back;
     - one 10 s bench run in which a live mode switch shows up in the CSV.
   - Then run the clean comparison:
     - Before starting, flatten the BL paper and remove the hot-glue beads.
     - Use the same start and goal for every run: 3 runs with `classic_pid` (preset 143226) and 3 runs with `cascade_vel` (preset 152521).
     - Report per run, with `docs/review_20261213_csv_metrics.py` for the last three: goal reached (y/n), time, % time stalled, and breakaway peak speed.
