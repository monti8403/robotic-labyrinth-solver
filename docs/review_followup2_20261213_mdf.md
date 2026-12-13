# Follow-up 2, 2026-12-13 (evening): MDF maze runs and controller changes for the next session

Branch reviewed: `exp/2026-12-02-paper-maze-e2e` at `26977cf` (Lorenzo, 17:34).
Data: `docs/bench_data/closedloop_enrico_20261213_{170143,171820,172516}.csv` (self-describing columns, Instruction 0).
Metrics are reproducible with:

```
python docs/review_20261213_travel_metrics.py docs/bench_data
```

## Results per TL→BR traversal

**Column definitions**
- **Stalled**: speed below 5 mm/s with the carrot more than 15 mm away, for at least 3 s.
- **Breakaway peak**: highest speed in the 1.5 s after a standstill of at least 2 s.
- **Push**: net command (minus trim) projected on the direction to the carrot.
- **Brakes**: the controller output along the useful axis points backward.
- **Minor > major**: the plate is tilted more on the axis that does not lead to the carrot.

The last two columns are computed over moving frames only (speed above 15 mm/s).

| Segment | Duration | Time stalled | Longest stall | Breakaway peak | Push at breakaway / while rolling | Brakes | Minor > major |
|---|---|---|---|---|---|---|---|
| A: `cascade_vel`, FF 0 (170143, t 76–185 s) | 108 s | 40% | 9.9 s | 139–168 mm/s | 3.7° / 1.4° | 25% | 33% |
| B: `classic_pid`, same gains (170143, t 247–331 s) | 84 s | 73% | 14.5 s | 157–193 mm/s | 4.3° / 0.7° | 25% | 54% |
| C: `cascade_vel`, high gains (171820, start at (43, 139)) | 82 s | 8% | 3.5 s | 140–142 mm/s | 4.5° / 2.0° | 22% | 30% |
| D: `cascade_vel`, FF 1.0° (172516, t 21–122 s) | 100 s | 65% | 31.3 s | 167–180 mm/s | 5.0° / 0.8° | 31% | 41% |

## Reading

1. **Breaking away costs much more than rolling.** Starting a stopped ball takes 3.7–5.0° of push, while keeping it rolling takes 0.7–2.0°. This is a ratio of 2–6, against about 2 on the old cardboard. Every stop ends in a shot at 140–190 mm/s, well above `cascade_v_max_mm_s = 45`. While moving, the median speed is 52–71 mm/s, so the ball mostly moves in shots.
2. **The stiction feedforward makes the ball break away sooner, but just as hard.** Run D still peaks at 167–180 mm/s and spends 65% of the traversal stalled. The useful part of that change is the integral release once the ball rolls.
3. **The controller still works against the ball's motion.**
   - In 22–31% of moving frames it brakes along the path. With the carrot `L = 32 mm` ahead, the implicit cruise speed is `(kp/kd)·L` = 40 mm/s, so above that speed the useful axis reverses.
   - In 30–54% of moving frames the plate is tilted more on the transverse axis than on the useful one, mostly to correct a lateral offset that the corridor walls (±2.5 mm of free play for the 20.1 mm ball) already bound.
   - Each reversal on either axis crosses the ~3° dead zone.
4. **Classic is worse than cascade on the same board and gains:** 73% vs 40% of the time stalled.

**Conclusion: the ball should never be allowed to stop between start and goal.** The changes below follow from this.

## Controller changes for the next session (Lorenzo)

All of them go in `src/control.py` (`DecoupledDualPID._update_cascade_vel`, `CarrotTracker`), behind one live toggle so the current behaviour stays available for A/B.

New `ControlConfig` fields:

| Field | Value | Effect |
|---|---|---|
| `path_frame_control` | default `false`, live toggle | Switches the four changes below on and off |
| `v_min_mm_s` | 20.0 | Speed floor along the path |
| `rolling_ff_deg` | 0.0, tuned live | Constant push along the path while moving |
| `cross_deadband_mm` | 4.0 | Transverse dead band in straight corridors |
| `goal_brake_zone_mm` | 35.0 | Distance from the goal where full stopping comes back |

1. **Control in the path frame instead of image x/y.**
   - Add `CarrotTracker.tangent_at(s)`: the unit tangent of the dense path, averaged over the next ~10 mm from `progress_s`. Pass it to `DecoupledDualPID.update` as an optional argument; with `None`, keep today's behaviour.
   - Split the error and the velocity:
     - `e_along = (target − pos)·t̂`, `v_along = v·t̂`
     - `e_cross = (target − pos)·n̂`, `v_cross = v·n̂`
   - Compute `u_along` and `u_cross` as in points 2–4, then rotate back: `(ux, uy) = u_along·t̂ + u_cross·n̂`. After that, `axes_to_tilt` and the backlash compensators stay as they are.
2. **Speed floor along the path.** Never brake the ball below 20 mm/s away from the goal.
   - `v_ref_along = clamp(k_pos·e_along, v_min_mm_s, cascade_v_max_mm_s)`.
   - The along-path output may become negative (braking) only when `v_along > cascade_v_max_mm_s`. Otherwise clamp `u_along ≥ 0`, so the useful axis never reverses and never re-enters the dead zone while the ball is moving forward.
   - Inside `goal_brake_zone_mm` of remaining path (`total_length_mm − progress_s`), use `v_min = 0` and the current full 2-D cascade, so the ball can stop at the goal; P4 hold is unchanged.
3. **Rolling feedforward instead of a breakaway kick.**
   - `u_along = rolling_ff_deg + k_vel·(v_ref_along − v_along) + ki·I_along`.
   - Tune `rolling_ff_deg` live in steps of 0.2°, starting from 0: the target is the value at which the ball keeps rolling on a straight corridor at 20–30 mm/s without stopping.
   - Set `stiction_ff_deg = 0` when this mode is on.
4. **Transverse axis quiet in straight corridors.**
   - Activate the dead band only when the path is straight over the lookahead: the angle between `tangent_at(progress_s)` and `tangent_at(progress_s + L)` is below 20°, and `has_path_los` is true.
   - Inside the dead band (`|e_cross| ≤ cross_deadband_mm`), set `u_cross = 0`. The compensator on that axis keeps its last state and does not flip.
   - Outside it, use a weak PD on `e_cross − sign·deadband` (about half the along gains).
   - At corners, in open areas and when LOS is lost, use the full 2-D control as today.
5. **Integral release at breakaway, always on.**
   - After a standstill (`|v| < 5 mm/s` for at least 1 s), on the first frame with `v_along > 15 mm/s`, set the along integral to 0 in one step. Today it decays with τ = 0.15 s and only when `stiction_ff_deg > 0`.
   - Keep the existing zero-crossing bleed.

**Logging.** Add `u_along`, `u_cross` and `path_frame_control` to `CSV_COLUMNS`, so each run can be attributed and analysed.

**Unit tests** (`tools/run_unit_tests.py`):
- On a straight path, `|e_cross| = 3 mm` gives `u_cross = 0`.
- `v_along = 30 mm/s` with `e_along = 10 mm`, away from the goal, gives `u_along ≥ 0`.
- Inside the goal brake zone the controller can output negative `u_along`.
- The along integral is reset on the first frame after a standstill.

**Acceptance on the bench**
- Same start (TL, about (14, 12)) and same goal (BR (196, 196)).
- 3 runs with `path_frame_control = true` and 3 runs with the preset of segment A (`cascade_vel`, FF 0).
- Compare with `docs/review_20261213_travel_metrics.py`: goal reached, time stalled, breakaway peak, brakes %, minor > major %.
