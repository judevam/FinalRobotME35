# Improvement plan

Status: zones A, B, C work end to end (right order, drop sequence runs at each). The 3x3 drawing stage is next to test.
Items are in priority order.

## 1. Fix the cause of the alignment loops (reliability)
- The dropper sits ahead of the wheels, so every turn in place swings it sideways (4-7 cm). That caused the
  DRIVE -> ALIGN -> SETTLE -> DRIVE loop at zone B and part of the overshoot into the zone.
- Control the axle center (point between the wheels) while driving/aligning; convert to the dropper point only to
  check where the marble will land. Needs a measured `AXLE_OFFSET_CM` (marker center to the wheel axis).
- Make the approach point farther out (`APPROACH_CM` 30 -> 40) so the last stretch is a straight line with no steering.
- Done so far: looser tolerances (`ZONE_TOL_CM` 5, `ALIGN_TOL_RAD` 8 deg), 15 s stuck guard, `ZONE_TRIM_CM` x = -4.

## 2. Smooth the pose
- One noisy frame can start or stop a phase. Median/average the last 3-5 poses for the arrive, align and drop checks.
- Matters most for the 3x3, where the tolerance is tighter.

## 3. Make messaging reliable
- Only `select` is retried today. Resend `drop` if no `dropped` comes back within ~2 s instead of waiting for the 10 s timeout.
- ESP32 side: if MQTT drops, stop the wheels and close the gate so a lost connection can't leave a servo open.
- Optional: acknowledge `drop`/`arm` messages so the camera knows they arrived.

## 4. Drive simulator (tune without hardware)
- Small headless kinematic sim of the robot that runs the same `control()`/`align()` code.
- Tune `KV`, `MIN_PWR`, `HEAD_KP/KD`, tolerances in seconds instead of resetting the arena.
- Also use it for automatic tests of `calibrate()` (bad tag, missing tag, collinear tags).

## 5. Split `Camera.py`
- Currently ~550 lines: config, geometry/calibration, control, mission, UI.
- Suggested layout: `config.py` (arena + tuning numbers), `geometry.py` (calibration, pose), `control.py` (PD controller),
  `mission.py` (state machine), `Camera.py` (camera loop + overlay only).
- Share pins/timings between `autobot.py`, `calibrate.py` and `wheel_test.py` instead of copying them.

## Smaller clean-ups
- `Mission.step()` is one long if-chain; a small table of phases removes the duplicated settle-and-drop code for zones vs the 3x3.
- Remove dead code (`CELL_CM` is unused) and stale comments that describe the old arena layout.
- Log every drop (pose, target, color, result) to a CSV; add a small script to plot misses.
- Commit work and merge `origin/main` (conflicts expected in `autobot.py`, `calibrate.py`, `Camera.py`; keep the Jude side).

## Next test: the 3x3 stage
- Run `calibrate.py` again for `arm_left`, `arm_center`, `arm_right`.
- Check `DRAW_STANDOFF_CM`, `DRAW_HEADING`, `DRAW_TOL_CM` and the left/right column orientation against `goal.json`.
- Use the `t` key in `Camera.py` to run only the 3x3 stage (skips the zones).
