# Angle control service integration

Scope: offline addition to `ControlService`, using its existing session, operation mutex,
cancellation epoch, stop/end lifecycle and firmware client. No serial port was opened.

Implementation plan: preserve the existing kinematic angle convention and six-ID pose;
validate complete targets before motion; add explicit persisted reset configuration;
exercise synchronous Mock motion, cancellation and faults; require a verified firmware
capability for hardware execution. No emulation of synchronized motion by serial single-axis steps.

## Commands

All commands use the existing `POST /api/control` dispatch and a valid `session_id`.

- `angle_move`: `targets` maps one or more of `base/shoulder/elbow/wrist/gripper`
  to integer ticks (`unit: ticks`) or finite angles (`unit: degrees`).
  `speed_ticks_s` is an integer 20..100 (default 80); `acceleration_raw` 1..10
  (default 5). Shoulder targets preserve the currently measured ID12+ID13 sum.
- `safe_pose_save`: requires `confirm_save: true`. Optional `positions` must map
  string IDs `11,12,13,14,15,1` to all six integer tick targets. If omitted, saves
  stationary feedback. Saves `data/safe-pose-{simulation|hardware}.json` atomically.
  This does not modify firmware HOME or issue a target.
- `safe_reset`: requires `confirm_reset`, `workspace_clear`, `stop_ready`, all true.
  `expected_positions` must contain the exact six string-ID integer tick targets
  displayed when the user confirmed. A missing or changed target binding is rejected.
  Defaults to 40 ticks/s and acceleration raw 5; maximums are 80 and 5.
  Replays all six saved targets independently, preserving the saved shoulder offset.

No new command is sent at program startup, mode selection or connection. With no new
safe-pose configuration, the existing initial-position record or verified board saved
profile is used. With neither available, reset is unavailable; no default HOME is invented.

## Status

`angle_control` contains `supported`, `reason`, `fault`, `unit`, `safe_pose`, speed/
acceleration limits and five `axes` rows. Each row provides `key`, `label`,
`servo_ids`, `actual_ticks`, `actual_deg`, `target_ticks`, `target_deg`,
`min_ticks`, `max_ticks`. Full six-servo feedback remains in `servo_feedback`.

Hardware requires client capability `pose_control_supported == True` and method:

```python
move_pose(positions, speed_ticks_s, acceleration_raw, cancelled, progress) -> snapshot
```

`positions` is the complete string-ID mapping. The client must check cancellation
immediately before the write, maintain its motion lease, stop on cancellation/fault
without torque release, validate final six-servo targets, and return a final snapshot.
Older firmware is blocked before any new target. No single-axis fallback is performed.

## Verification

Tests were first run before implementation: the new actions/status failed as expected.
One initial test fixture incorrectly treated legal shoulder endpoint 949 as invalid;
it was corrected to the first invalid tick 948. The implementation keeps the original
limits. The full existing/new suite then passed 249 tests. A further preflight-disconnect
regression brings the focused suite to 15 tests. Mock acceleration uses one shared
trapezoidal progress parameter; it validates software behavior, not physical dynamics.

Motion and preflight communication failures latch `fault` and block new angle/reset
targets, Cartesian planning/execution, continuous starts, saved HOME and pose saves.
Mode changes, refreshed feedback, stop and end retain the latch. A successful explicit
new session after disconnect clears the local latch; it does not retry or reset.
Normal stop cancels motion and keeps torque; saved-pose writes are cancelled before their
atomic commit. Neither this module nor these tests perform hardware operation or `T=0`.

Review regressions first reproduced bypass through legacy motion entries, non-object
JSON startup failure, and unbound reset confirmation (six failures and four errors).
These are fixed by a common movement gate, explicit JSON object validation and exact
six-target binding. The focused suite now contains 19 tests.
