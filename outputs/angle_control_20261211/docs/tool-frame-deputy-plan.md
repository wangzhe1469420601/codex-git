# Tool-frame deputy independent plan

1. Freeze a pure standard-library numerical API: ToolFrameModel(profile, arm_config), forward(six_ticks), plan(six_ticks, local_delta_mm, rotation_deg=None, preserve_orientation=False), load_tool_model(path, arm_config, mode).
2. Test first using hand-calculated right-handed tool axes, independent of TCP offset; cover T independence, configured installation rotation, inverse continuity, limits, singularities, nonfinite input and hardware rejection.
3. Implement exact supplied geometry and configurable tick mapping. Solve analytic two-link IK on the current continuous branch without wrapping joint angles. Preserve pitch unless body-frame rotation-vector input specifies a reachable orientation.
4. Check unrounded and rounded six-servo targets, soft bounds and interpolated path. Preserve T exactly; do not make hardware available in this delivery, even if profile flags are changed.
5. Deliver explicit synthetic simulation dimensions and null/unverified physical dimensions. Run focused tests and existing suite; edit only the five assigned files, no devices, installations or commits.

Independent plan recorded before reading the main plan.

## Main-plan review and interface contract

Main plan read; geometry, ownership and hardware restrictions agree. No extra agents are used. Integration contract:

- `ToolFrameError(ConfigError)` for all profile/input/reachability failures.
- `ToolFrameModel(profile, arm_config)` accepts a decoded profile dict and the existing angle config; `load_tool_model(path, arm_config, mode)` accepts `simulation` or `hardware`. Hardware construction is rejected unconditionally in this release, including edited verification flags.
- `forward(positions_ticks)` returns `position_mm`, row-major 3x3 `rotation` (columns are tool X/Y/Z in base), unwrapped `pitch_deg`, `yaw_deg`, and geometric `joint_angles_deg`.
- `plan(positions_ticks, delta_mm, rotation_deg=None, preserve_orientation=False)` treats delta as a fixed displacement in the starting tool frame. `rotation_deg` is an optional body-frame rotation vector in degrees (Rodrigues exponential, not Euler angles); any explicit rotation requires the complete resulting orientation to be reachable. Default keeps geometric pitch, lets yaw follow radial position. Strict preservation requires the starting full orientation.
- Result keys: `start_ticks`, `targets_ticks`, `samples_ticks` (includes start and target), `requested_position_mm`, `actual_position_mm`, `position_error_mm`, `requested_rotation`, `actual_rotation`, `orientation_error_deg`, `hardware_available=False`, `hardware_unavailable_reason`, plus branch/path evidence. `info()` provides immutable-by-copy capability metadata for the controller.
- Saved HOME is readable even though shoulder feedback sums to 4089. New IK targets use shoulder follower `4096 - leader`; interpolation starts from exact feedback and checks all six limits.
- Synthetic profile supports full xyz TCP offset and configured installation Rz(yaw) Ry(pitch) Rx(roll); both the translation and axes use that installation rotation. Physical profile contains null dimensions/mounting angles and unverified evidence. No flag enables hardware.

Main integration can call `model.info()` and catch `ConfigError`; physical mode should retain its independent T controller when XYZ model loading is rejected.

## Confirmed integration additions

- Single displacement norm is at most 100 mm; default body rotation-vector magnitude at most 15 degrees.
- `samples_ticks` includes exact start and final target; adjacent entries change each servo by at most 4 ticks. `steps` is a parallel list of objects containing `targets_ticks`, `requested_position_mm`, `actual_position_mm`.
- `target_angles_deg` uses model.py HOME-relative display angles, including gripper.
- `ToolFrameError.code` is stable: `invalid_input`, `invalid_profile`, `tool_geometry_unverified`, `joint_limit`, `step_too_large`, `rotation_too_large`, `singularity`, `branch_change`, `unreachable`, `orientation_unreachable`, `floor_limit`, `quantization_error`, `path_deviation`.
- Simulation floor is explicitly -1000 mm. Results always expose `collision_verified=False`; this model does not claim real table/obstacle collision safety.
- Hardware `load_tool_model(..., mode='hardware')` always raises `tool_geometry_unverified` before reading any profile, so changing `verified` or passing the synthetic file cannot enable hardware. Main controller independently gates XYZ to mock. T remains outside this model's IK.
- First test-first run failed at collection because app.tool_frame did not exist; after implementation 19 focused tests passed. System Python lacked pytest; existing D:/arm-rebuild-20261129/.venv/Scripts/python.exe works without installing dependencies.

## Final numerical handoff

Implemented only the five assigned files. No device/serial/camera use, installation, firmware, active-installation copy, staging or commit. No child agents.

FK returns the supplied right-handed basis with configured mounting applied independently of TCP displacement. Offset supports all xyz components. IK uses the original signed radial branch and the same unwrapped elbow half-period; lifting atan2 to the previous sample is only coordinate continuity, never a retry at another servo revolution to fit limits. Both pre-quantization and post-quantization poses are checked against all six profile limits and model.py HOME-relative soft limits.

Each executable sample differs from its predecessor by at most 4 ticks on every servo. Every joint segment is checked in eight subintervals. Convex joint bounds and an unchanged elbow half-period cover the continuous interval; second-derivative bounds cover signed radius, TCP floor and Cartesian deviation between checks. Explicit requested orientation is checked with an angular-rate bound between checks. `path_check_method='linear_joint_segments_with_curvature_bounds'`. These checks assume simultaneous linear interpolation in joint coordinates; they do not certify physical servo synchronization, dynamics, table/obstacle clearance or unmeasured geometry. The simulation floor is synthetic, and `collision_verified=False` is always returned.

The physical profile intentionally retains null geometry, offset, installation and evidence fields. Official geometry is recorded separately as reference values only. Synthetic profile uses upper 236.82/30, fore 215.99/0 and offset [100,0,0], with mounting yaw=0, pitch=0, roll=180 degrees. Synthetic HOME tool X has a negative world-z component as required. T is preserved exactly throughout every spatial plan. A zero spatial move preserves the original HOME follower tick as well.

### Initial validation evidence (before final mounting/shoulder refinement)

- Focused tests: 35 numerical tests passed, covering independently calculated pitch 0/90/180 and yaw 0/+90/-90, full mounting/offset, handedness, T invariance, configured maps, both elbow branches, negative radial coordinates, no base wrap, exact input handling, quantization on both sides of limits, unreachable/strict orientation, folded/extended/base-axis singularities, and a floor violation strictly inside a valid-endpoint joint segment.
- Command: `D:/arm-rebuild-20261129/.venv/Scripts/python.exe -m pytest tests/test_tool_frame.py tests/test_controller.py tests/test_hardware_driver.py tests/test_home_feedback.py tests/test_mock_driver.py tests/test_model.py -q -p no:cacheprovider`
- Result: **144 passed, 5 subtests passed in 1.35s**. Existing hardware-driver tests use their fakes; no physical driver was opened.
- Earlier broad test invocation overlapped ongoing controller work: 17 failures, 151 passes, 5 subtests passed. Failures included missing newly requested controller APIs and one existing Tk resource-loading failure (`tk.tcl` unavailable). Therefore this worker does not claim a final integrated GUI/controller suite pass; main owns that final verification.
- Additional test-first intermediate failures: missing segment-check helper, then two incorrect test fixtures (fold fixture also approached the base axis, and a hand-calculated radial sign was reversed). Fixtures were corrected from the stated equations; the final focused/regression command passes.
- `git diff --check` returned no errors. Existing root ignore rules ignore these output files; main must explicitly include the five delivery files when staging. Worker did not stage or commit.

Integration reminder: dispatch `samples_ticks[1:]` in order, retaining the exact `start_ticks` freshness check and interruptible stop/release behavior; the numerical model never dispatches. `steps` corresponds one-to-one with samples and carries requested/actual TCP positions. Hardware XYZ remains unsupported with code `tool_geometry_unverified`; independent T stays in the existing controller.

## Final coordinate and mode clarification

`load_tool_model` accepts exactly `simulation` and `hardware`; the main controller maps its `mock` mode to `simulation`. No compatibility alias is added.

The supplied wrist reference basis is a mathematical body installation frame, not a measured physical front/left/up convention. Before installation rotation, yaw=0 and pitch=180 degrees gives R=diag(1,-1,-1). This is right-handed. The final synthetic profile applies installation roll=180 degrees to transform that wrist reference into the standard simulated tool front/left/up basis: at yaw=0,pitch=180 the final R=I; at yaw=90,pitch=180 it is Rz(90). X remains radial outward, Y=(-sin(yaw),cos(yaw),0), Z points up at this reference pitch. Tool offset [100,0,0] is unchanged by this roll.

Configured mounting remains R_tool = R_supplied Rz(mount_yaw) Ry(mount_pitch) Rx(mount_roll); the final roll=180 is a synthetic installation convention only. Actual mounting yaw/roll, TCP offset and finger directions remain unmeasured; physical mounting remains null. Numerical direction tests validate the stated equations only, not actual front/left/up directions. Existing yaw=90 mounting and nonzero xyz-offset tests explicitly specify their own roll=0, so they still test the underlying configurable transform independently. A positive body-Y rotation now increases geometric pitch in the standard simulated mounting; the tests check this sign.

Final interface remains as specified above, including body-frame rotation vectors, stable error codes, `steps`, `target_angles_deg`, and hardware XYZ rejection independent of configuration flags.

## Shoulder feedback and explicitly TCP-only floor

Both `forward` and `plan` reject `abs(leader+follower-4096)>20` with `ToolFrameError.code='shoulder_pair_mismatch'`. The boundary +/-20 is allowed; saved HOME sum=4089 is preserved. The same check applies to every fractional and quantized path pose, so accepted HOME asymmetry transitions to exact 4096 on a nonzero spatial move. Zero movement still preserves the exact original six ticks.

The floor configuration key is now `tcp_floor_z_mm` (synthetic -1000, physical null), with required `floor_constraint='tcp_only'`. `info()` and plan results expose both fields and `physical_axes_verified=False`. This floor constrains the TCP trajectory only; it does not constrain link endpoints, link volumes, finger surfaces or the entire arm. `collision_verified=False` remains mandatory. A test explicitly demonstrates that a wrist below this plane does not cause rejection when its TCP is above the plane. No legacy floor alias is retained in these not-yet-released profiles.

## Read-only main integration review

Reviewed only app/tool_control.py, app/mock_driver.py, app/drivers.py and app/controller.py. No changes made to those files and no integration/full-suite tests run in this follow-up. Findings below are source-level findings at the reviewed snapshot, not hardware observations:

1. Hardware T freshness dead end: tool_control.py:26 rejects cached hardware feedback older than 250ms during both `_gripper_request` and `_tool_check_start`, before HardwareDriver.move_gripper_tool reaches `service.status()` (drivers.py:297). HardwareDriver.snapshot explicitly does no serial transaction (drivers.py:78). When feedback expires during an idle interval, the fresh read meant to validate T cannot be reached through this path. Recommend an explicit worker-side fresh-feedback step for T, followed by readiness/limits/start checks, while retaining the final dispatch cancellation gate; do not add background polling.
2. Cancellation versus continuation exception: mock_driver.py:323 calls the continuation outside its lock and does not reclassify errors after cancellation. If release occurs during this computation and the planner subsequently rejects a boundary, controller.py:165 unconditionally calls `_failure`; an already stopped/released operation becomes a latched fault. Recommend checking cancellation around continuation and in its exception path, treating a stale operation as interrupted without a new fault. Genuine uncancelled failures should retain error reporting and stop handling.
3. Final pairing is not checked by the mock: mock_driver.py:269 and :328 validate every sample with paired=False, including the final target, despite the agreed final sum=4096 contract. The numerical planner currently guarantees pairing for nonzero movement, so this is a driver-contract omission rather than evidence of bad generated targets. Check the last sample/targets explicitly with paired=True for nonempty paths; keep intermediate samples paired=False and leave zero-move HOME unchanged.
4. Held-stream displayed target becomes stale: tool_control.py:158 sets controller target angles only from the first 2mm plan. Continuation changes driver targets, while controller.snapshot at :87 continues returning the first plan's `target_angles_deg`. Recommend publishing current validated horizon targets to the controller, or deriving the displayed target from the driver's current targets during the stream.

Confirmed positive boundaries in the inspected source: XYZ is rejected in both the non-mock model loader and HardwareDriver.follow_tool_plan; the mock rechecks cancellation under its target-write lock; the initial stream verifies exact start ticks; T uses separate gripper operations and does not normalize spatial shoulders.

The follow-up test-first run recorded 15 failures with 27 passes before these changes (new mounting expectations, missing TCP floor key and missing shoulder rejection); after implementation all 42 numerical tests passed. Only `tests/test_tool_frame.py` was run. A repository-wide `git diff --check` also reported whitespace on the concurrently edited mock_driver.py lines; that file was left untouched.

## Quantized motion must actually occur

Final `plan` acceptance now requires a strictly positive dot product between actual quantized TCP displacement and requested world displacement whenever translation is nonzero. A follower-only normalization, zero displacement or displacement in the opposite projected direction raises `ToolFrameError.code='below_resolution'`, even if endpoint residual fits the unchanged 1 mm position tolerance.

Nonzero rotation requests also require actual orientation change. Rotation matrix entries are compared directly with a 1e-12 roundoff threshold rather than acos(trace), which could report a false nonzero angle for identical matrices. This does not tighten position/orientation acceptance tolerances or increase requested displacement; there are no retries or automatic enlargements. Exact zero requests retain their prior no-op behavior.

Ten new regression cases first failed with `DID NOT RAISE` (42 prior cases passed): HOME +/-1e-6 mm along each local axis, and +/-1e-6 degree body-Y rotation from HOME and a paired pose. After the fix, the owned numerical test suite contains 52 cases; main integration totals must include these 10 additional cases. Main files and configuration profiles were not changed in this refinement.
