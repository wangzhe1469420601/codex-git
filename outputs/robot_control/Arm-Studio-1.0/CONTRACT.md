## 2026-11-28 最新：1.0.7 / 0.3.7 候选

电脑端1.0.7已安装，主板仍为0.3.6。0.3.7将整机位置检查放在T540启用前及T541退出/结束时；手动会话中保持扭矩、记录未选中关节偏差，松开只停止当前动作。失联、硬限位和硬件报警仍可停止。保存初始位置须所有关节静止，仿真与实机记录分开。串口释放后保留已验证能力显示，不自动恢复运动许可。具体变化与证据见项目CHANGELOG.md、releases/2026-11-28.json及work/robot_control/diagnostics-1.0.7。以下较早记录按其对应版本理解。

# Internal integration contract

This is a new independent implementation. Do not import, copy, or launch old controller code. Existing source files may only be consulted for verified device protocol, mechanical conventions, and SDK usage. No device motion, torque commands, firmware writes, or camera/serial ownership takeover during development.

## 1.0.6 manual range and initial-position additions

Authoritative interface and factory source: D:/arms/collaboration/plans/initial-20261128.md. Hardware firmware0.3.6 remains pending deployment. Desktop1.0.6 installed in idle simulation.

Actions manual_range_enable(session_id,confirm_range,workspace_clear,stop_ready), manual_range_disable(session_id), initial_save(session_id,confirm_save,accept_actual) are serialized jobs. Five-axis wide range is explicitly granted per desktop session throughT540;T541 revokes without servo writes. Only continuous manual motion gains absolute fixed ranges. Discrete/path/home retain legacy restrictions; any session/stop race fails closed. New status manual_range, narrow_motion_available, initial_position, initial_position_message and initial_target are defined in the plan.

Gripper alone adopts factory angle=ticks*360/4096-90 and endpoints2047/3150; convention identifier roarm-existing-gripper-a-factory-v1. Existing angle records must never be silently reinterpreted. The software bounds table and pair clipping are in the plan. Reboot/stop/save do not restore pose or rebase original hold origins.

initial_save samples onlyT520 three times, checks100ms spacing/freshness,2tick stability, torque/health/held state, and target deviation. Saving off-target actual posture requires accept_actual=true. Same-directory temporary fsync and atomic replace preserve old record on failure; stop/end epoch lock guards final commit. Simulation/hardware files are separate, schema/device/convention validated on load; no session data persisted.

The exact normal-boundaryT531 rejection may be recognized only with validated reply identity, inactive ready state and continuous_boundary reason. One read-onlyT520 then verifies fresh held state and unchanged origins/goals/config/bus writes. No command retry, tolerance broadening or other error suppression.

## Control service (backend/control.py)

`ControlService(root: pathlib.Path)` starts in simulation mode with no hardware access. It exposes `status() -> dict`, `command(action: str, payload: dict) -> dict`, and `shutdown()`. Status reads are cached and never poll the serial bus. Internal implementation may use backend/kinematics.py and backend/transport.py.

Actions:
- `mode`: `mode` = `simulation` or `hardware`, optional `port` (COM3 default). Changing mode must not open hardware or implicitly end a running session.
- `diagnose`: one-shot diagnostics. Hardware opens, handshakes, queries known IDs, and closes in finally; never enables torque. Returns a retained result; must reject if an active control session owns hardware. Long execution is run by the HTTP server as a background job.
- `begin`: `owner` = `manual` or `codex`, `workspace_clear` and `stop_ready` booleans for hardware. Acquires a session, opens hardware only now, verifies all six torque-on. No fault clearing, origin resetting, home, or repeated writes. If firmware reports released and user explicitly requested current hold via `allow_hold`, allow a single guarded hold followed by feedback verification. Error closes the acquired port. Returns `session_id`.
- `end`: `session_id`. Cancel future steps, settle bounded work, read and record torque state, release port. No torque-off command, origin reset, or retry. Communication failure reports torque unverified, never false success.
- `refresh`: `session_id`; explicit hardware feedback only. Otherwise status is cached.
- `jog`: `session_id`, `axis` = base/shoulder/elbow/wrist/gripper, `delta_deg` finite signed, `speed_deg_s` finite. One click submits one bounded move; hardware must respect existing firmware <=10 ticks/step and +/-32 ticks from its original hold origin. Simulation supports the same discrete controls and wider configured operating envelope.
- `jog_start`: `session_id`, fresh `press_id`, `axis`, `direction` (-1/+1 integer), `speed_deg_s` in 20..100 ticks/s converted to degrees. Synchronously reserve the press, then launch one worker. Return `{accepted, continuous}` immediately without a job_id. Use explicitly confirmed manual bounds only in wide mode; otherwise preserve the original +/-32 tick envelope in both simulation and hardware.
- `jog_keepalive`: `session_id`, `press_id`. Fast lease renewal only; no serial request or queued heartbeat. An expired, released or replaced press can never resume. UI renews every 100 ms; desktop lease is 350 ms.
- `jog_stop`: `session_id`, `press_id`. Cancel immediately, including release-before-worker and release-before-start arrival. Old stop cannot cancel a newer press. Worker requests measured-position hold at most once and never disables torque or resets origins.
- `plan`: `points_mm` array of [x,y,z], `pitch_deg`, `speed_deg_s`. Validate entire route and return immutable `plan_id`, preview/sample details and whether live execution is permitted. Simulation has explicitly labelled example tool geometry. Hardware must block XYZ execution without independently validated tool geometry, and respect firmware's current restricted envelope. Interpolate spatial segments and verify actual joint-step path deviation where sequential firmware commands cannot follow an exact Cartesian line.
- `execute`: `session_id`, `plan_id`, optional `workspace_clear`/`stop_ready` (required for hardware). Uses the previously validated full plan, rejects stale/changed start, stops on cancellation/failure, does not retry or rebase origins. Return completion result. HTTP server runs in a background job.
- `stop`: immediate cancellation; no release torque. Do not wait for the main operation mutex before signalling cancellation.
- `profile`: a geometry/calibration profile dict; strict finite values and honest verification metadata; never trust a browser toggle to claim physical verification. Reject while a session/operation is active. Missing installed tool dimensions remain unknown. Expose any unavailable execution reasons.

Status JSON fields: `mode`, `connected`, `port`, `firmware`, `session_id`, `owner`, `torque_enabled` (true/false/null), `torque_verified`, `state`, `busy`, `message`, `axes` [{key,label,servo_ids,angle_deg,ticks,torque_enabled}], `position_mm` (array or null), `pitch_deg`, `arm_points_mm` (array of chain joints for drawing), `geometry_verified`, `limits`, `execution` {running,completed,total}, `diagnostics` (last result or null), `events` (bounded list). Sanitize native firmware tokens/session identities out of public/audit outputs.

Continuous status adds `continuous_supported` and `continuous: {active, axis, direction, stopping, reason}`. Busy remains true through stop handling. `end_verified` must be false if final feedback still reports continuous activity. No idle serial polling. Exact 0.3.5/0.3.6 capabilities enable continuous mode; only exact0.3.6 enables manual range; 0.3.2/3/4 support discrete mode only. Firmware uses T530 start, T531 heartbeat, T532 measured stop and a 500 ms watchdog. Readback loss can permit one read-only token recovery before a single stop attempt, never an automatic start retry. Wire and OS timing, motor inertia and physical stopping remain unverified by offline tests.

## Camera service (backend/camera.py)

`CameraService(root: pathlib.Path)` exposes `status()`, `command(action, payload)`, `jpeg(kind='color') -> bytes|None`, `shutdown()`.

Actions: `start` with `mode` = live/demo and optional serial, `stop`, `freeze` (returns frozen frame id and dimensions), `sample` with `frame_id`, `pixels` [[u,v],...], `clearance_mm` finite 0..150. Samples one frozen synchronized frame's aligned depth/pointcloud, returns `points_camera_mm`, `points_base_mm` (null until calibration independently verified), `usable_for_robot`, `reason`. Surface samples and clearance points must be distinguishable. Never use guessed camera intrinsics for live data; invalid depth or edge discontinuity fails the whole route. Frozen-frame age and camera/profile identity must gate live use; demo points never authorize hardware.

`calibration` action loads an explicit calibration document: named camera identity/units/rigid transform with paired points and independent check points. Recompute validation; do not trust a saved boolean. Never substitute identity transform for missing calibration. Provide a valid example/demo schema separately and mark its synthetic provenance. Live camera opens only on user start, uses a bounded latest-frame buffer, SDK RGB-D alignment/scale, timestamps, frame sync, warmup, and closes resources on stop/error. No automatic fallback to a demo feed after live failure. A separate preview image may be a schematic when no camera, explicitly labelled.

Status: `running`, `mode` (off/demo/live), `message`, `fps`, `frame_id`, `width`, `height`, `age_ms`, `identity`, `calibrated`, `calibration_error_mm`, `frozen_id`.

## Web/CLI integration (primary agent)

Local stdlib HTTP server on 127.0.0.1, independent Chinese dashboard, 3D drawing with XY/XZ/YZ plane and adjustable depth, point editing, camera overlay paths. All mutation routes JSON POST only with same-origin/session protections; CLI access uses local session metadata. Port never implicitly opens on server/UI launch. Diagnostic, motion and other slow work uses bounded jobs so UI and camera remain responsive. Native device feedback calls are not background timers.

Server endpoints: GET /api/status, GET /api/jobs/{id}, GET /api/camera.jpg?kind=color|depth|frozen, POST /api/control {action,...}, POST /api/camera {action,...}. Responses use {ok:true,result:...} or {ok:false,error:...}; long work returns a job_id. Additional profile/route persistence should remain within this program's data directory. No firmware deployment in this deliverable.
