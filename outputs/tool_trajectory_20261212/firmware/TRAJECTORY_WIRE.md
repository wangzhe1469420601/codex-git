# General timed trajectory wire v1 (approved implementation contract)

Firmware version: `2.0.0-rc.9-dev.14`. Capability: `timed_trajectory_v1`.
Host runtime profile: `tool-trajectory-dev14`.
Existing `seq`, `session_id`, `begin`, `heartbeat`, `release`, `stop`, `end`,
`cancel`, fault and safe-hold semantics remain in force.

```
trajectory_begin: trajectory_id:uint32>0, speed:int[1,200],
                  acceleration:int[1,20], start_delay_ms:uint32[300,2000],
                  duration_ms:uint32[1,120000], start_ticks:[six ints]
trajectory_append: trajectory_id:uint32>0,
                   points:[{point_seq:uint32, t_ms:uint32, targets:[six ints]}],
                   final:bool
```

Trajectory IDs strictly increase for the lifetime of the controller. Begin
requires healthy stationary verified six-servo hold and manual lease. It does
not write a target. Each start_ticks value must be within 2 ticks of fresh
actual feedback. The implicit zero-time target is ACTUAL measured position,
returned as `status.trajectory.initial_targets`. There is no instantaneous
canonical shoulder correction at t0. Each of the six axes is interpolated
from its measured start, so the first segment gradually corrects shoulder
residual to the complementary first waypoint. Gripper is fixed at its actual
initial position. Default start_delay_ms is 1000; the service uses 2000.
Throughout buffering and immediately before the first scheduled target write,
all six fresh positions must remain within 2 ticks of the captured initial
position. Any larger drift (including gripper) faults as trajectory_start_drift
and uses existing measured-position safe hold; the board never writes the stale
trajectory start to pull the mechanism back.

The board start time is `now + start_delay_ms`. All points use relative times
from this epoch. Point sequences are contiguous starting at 1. Time strictly
increases, does not exceed duration, and a segment's per-axis rate cannot exceed
speed, including the first follower correction. All goals lie inside the
current mechanical/EEPROM limit intersection; waypoint shoulders sum to 4096
and gripper equals the actual initial target. Up to 8 points
per request and 32 buffered future points. Batches validate atomically. Final
seals the last queued time, which may be LESS than duration_ms. An empty final
batch may seal an existing future tail. duration_ms is the maximum session
duration, not a required endpoint time. A nonfinal session reaching its cap
stops; the host requires a release and new explicit intent, never auto-restarts.
Late points cannot resume a stopped trajectory. Malformed/replayed/rejected
batches never mutate the queue. Expired lease, underflow, deadline, and health
failures stop the active trajectory instead of returning success or resuming.

20 ms is a nominal target update interval, not a hard real-time guarantee.
Existing servo feedback can block about 140 ms. A scheduler gap above 200 ms
after start faults with `trajectory_overrun`; updates skip directly to the
current interpolated target, never burst through missed targets. At the last
unsealed buffered point (including an empty queue at start),
`trajectory_underflow` stops through existing safe hold. No extrapolation.
The host should maintain about 2000 ms lookahead, refill before expiry, and continue
heartbeat within the existing 900 ms lease including while settling.

Recommended waypoint spacing is at least 100 ms at 115200 baud. The engine can
interpolate more densely but a host cannot assume it can refill a 20 ms point
stream through this request/reply transport; starvation still stops safely.

After an explicit final point, the endpoint is written and state becomes
`settling`. Completion requires fresh, healthy, distinct feedback with goal
readback and existing 8-tick tolerance, followed by three stationary acceptance
frames. Endpoint settling has a fixed 2500 ms deadline. Failure stops via
existing safe hold and reports a fault. It never runs HOME, trims the endpoint,
retries a failed write, or turns torque off. During tracking, an observed
position residual over 64 ticks on a moving axis or 20 ticks on the fixed
gripper faults. Post-write goal-register mismatch also faults. These are
software guards, not physical accuracy acceptance.

`status.trajectory` reports `id`, `active`, `state`, `outcome`, `started_ms`,
`elapsed_ms`, `duration_ms`, `last_point_seq`, `queued`, `capacity`,
`buffered_until_ms`, `buffer_remaining_ms`, `final_received`, `initial_targets`,
`update_interval_ms`, `max_update_gap_ms`, `speed`, and `acceleration`.
States: idle, buffering, running, settling, completed, stopped, fault.
Before the first accepted trajectory, `status.trajectory` is null, keeping
legacy HOME/fault replies within their existing 5700-byte wire budget.
It becomes null again when a different motion mode is selected; the internal
last accepted trajectory ID is still retained to reject replayed begin IDs.
Full status always includes `last_trajectory_id` (initially 0), allowing a new
service to allocate a larger ID even after another motion mode. Compact replies
omit this scalar; use the current trajectory.id in that case.

`compact_trajectory:true` negotiates `status_delta` on successful trajectory
begin/append and heartbeat/status while active, preserving live safety fields
and trajectory status. Merge deltas into the most recent full status exactly as
for existing compact_visual. Fault, stop, and cancel responses remain full.
Serialize compact JSON and enforce the existing 1024-byte command line limit;
8-point maximum alone does not authorize extra oversized request metadata.

Exact compact delta keys (including neutral feedback objects/nulls) are:

```
state phase motion_kind terminal_feedback home_feedback stop_evidence
board_compensation trajectory board_time_ms feedback_number powered supply_mv
stationary reached torque_on lease recoverable reason feedback_valid
feedback_age_ms profile_verified fault_active fault_event_id
gripper_contact_pending target_writes hold_writes startup_attempts positions
speeds moving torques limits samples samples_format session_id
```

`samples_format` is `current_raw`; each sample includes id, valid, error,
at_ms, raw and transport error/packet length when invalid. `board_compensation`
includes current requested_targets/command_targets/requested_mask and unchanged
HOME identity; source_mode is `none` for this untrimmed path. The removed keys
are protocol, firmware, board, saved_at, home, home_hash, ids, capabilities, last_trajectory_id,
profile_configured, profile_source, hardware_verified, fault and first_fault.
Compact mode is only emitted with fault_active=false. Preserve immutable fault
history from the most recent full status, and rebuild full state before normal
validation. Normal terminal_feedback is included in neutral inactive form;
home_feedback and stop_evidence are null throughout active trajectory mode.
For full trajectory fault/stop status, a completely unused neutral terminal
policy in the captured fault is represented as null to preserve the 5700-byte
budget. Active or selected terminal policies remain complete. The separate
fault_event response always retains its original full evidence.

The servo speed parameter goes into the ST3215 position command speed register
(addresses 46-47); goal time is zero. It is a servo internal speed limit. Board
interpolation schedules targets, not synchronized actual servo arrival.
Static HOME table identity stays `disabled-static-home-dev13` unchanged.
