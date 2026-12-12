# Python timed trajectory service implementation

Scope: `client/` and this report only, in `D:/arms-worktrees/tcp-01a26545`.
Offline development and subprocess tests; no serial devices, camera, flashing,
Git commit, app/driver edits or deployment. Main integrates and commits.

## Implemented API and contract

```python
follow_trajectory(points, *, start_ticks, speed_ticks_s=40,
                  acceleration_raw=2, cancelled=None, feedback_validator=None)
```

- Exact firmware `2.0.0-rc.9-dev.14`, capability `timed_trajectory_v1`;
  application profile remains `tool-trajectory-dev14`. Static HOME identity is
  preserved, including `disabled-static-home-dev13` and its existing hash.
- Each input is `{t_ms, targets_ticks}`. Times are absolute elapsed milliseconds
  from the board trajectory epoch, strictly increasing, at most 120000.
- Fresh stationary preflight only at start. Caller start differs by at most two
  ticks per servo; no forced complementary measured t0. All FUTURE shoulders
  sum to 4096, gripper stays at measured t0, all targets obey live limits/rates.
- First batch is revalidated from ACK `initial_targets`, including any allowed
  two-tick difference from the planned start. Continuation uses the previous
  planned endpoint and never requires stationary feedback at chunk boundaries.
- Board begin reserves 2000 ms for prefill. Rolling appends contain at most eight
  points into a 32-point board buffer and target approximately two seconds of
  future data. Natural EOF seals final, including an empty final batch after a
  full previously sent batch. No blocking move_pose loop exists in this path.
- Lazy producer queue holds at most eight points, plus one producer-local point
  and at most eight in the consumer batch. Producer never owns transport/I/O.
  Input wait is bounded by acquire_timeout_s; operation by motion_timeout_s.
  A blocked user iterator cannot be forcibly killed by Python; it is isolated
  in a daemon and cannot enqueue or send commands after cancellation.
- Existing independent heartbeat remains. Explicit heartbeats after accepted
  begin/append also prevent refill traffic from starving the 900 ms board lease.
- `feedback_validator(ticks)` checks fresh before, ACK actual anchor, and every
  successful live trajectory request, including independent heartbeat. Main
  supplies model.check_feedback for calibrated joint range/shoulder constraints.
  Callback rejection stops an accepted path and propagates the error; callbacks
  are bypassed after a stop signal so they cannot prevent cleanup.
- SESSION_OPERATIONS and encode_command enforce actual session injection, typed
  command fields, batches, sequence/time ordering, fixed 1024-byte wire bound.
  SerialTransport negotiates compact_trajectory and merges exact live delta
  fields into the bound full baseline before production status validation.
- Live leased/active sample age uses `(board_time_ms-at_ms) % 2**32 <= 250` for
  EACH servo; future or stale samples fail even if reported age summary is zero.
  Explicit trajectory:null is accepted before first use and after another motion;
  full status always retains last_trajectory_id. Compact mode derives the same
  counter from its mandatory current trajectory.id; no safety data is invented.
  Active trajectory evidence and all live fields remain mandatory.

## Cancellation and errors

Cancellation callback must be quick and remain true after cancellation. It is
checked before begin, around producer batches, before append/final seal, and
before returning completion. Cancellation before dispatch returns interrupted;
after begin it performs the existing stop/release once then returns interrupted.
External stop advances the existing generation and prevents further append,
without a second release from the trajectory worker.

A generator cut short due to cancellation MUST share the same cancellation flag.
Plain StopIteration without cancellation is deliberate finite-path completion.
Only explicit final plus firmware completed/settled evidence and three distinct
healthy service samples produce `status=completed`.

Any iterator, point validation, feedback validation, protocol, fault or timeout
exception after an attempted begin invokes stop in the failure path and rethrows
the original error. A failed stop is retained as cleanup_error and an event.
No retries, fault recovery, HOME, torque-off or app-only stop substitute is added.

## Verification evidence and issues found

Baseline: 36 tests, 35 passed; one original test referenced a missing sibling
`desktop/protocol.py`. Replaced it with assertions that production CLI/service
and protocol/transport bindings are shared. Main owns desktop copy refresh.
Version expectation changed to dev14 while HOME identity and legacy rejection
regressions remain. Final complete client suite: **57 passed** (36 retained and
21 new: 15 service/protocol tests plus six native trajectory integration tests).
Independent reviewer transport suite: **2 passed** on the final protocol.

New native tests use the real C++ controller/protocol and production Python
SerialTransport, encode_command, SESSION_OPERATIONS, decoder and service; only
the serial device is replaced with subprocess pipes. The explicit ideal plant
tracks goals; timing models 115200 8N1 while the board ticks at 20 ms.

Verified behaviors include 80-point rolling path beyond board capacity, fixed
batch/command bounds, full/compact decoding, first-use null status, measured
asymmetric start `[2138,2059,2029,2195,2663,2510]` with eight-tick follower
correction over 700 ms at 12 tick/s, actual tracking-error fault, priority cancel,
lease keepalive during blocked producer, empty seal, producer exception, bad late
point, stale start, ACK actual-rate recheck, malformed status, and bounded waits.

Actual findings repaired during integration:

1. Begin/append do not renew the lease. Native UART timing reproduced lease
   timeout during refill; explicit interleaved heartbeats fixed it.
2. Firmware added trajectory:null before first use to preserve legacy reply
   size. Decoder and ID initialization now handle explicit null.
3. Independent review reproduced stale per-servo at_ms despite age summary zero;
   per-servo wrap-aware freshness rejects it. Both independent review transport
   tests now pass, including intentional dense-path underflow/torque retention.
4. Calibrated feedback callback now prevents accepted <=2-tick per-axis drift
   from crossing a stricter measured shoulder constraint.
5. Firmware subsequently hides trajectory object after other motion. A native
   regression reproduced ID replay on the next trajectory. Full status now
   preserves last_trajectory_id; service allocates from this validated counter.
   The exact trajectory -> move_pose -> trajectory regression now passes.

Latest verified metrics: max command 713 bytes, compact reply 2709 bytes, full
reply 4353 bytes in the 80-point run (`client/native-trajectory-metrics.json`).
2709 bytes occupy approximately 235 ms on 115200 8N1. Main/firmware inspected
production UART output: it drains only availableForWrite bytes and continues
feedback/tick each loop, so total transmission time is not one scheduler gap.
This is source inspection and simulation, not measured ESP32 timing or hardware
trajectory acceptance. Dense 20-ms input is not sustainable at this throughput;
independent review confirms underflow stops with torque retained.

## Independent plan and ownership record

Before any wire edits, inspected dev13 protocol/service/transport/tests and wrote
an independent plan here. Main approved the elapsed t_ms API, initial feedback
binding, buffer contract and version. Local coordination messages were sent as
trajectory_client_20261212 to tcp_01a26545 and tcp_firmware_20261212. No extra
agents were created. Protocol is stable for main's desktop copy refresh.

## Final validation commands and files

From candidate/client:

```
D:/orbbec-gemini2/.venv/Scripts/python.exe -m unittest discover -s tests -p test_*.py -v
```

57 tests passed in 14.970 s; `client/service-tests.log` contains the full result.
From candidate root:

```
D:/orbbec-gemini2/.venv/Scripts/python.exe -m unittest discover -s review_tests -p test_review_transport.py -v
```

2 tests passed in 3.251 s; `client/review-transport-tests.log` contains the result.
The deliberate dense-path underflow retained torque; 32 points were accepted
before underflow at elapsed 1720 ms. This is expected bounded failure evidence.

Changed client production files: arm_absolute_client/protocol.py, transport.py,
control/service.py; new control/trajectory.py. Tests: updated
test_dev13_entrypoints.py and added test_trajectory_service.py,
test_trajectory_native.py. README documents the final API/cancellation contract.
Historical baseline/failed integration logs are retained as diagnosis evidence;
only final service-tests.log and review-transport-tests.log are acceptance runs.

Repository branch remains task/tcp-01a26545. No commit or push was made, as
explicitly assigned; main owns staging, integration, desktop/deployment and Git.

## Main final integration

Main aligned start_delay_ms encoder lower bound with firmware300ms (service still uses2000ms). Added boundary regression: first failed at300, then passed. Final complete client suite58 tests passed,15.483s. Desktop protocol/transport copies refreshed. Unified offline upgrade Plan passed; no flash.
