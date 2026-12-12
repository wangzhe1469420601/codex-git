# Independent firmware trajectory plan

Scope: candidate firmware subtree only. Offline implementation and validation;
no device, serial, camera, flash, installation, download, commit, or delegation.
Main owns client/service, application integration, mapping, and final integration.

1. Preserve tracked dev13 stop observation, safe hold, HOME feedback, saved HOME
   identity, and compensation behavior for existing operations. Introduce a
   distinct `2.0.0-rc.9-dev.14` version and a separate trajectory mode.
2. Freeze the wire contract with main through the project coordination inbox.
   Proposed begin/append operations reuse session sequence and manual lease.
   Use a fixed capacity rolling queue with transactional waypoint batches,
   contiguous point sequence, relative board time, immutable duration, speed,
   acceleration, fixed gripper, and complementary shoulder targets.
3. Implement board-clock piecewise-linear interpolation, with no pose waits
   between segments. Reject invalid limits, timing, late appends, and overspeed
   segments before queue mutation. Reclaim consumed points for rolling lookahead.
4. Drive target updates in the existing board loop. Retain feedback health,
   lease, finite deadline, and existing priority stop/cancel hold semantics.
   Underflow faults rather than extrapolating. Explicit final endpoint requires
   measured settled feedback and goal readback before completed status.
5. Test controller timing, multi-axis interpolation, rolling refill, malformed
   and replayed batches, limits, complementary shoulders, fixed gripper,
   underflow, deadlines, cancellation, lease and feedback health, final settle,
   and uint32 clock wrap. Exercise actual native JSON protocol and dev13
   stop/HOME regressions. Run the installed PlatformIO build without downloads
   if its platform/toolchain/dependencies are already available.

Hardware.targets speed is passed to the servo position-control speed field.
Board-scheduled target updates do not establish synchronized actual joint
motion or calibrated tool geometry. Physical evidence is outside this task.

Initial proposal sent to coordinator tcp_01a26545 by tcp_firmware_20261212.
Implementation details and validation results will be recorded here or in the
adjacent wire contract and validation report after agreement and execution.
