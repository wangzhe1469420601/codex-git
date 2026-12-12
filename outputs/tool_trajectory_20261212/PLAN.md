# Continuous tool trajectory implementation plan

2026-12-12. Owner tcp_01a26545. Current user requests firmware/service implementation, actual encoder mapping, then physical verification.

1. Fork tracked dev13 firmware/client into this isolated candidate; preserve existing HOME/stop behavior and all other work. Add general timed six-servo trajectory with fixed gripper, complementary shoulders, bounded buffer, monotonic sequence, board-clock interpolation, deadline/lease/feedback checks and existing priority stop/torque hold. No fictitious visual observations.
2. Implement matching service, cancellation and driver integration; freeze protocol jointly with firmware worker. Validate native firmware plus actual Python/native protocol and app regressions before deployment.
3. Independently audit physical mapping records; implement measured-angle fitting and provenance-bound configuration. Never turn simulation angles into measured calibration. Reuse fixed TCP and known CAD axes.
4. Prepare deployment artifact and bounded physical batches. Current request authorizes progress to real validation, but does not establish physical support/power state or clear historical faults. Verify present identity and ownership; perform no unknown fault recovery, automatic HOME or flash with unconfirmed motor-power preparation. Finish all independent offline work before asking only for missing physical preparation.

Write scope: firmware worker owns firmware subtree; mapping worker owns calibration subtree and reports/mapping-audit.md; main owns client, existing angle application integration, protocol contract, reports and packaging. Agents do not access devices, deploy or commit. Main reviews and commits only task changes.

Acceptance: real board-clock trajectory vs blocking pose loop; release/lease expiry/underflow stop with preserved torque semantics; limits and stale commands rejected; geometry vs encoder evidence distinct; physical test outcomes reported only from actual evidence.
