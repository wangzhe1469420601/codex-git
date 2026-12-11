# Arm Studio angle control integration

Date: 2026-12-11. Hardware access: none; offline development only.

1. Reuse the existing Arm Studio control session, servo-console transport and five-axis angle convention, retaining IDs 11/12/13/14/15/1 and the saved six-servo initial posture.
2. Backend agent implements tick/degree targets, limits, safe-pose persistence, explicit low-speed reset, cancellation and mock tests in an isolated Git worktree.
3. Protocol agent checks real firmware capabilities and implements bounded protocol support/tests. Unsupported boards must be rejected before a movement command; simultaneous movement must never be emulated with sequential axes.
4. Main agent integrates the browser panel and existing asynchronous HTTP jobs, verifies offline and reviews agent changes. No serial, camera, firmware deployment or robot movement.
5. Commit only this task's source, config, tests and documentation. Preserve other local edits. Verify the authorized wangzhe1469420601/codex-git remote and push to projects/arms after checks; do not force push or change visibility.

Acceptance: manual connection/release retained; actual/target ticks and angles; single/multiple selected axes; finite and soft-limit validation; priority stop without T=0; confirmed reset only; no automatic reset or retry initiated by the application; mock and regression checks pass. Existing automatic board behavior is reported honestly, not presented as fixed by desktop code.
