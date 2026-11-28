# Frontend subtask

- Task: `hold-20261128-ui`
- Participant: `hold_ui_20261128` (register yourself, role independent-chat)
- Coordinator: `hold_coord_20261128`
- Expected title: 持续控制：长按界面
- Workspace: D:\arms

Read AGENTS.md, collaboration/JOIN.md, and `D:\arms\collaboration\plans\hold-20261128.md` fully. Use its HTTP/status contract. Register and claim before editing. Resources inside `outputs/robot_control/Arm-Studio-1.0/`: static/, tests/check_continuous_ui.mjs, tests/serve_continuous_fixture.py; also `collaboration/handoffs/hold_ui_20261128.md`. Do not edit backend/app.py, other chats' tests or create recursive chats.

Implement actual press/hold/release semantics for pointer/touch/keyboard, 100 ms keepalive while held, stop on up/cancel/leave/capture loss/blur/hidden/pagehide/Escape, no synthesized click or repeated key duplicate motion, no late-response resurrection. Integrate busy state so stop remains available and unrelated operations cannot compete. Default continuous when supported, clearly labelled discrete fallback for old firmware. Preserve existing visual design; no redesign needed. Explain original +/-2.8125 degree origin range. Distinguish stopping acknowledgement and actual faults; do not describe software as hardware braking.

Verify real browser input events against an isolated fake HTTP fixture on a different port. No real arm 8766 service, serial, camera, firmware, desktop task chats or user browser profile. Prior Chrome MCP and browser plugin setup failed; standalone headless Chrome with dedicated profile and Node native WebSocket CDP worked. Relevant read-only references: `D:\arms\work\robot_control\check_arrival_ui.mjs`, `tests/serve_recovery_fixture.py`. Do not log tokens/session/press identifiers. Capture screenshot and test evidence in your handoff or your owned test fixture directory only; ask coordinator if additional resource paths are needed.

Additional owned evidence path: `outputs/robot_control/Arm-Studio-1.0/evidence/continuous-ui/`. Save screenshots and test reports there.

Send JOINED after register/claim, progress and contract conflicts through coord.py, then handoff/complete with actual evidence and report final result. Hardware motion is not authorized in this task.
