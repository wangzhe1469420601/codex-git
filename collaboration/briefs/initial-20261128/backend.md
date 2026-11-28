# Wide manual service and initial position task

- Parent: initial-20261128
- Task: initial-20261128-backend
- Suggested title: 大范围手动控制：通信与初始位置保存
- Participant: initial_backend_20261128 (new independent chat)
- Coordinator: hold_coord_20261128
- Workspace: D:\arms

Read AGENTS.md, 接续说明.md, collaboration/JOIN.md, then `collaboration/plans/initial-20261128.md` in full. Implement the fixed Desktop1.0.6/firmware0.3.6 contract. All five joints have explicit wide manual mode; gripper alone adopts factory angle=ticks*360/4096-90, raw factory range2047..3150. Initial position stores user's actual pose using stable read-only feedback, no rebase/no movement. If shoulder/elbow are not90 within4ticks require explicit accept_actual; current shoulder pair makes90 potentially unreachable, do not correct pair.

Own app.py, backend/, codex_bridge.py, existing tests/test_*.py and new tests/test_initial_control.py, tests/test_initial_transport.py, evidence/initial-backend/ and own handoff. Resource list in coord status is authoritative; ask coordinator before adding unclaimed files. Do not edit static/, root docs, profiles unless coordinated, firmware, dist or work/robot_control/. Implement status fields/HTTP contract exactly for independent UI. Simulation must respect new limits/gripper semantics with valid starting values. Test old firmware fallback, all axes >64ticks, isolated authorizations, stale/session/stop races, readonly stable save, atomic replace failure preserving old record, corrupt files, separate mode records, no movement/grant restore at restart. Existing geometry tests may need updates for intentional gripper convention change; record why. Do not loosen actual validation to make tests pass. Fake link only.

Register yourself and claim this task, send JOINED; maintain handoff, check/ack inbox, run required tests and complete/send evidence. No recursive delegation/chats. No serial, camera, real control app, hardware motion, flashing, torque/PID/zero changes. Python D:\orbbec-gemini2\.venv\Scripts\python.exe. Never print runtime.json/session/token/press IDs or auth headers. Raise integration conflicts promptly via coord send.
