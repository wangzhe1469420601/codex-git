# Firmware subtask

- Task: `hold-20261128-firmware`
- Participant: `hold_fw_20261128` (register yourself, role independent-chat)
- Coordinator: `hold_coord_20261128`
- Expected title: 持续控制：固件与停止保护
- Workspace: D:\arms

Read AGENTS.md, collaboration/JOIN.md, and `D:\arms\collaboration\plans\hold-20261128.md` fully. The plan is the shared interface contract. Register and claim the pre-created task before editing. Your resources are the entire candidate `outputs/firmware/servo-console-0.3.5/` and `collaboration/handoffs/hold_fw_20261128.md` only. No recursive chat creation.

Implement T530/T531/T532 continuous press control and watchdog/stop semantics, preserving OLED/T511, strict range, original origins, torque and legacy discrete behavior. Replace/repurpose the abandoned `test_manual_step.cpp`; do not implement its abandoned maximum-step expansion as the goal. Read the installed 0.3.4 source/evidence to understand actual baseline.

Test-first where feasible. Use deterministic fake registers/time to validate all new state transitions, no automatic retries, safe stop, input validation, original envelope and shoulders. Run applicable existing OLED/controller tests, compile ESP32, save bin/hash and honest validation. Python firmware environment is `D:\arms\references\calibration_project\work\firmware-venv\Scripts\python.exe`; C++ compiler is `C:\Users\admin\Documents\x86_64-8.1.0-release-posix-sjlj-rt_v6-rev0\mingw64\bin\g++.exe`; use C++17 for stubs. PIO build is allowed, upload is not.

No real COM/camera access, reset, flash, motion, parameter writes, real app control or installation. Send an initial JOINED message after registration/claim and periodic meaningful progress. Check inbox on task changes. Report any contract conflict before changing the agreed interface. Complete with handoff and verification evidence; send result to coordinator. Never claim physical repair from simulation.
