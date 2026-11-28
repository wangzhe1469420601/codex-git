# Wide manual firmware task

- Parent: initial-20261128
- Task: initial-20261128-firmware
- Suggested title: 大范围手动控制：固件与原厂限位
- Participant: initial_fw_20261128 (new independent chat)
- Coordinator: hold_coord_20261128
- Workspace: D:\arms

Read AGENTS.md, 接续说明.md, collaboration/JOIN.md, then `collaboration/plans/initial-20261128.md` in full. The plan is the fixed interface contract. User now needs ALL FIVE joints large travel and factory Gripper-A angle semantics. Do not retain +/-32 as the only manual mode. Existing0.3.5 is installed; only develop NEW0.3.6 locally.

Own only outputs/firmware/servo-console-0.3.6/ and collaboration/handoffs/initial_fw_20261128.md. Create a clean source copy from0.3.5; do not copy private deployment backups, evidence or .pio. Implement T540/541 and manual bounds plus continuous full-range travel while preserving stop/watchdog/OLED, pair offset, old discrete bounds and no silent origin changes. Native tests including >64tick travel ALL axes, factory endpoints, pair clipping, malformed protocol, stale/expired identities, no grant/disable writes, latched faults and failures. Build real ESP32 artifact and document hash. Prepare safe updater from exact0.3.5 to0.3.6 and offline updater tests; DO NOT open serial or execute deployment. Source0.3.5 host/deploy_continuous.py is the starting point. All old firmware evidence stays unchanged.

Register yourself then claim the assigned task (task currently unassigned until actual participant exists; only this brief's intended participant may claim). Send JOINED to coordinator. Keep your handoff and evidence accurate; poll inbox at task transitions and ack read messages. Complete with evidence and send concise result to coordinator. Do not create subagents or further chats. Report interface conflicts before changing contract. No real hardware, camera, installed executable manipulation, flashing, reset, motion, or servo parameter/torque writes. Python D:\orbbec-gemini2\.venv\Scripts\python.exe; PIO D:\arms\references\calibration_project\work\firmware-venv\Scripts\python.exe; g++ path available in previous firmware run_offline.py.
