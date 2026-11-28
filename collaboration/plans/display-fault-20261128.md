# Manual motion session repair

Coordinator: hold_coord_20261128. Scope: desktop 1.0.7, candidate firmware 0.3.7, regression tests, local installation and Git version records. Hardware update and active movement require their own current physical preparation confirmation.

## Problem and final behavior

The user reports no visible shoulder movement or external contact. Cached 0.3.6 feedback records elbow 2251 versus goal 2257, causing inactive_joint_moved during the shoulder press. OLED incorrectly displays 0.3.5; desktop loses verified capability information when the serial client closes.

The user requires whole-arm position checks before movement and after all movement. T540 entry strictly checks the complete pose. During an explicit large-range manual session, inactive position deviations are reported without latching a whole-arm positional fault. Releasing a button stops the selected joint and leaves the session open for the next adjustment. T541 exit revokes permission and performs the final whole-arm stationary/target audit; failure preserves torque, reports the deviation and never retries or returns the arm. A saved initial pose records actual stable positions without changing encoder zeros.

Retain the 4-tick pre/post position threshold, hard joint limits, servo health, paired shoulders, selected-joint stall/wrong-direction checks, 20-100 tick/s speed and 500ms watchdog. OLED and protocol share one version definition. Desktop caches verified capabilities independently of serial ownership and displays specific fault details. Exact 0.3.7 policy matching prevents applying the new semantics to old firmware.

## Delivery and acceptance

Desktop 1.0.7 is installed at the existing shortcut target. Firmware 0.3.7 was flashed once after current user approval. App readback, unchanged outside-app bytes and OLED/USB zero-write startup passed; transport closed. After the user confirmed power return, one T510 and three T520 queries confirmed ready, stationary, six torques enabled and bus_writes stable at 2 from the original startup hold; transport closed. Visible motion acceptance remains pending. Offline verification passed: 212 backend tests, 69 browser checks, 8 C++ programs/10 runs, 13 deployment tests, 9 production Python/C++ fake-bus integrations and 5 production page flows. Package startup and assets were verified. Failure reproductions and final evidence are in work/robot_control/diagnostics-1.0.7 and the firmware evidence directory.

Local Git review, release commit/tags, approved app-only update and bounded power-return read-only checks are complete. User was asked to operate one joint briefly through the manual large-range UI and confirm visible movement and release stop. Real visible joint motion remains the final acceptance condition. No host active-motion probe has been authorized or executed.

## Authorized successor after motion acceptance

User requests live Gemini 2 RGB/depth-guided grasping: Codex selects objects and combines verified arm/tool geometry with camera-to-base calibration to plan trajectories, joint angles and distances. Fresh video/depth observations provide motion correction during the grasp. Task vision-grasp-followup-20261128 depends on this repair and is not yet implemented.

Use the robot-perception skill and the project independent-chat workflow for that phase. Verify geometry, depth alignment/units, timestamps and camera extrinsics; then implement robust target/tool tracking, constrained planning, local low-latency correction and a physical grasp acceptance trial. Old simulation geometry and unverified calibration cannot stand in for measurements. Codex supplies task-level planning; the local controller handles timely feedback and bounded execution.
