# Tool frame implementation plan

User confirmed on 2026-12-11: TCP is the fingertip reference midpoint at original HOME gripper opening (ID1=2514), fixed to the gripper body thereafter. Offline implementation only; no devices, application restart, firmware or HOME changes.

Current entry: angle_control_20261211/main.py GUI, dev9 contract. Geometry references: upper 236.82/30 mm, forearm 215.99/0 mm; actual wrist-to-TCP offset remains unknown. Reference HOME-relative displayed encoder angles must not be used as geometric angles. +T opens by decreasing tick; T never enters spatial IK.

Main implements controller integration and independent simulation evidence, preserves existing priority stop and driver contract. Kinematics worker owns app/tool_frame.py, config/tool_frame*.json and tests/test_tool_frame.py. UI worker owns app/gui.py, app/cli.py and their tool tests. All code in isolated existing-repository worktree. No worker commits or edits the active installation. Main integrates and verifies, then copies only reviewed changes after source hash comparison.

Numerical requirements: full right-handed rotation; body-fixed local increments; planar arm analytic FK/IK with current branch continuity, signed radial handling, quantization residual, six-servo/soft bounds, singularity and path checks. Four spatial DOF imply pitch-preserving translation with yaw following target radial position; full orientation constraints rejected when unattainable. Physical XYZ execution remains unavailable without measured geometry and joint mapping. Simulation uses explicit separate synthetic parameters.

Controller API proposed: tool_info(), preview_tool(delta_mm, rotation_deg=None, preserve_orientation=False), move_tool(delta_mm,...), move_gripper_tool(delta_deg,...), tool_press(axis,direction,...), tool_release(). tool_press uses an interruptible held operation; release cancels pending work and calls existing priority stop. Do not advertise smooth hardware Cartesian velocity: current board accepts position goals, not synchronized Cartesian servoing.

Validation: baseline 118 tests and 5 subtests passed. Add independent expected-direction cases over yaw/pitch, tool handedness, fixed TCP under T, unachievable rotation, exact limits, singularity, branch and path rejection, stale state, zero dispatch on rejected request, and release race. Run full tests, CLI mock demonstration, GUI tests, source/secret review, local Git commits and verified remote synchronization. Keep software, simulation and physical acceptance distinct.
