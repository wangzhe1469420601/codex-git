# RoArm-M2-S + Gripper-A assembly plan

User configuration: remove original RoArm-M2-S terminal gripper and install independent Gripper-A on the remaining terminal mechanism. Preserve complete base. Deliver an assembled STEP CAD and readable Chinese PDF drawings, not merely the two supplier models.

Main: inspect actual assembly transforms and mating geometry in downloaded official STEP; determine retained/removed parts, mate compatible interfaces, validate geometry, export named STEP assembly, render orthographic and isometric views, create dimensioned PDF. Do not invent a custom bracket or physical angle measurement. If orientation/interface remains ambiguous, label the nominal CAD assumption and retain explicit unresolved dimensions.

Independent reviewer: official documentation of gripper conversion and mounting; verify what is retained, and challenge mating assumptions. No device access. Work only in separate assigned review files; main owns CAD builder and drawings.

Sources are freshly downloaded official files under D:/codex/机械臂/官方CAD/微雪-RoArm-M2-Gripper-A-2026-12-11. Existing OpenCascade/reportlab/matplotlib environments suffice. No installs or hardware work.

Validation: all input hashes checked; transforms use measured CAD face/hole/servo axes; no unexplained interference; reopen generated STEP, compare shape counts and bounds; render and inspect every PDF page; label nominal pose distinct from recorded HOME. Version scripts and metadata in existing D:/arms repository worktree; keep large supplier and generated CAD in D-drive delivery with hashes. Commit and synchronize only task source/docs to verified projects/arms remote.
