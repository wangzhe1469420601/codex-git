# Sources and implementation boundary

All application modules in backend/, app.py, codex_bridge.py and static/ were independently written for this task. They do not import or launch the old controller.

The existing servo-console-0.3.2 host and firmware source was consulted only to confirm its native JSON protocol, USB adapter identity, servo IDs, encoder conventions, limits and fault behavior. Reference workspace: C:/Users/admin/Documents/Codex/2026-11-22/gemini-2-roarm-m2-c-users/outputs/servo-console-0.3.2.

Robot link dimensions and wrist-mode equations were checked against the known Waveshare RoArm-M2 convention. The installed tool offset remains unknown, while simulation geometry is explicitly synthetic.

Gemini 2 streaming uses Orbbec SDK v2 and pyorbbecsdk2 2.1.3. SDK interface usage was checked against installed examples and its bindings. Third-party runtime files and licenses are retained by PyInstaller collection. No original firmware backup, credentials, prior authorization files, or old application binaries were included.

Official device overview: https://docs.waveshare.net/General_Driver_for_Robots
Orbbec SDK: https://github.com/orbbec/OrbbecSDK_v2
Python SDK: https://github.com/orbbec/pyorbbecsdk
