# -*- mode: python ; coding: utf-8 -*-
from PyInstaller.utils.hooks import collect_all

from pathlib import Path
project = str(Path(SPECPATH).resolve().parent / 'outputs/robot_control/Arm-Studio-1.0')
sdk_data, sdk_binaries, sdk_imports = collect_all('pyorbbecsdk')
a = Analysis(
    [project + '/app.py'], pathex=[project],
    binaries=sdk_binaries,
    datas=[(project + '/static', 'static'), (project + '/profiles', 'profiles')] + sdk_data,
    hiddenimports=sdk_imports, hookspath=[], hooksconfig={}, runtime_hooks=[],
    excludes=[], noarchive=False, optimize=0,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz, a.scripts, [], exclude_binaries=True, name='ArmStudio', debug=False,
    bootloader_ignore_signals=False, strip=False, upx=True, console=False,
    disable_windowed_traceback=False, argv_emulation=False, target_arch=None,
    codesign_identity=None, entitlements_file=None,
)
coll = COLLECT(exe, a.binaries, a.datas, strip=False, upx=True, upx_exclude=[], name='ArmStudio')
