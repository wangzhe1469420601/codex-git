"""Freeze the new-HOME-only candidate and bind the installed dev12 baseline."""
from pathlib import Path
import hashlib
import json
import re
import shutil

ROOT=Path(__file__).resolve().parents[1]
FW=ROOT/'firmware'
BUILD=FW/'.pio/build/roarm_original'
ART=FW/'artifacts'
ART.mkdir(exist_ok=True)
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
version=re.search(r'constexpr const char\* VERSION = "([^"]+)";', (FW/'include/controller.hpp').read_text(encoding='utf-8')).group(1)
if version!='2.0.0-rc.9-dev.13':raise ValueError('Unexpected candidate version')
files=[]
for name in ('firmware.bin','firmware.elf','firmware.map','partitions.bin'):
    target=ART/name;shutil.copy2(BUILD/name,target)
    files.append(dict(name=name,bytes=target.stat().st_size,sha256=sha(target)))
image=ART/'firmware.bin'
if version.encode() not in image.read_bytes():raise ValueError('Built image does not contain candidate version')
sources=[p for folder in ('include','src','native','tests') for p in (FW/folder).rglob('*')
         if p.is_file() and p.suffix in ('.hpp','.h','.cpp','.c','.py')]
sources.extend(FW/name for name in ('platformio.ini','preserve_nvs.py','export_candidate.py','board_compensation.json','home_compensation.json'))
sources.extend(p for p in (ROOT/'baseline').rglob('*') if p.is_file() and p.suffix in ('.hpp','.cpp','.json'))
manifest=dict(project='Arm Rebuild new-HOME-only precision candidate',version=version,protocol='arm-rebuild/1',
              built_application_offset='0x10000',home_sha256='636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b',
              oled=dict(version_source='arm::VERSION',physical_display_verified=False),
              offline_built=True,board_flashed=False,real_motion_accepted=False,
              startup_home_feedback_enabled=True,legacy_home_execution_removed=True,
              legacy_home_static_table_enabled=False,
              home_feedback=dict(policy_id='bounded-home-feedback-40-2-v1',operation='home_feedback',
                                 capability='bounded_home_feedback_correction',original_target='saved independent HOME',
                                 maximum_updates=2,offset_limit_per_servo_ticks=32,increment_limit_per_servo_ticks=16,
                                 speed_ticks_s=40,acceleration_raw=2,arrival_tolerance_ticks=8,
                                 hardware_acceptance='pending'),
              stop_precision=dict(policy_id='fresh-position-hold-v1',capability='verified_stop_position',
                                  position_reference='reference_goal',drive_reference='goal',
                                  arrival_tolerance_ticks=8,independent_stable_frames=3),
              terminal_feedback=dict(policy_id='bounded-terminal-feedback-40-2-v1',capability='bounded_terminal_feedback_correction',
                                     operation='move_axis_feedback',logical_axes=['base','shoulder','elbow','wrist','gripper'],
                                     speed_ticks_s=40,acceleration_raw=2,offset_limit_ticks=32,increment_limit_ticks=16,
                                     maximum_updates=2,quiet_window_ms=350,arrival_tolerance_ticks=8,
                                     gripper_closing_requires_explicit_empty_free_motion=True,
                                     hardware_acceptance='pending'),
              ordinary_table_hash=sha(FW/'board_compensation.json'),archived_home_table_sha256=sha(FW/'home_compensation.json'),
              validation=json.loads((ROOT/'reports/core-validation.json').read_text(encoding='utf-8')),
              precision_validation=json.loads((ROOT/'reports/firmware-validation.json').read_text(encoding='utf-8')),
              files=files,sources=[dict(path=p.relative_to(ROOT).as_posix(),sha256=sha(p)) for p in sorted(set(sources))])
write(ART/'manifest.json',manifest)
previous_root=ROOT.parent/'motion_precision_candidate'
previous_image=previous_root/'firmware/artifacts/firmware.bin'
entry=Path('D:/arms/releases/firmware_upgrade')
home=json.loads((previous_root/'reports/upgrade-release.json').read_text(encoding='utf-8'))['previous']['home_identity']
host=('tools/rebuild_upgrade_adapter.py','desktop/__init__.py','desktop/protocol.py','desktop/transport.py')
release=dict(schema='arm-rebuild-upgrade/1',project_root=str(ROOT),version=version,port='COM3',
             previous=dict(version='2.0.0-rc.9-dev.12',image_bytes=previous_image.stat().st_size,image_sha256=sha(previous_image),home_identity=home),
             image_bytes=image.stat().st_size,image_sha256=sha(image),artifact_manifest_sha256=sha(ART/'manifest.json'),
             partitions=dict(path='firmware/artifacts/partitions.bin',sha256=sha(ART/'partitions.bin')),
             host_sources={p:sha(ROOT/p) for p in host},entry_sources={n:sha(entry/n) for n in ('upgrade.ps1','upgrade.py','rebuild_dispatch.py')})
write(ROOT/'reports/upgrade-release.json',release)
(ART/'SHA256SUMS.txt').write_text(''.join(f"{f['sha256']}  {f['name']}\n" for f in files),encoding='ascii')
print(json.dumps(dict(version=version,image_bytes=release['image_bytes'],image_sha256=release['image_sha256'],source_count=len(manifest['sources']),board_flashed=False)))
