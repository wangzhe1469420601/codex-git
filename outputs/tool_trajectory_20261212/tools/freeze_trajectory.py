"""Bind the built dev14 image to the existing unified offline upgrade entry."""
import hashlib
import json
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n', encoding='utf-8', newline='\n')


def main():
    fw = ROOT/'firmware'
    build = fw/'.pio/build/roarm_original'
    artifacts = fw/'artifacts'
    version = re.search(r'constexpr const char\* VERSION = "([^"]+)";',
                        (fw/'include/controller.hpp').read_text(encoding='utf-8')).group(1)
    if version != '2.0.0-rc.9-dev.14':
        raise ValueError('Unexpected trajectory firmware version')
    artifacts.mkdir(exist_ok=True)
    files = []
    for name in ('firmware.bin', 'partitions.bin'):
        target = artifacts/name
        shutil.copyfile(build/name, target)
        files.append(dict(name=name, bytes=target.stat().st_size, sha256=sha(target)))
    image = artifacts/'firmware.bin'
    if version.encode() not in image.read_bytes():
        raise ValueError('Image version differs from source')
    sources = [p for directory in ('include','src','native','tests') for p in (fw/directory).rglob('*')
               if p.is_file() and p.suffix in ('.hpp','.h','.cpp','.c','.py')]
    sources += [fw/'platformio.ini', fw/'preserve_nvs.py', Path(__file__).resolve()]
    manifest = dict(project='RoArm timed tool trajectory', version=version, protocol='arm-rebuild/1',
        built_application_offset='0x10000',
        home_sha256='636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b',
        oled={'version_source':'arm::VERSION','physical_display_verified':False},
        capabilities=['timed_trajectory_v1'], offline_built=True, board_flashed=False,
        real_motion_accepted=False, startup_home_feedback_enabled=True,
        legacy_home_execution_removed=True, legacy_home_static_table_enabled=False,
        files=files, sources=[dict(path=p.relative_to(ROOT).as_posix(),sha256=sha(p)) for p in sorted(set(sources))])
    write(artifacts/'manifest.json', manifest)
    previous = json.loads((ROOT/'reports/previous-release-binding.json').read_text())['previous']
    entry = Path('D:/arms/releases/firmware_upgrade')
    host = ('tools/rebuild_upgrade_adapter.py','desktop/__init__.py','desktop/protocol.py','desktop/transport.py')
    release = dict(schema='arm-rebuild-upgrade/1', project_root=str(ROOT), version=version,
        port='COM3', previous=previous, image_bytes=image.stat().st_size,image_sha256=sha(image),
        artifact_manifest_sha256=sha(artifacts/'manifest.json'),
        partitions={'path':'firmware/artifacts/partitions.bin','sha256':sha(artifacts/'partitions.bin')},
        host_sources={p:sha(ROOT/p) for p in host},
        entry_sources={name:sha(entry/name) for name in ('upgrade.ps1','upgrade.py','rebuild_dispatch.py')})
    write(ROOT/'reports/upgrade-release.json',release)
    print(json.dumps(dict(version=version, image_bytes=image.stat().st_size,
                          image_sha256=sha(image), device_access=False)))


if __name__ == '__main__':
    main()
