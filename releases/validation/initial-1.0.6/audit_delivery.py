from pathlib import Path
import hashlib
import json

ROOT=Path(__file__).resolve().parent
APP=Path(r"D:\arms\outputs\robot_control\Arm-Studio-1.0")
FW=Path(r"D:\arms\outputs\firmware\servo-console-0.3.6")
def read(path): return json.loads(path.read_text(encoding='utf-8-sig'))
def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()
backend=read(APP/'evidence/initial-backend/source-manifest.json')['files']
ui=read(APP/'evidence/initial-ui/verification-manifest.json')['source_files']
for item in backend+ui:
    assert sha(APP/item['path'])==item['sha256'],item['path']
firmware=read(FW/'artifacts/manifest.json')
for name,digest in firmware['source_hashes'].items():
    assert sha(FW/name)==digest,name
assert sha(FW/'artifacts/roarm-servo-console-0.3.6.bin')==firmware['image_sha256']
native=read(ROOT/'native-integration.json')
assert native['passed']
for name,digest in native['sources'].items(): assert sha(Path(name))==digest,name
assert all((FW/name).stat().st_mtime < (ROOT/'native_protocol_fixture.exe').stat().st_mtime
           for name in firmware['source_hashes'] if name.startswith('firmware/include/'))
product=read(ROOT/'product-integration.json')
assert product['passed'] and not product['browser_errors']
assert all(p.stat().st_mtime <= (ROOT/'product-integration.json').stat().st_mtime
           for d in ('backend','static') for p in (APP/d).glob('*') if p.is_file())
package=read(ROOT/'release-acceptance.json')
installed=read(ROOT/'installed.json')
assert package['passed'] and package['process_exited']
assert installed['version']=='1.0.6' and installed['mode']=='simulation' and not installed['connected']
assert not installed['camera_running'] and not installed['hardware_accessed']
assert sha(Path(installed['path']))==package['executable_sha256']==installed['executable_sha256']
for path in (APP/'static').rglob('*'):
    if path.is_file():
        assert sha(path)==sha(APP/'dist/ArmStudio/_internal/static'/path.relative_to(APP/'static'))
report=dict(passed=True,backend_manifest_files=len(backend),ui_manifest_files=len(ui),
            firmware_source_files=len(firmware['source_hashes']),native_tests=native['tests'],
            production_browser_checks=len(product['checks']),installed_version='1.0.6',
            executable_sha256=installed['executable_sha256'],firmware_sha256=firmware['image_sha256'],
            hardware_accessed=False,firmware_deployed=False,actual_initial_pose_saved=False)
(ROOT/'delivery-audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))
