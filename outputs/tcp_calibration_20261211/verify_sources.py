"""Verify delivered CAD hashes and save the control-program integration baseline."""
from pathlib import Path
import hashlib
import json

ROOT = Path(__file__).resolve().parent
CAD = Path('D:/codex/机械臂/交付CAD/RoArm-M2-S_Gripper-A_双侧安装_2026-12-11')
CONTROL = Path('D:/arms/outputs/angle_control_20261211')


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def main():
    manifest = json.loads((CAD / '交付文件校验.json').read_text('utf-8'))
    results = {}
    for name, expected in manifest.items():
        path = CAD / name
        results[name] = {'bytes': path.stat().st_size, 'sha256': digest(path)}
        if results[name] != expected:
            raise ValueError(f'Source delivery mismatch: {name}')
    baseline = {}
    for path in CONTROL.rglob('*'):
        if not path.is_file() or any(part in ('runs', '__pycache__', '.pytest_cache') for part in path.parts):
            continue
        if path.suffix in ('.py', '.json', '.md', '.ps1', '.txt'):
            baseline[path.relative_to(CONTROL).as_posix()] = digest(path)
    report = {'schema': 'tcp-source-check/1', 'date': '2026-12-11',
              'cad_directory': str(CAD), 'cad_manifest_verified': True,
              'cad_files': results, 'control_directory': str(CONTROL),
              'control_baseline_sha256': baseline, 'hardware_access': False}
    (ROOT / 'source-verification.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', 'utf-8', newline='\n')
    print(json.dumps({'cad_files_verified': len(results), 'control_baseline_files': len(baseline), 'hardware_access': False}))


if __name__ == '__main__':
    main()
