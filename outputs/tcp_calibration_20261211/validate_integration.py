"""Verify default evidence wiring and read-only CLI without opening devices."""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONTROL = ROOT.parent/'angle_control_20261211'


def main():
    process = subprocess.run([sys.executable, str(CONTROL/'main.py'), 'tool-calibration'],
                             capture_output=True, encoding='utf-8',
                             env={**__import__('os').environ,'PYTHONIOENCODING':'utf-8'}, check=False)
    if process.stderr:
        raise RuntimeError(process.stderr)
    report = json.loads(process.stdout)
    assert process.returncode == 1, 'Incomplete default record must return code 1'
    assert report['status'] == 'incomplete'
    assert report['result'] is None and not report['hardware_available'] and not report['device_access']
    assert report['cad_reference_used_for_transform'] is False
    assert report['cad_nominal_reference']['is_home_tcp'] is False
    required = ['home_reference.left_tip_mm.value','home_reference.right_tip_mm.value',
                'cad_to_program_wrist.rotation.value','cad_to_program_wrist.translation_mm.value']
    assert all(path in report['missing'] for path in required)
    geometry = (ROOT/'geometry/geometry.json').read_bytes()
    embedded = (CONTROL/'config/tool_geometry_cad.json').read_bytes()
    assert json.loads(geometry) == json.loads(embedded)
    assert report['cad_nominal_reference']['geometry_sha256'] == hashlib.sha256(geometry).hexdigest()
    baseline = json.loads((ROOT/'source-verification.json').read_text('utf-8'))['control_baseline_sha256']
    unchanged = ['app/controller.py','app/drivers.py','app/mock_driver.py','app/tool_frame.py',
                 'app/model.py','config/arm.json','config/tool_frame_simulation.json']
    unchanged += [name for name in baseline if name.startswith('runtime/')]
    for name in unchanged:
        assert hashlib.sha256((CONTROL/name).read_bytes()).hexdigest() == baseline[name], name
    result = {'date':'2026-12-11','status':'passed','default_cli_exit_code':process.returncode,
              'default_record_status':report['status'],'missing':report['missing'],
              'cad_geometry_embedded_consistently':True,'home_tcp_remains_unknown':True,
              'unchanged_control_contract_files':unchanged,'hardware_access':False,
              'default_calibration_report':report}
    (ROOT/'integration-verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n','utf-8',newline='\n')
    print(json.dumps({key:result[key] for key in ('status','default_cli_exit_code','default_record_status','cad_geometry_embedded_consistently','hardware_access')}))


if __name__ == '__main__':
    main()
