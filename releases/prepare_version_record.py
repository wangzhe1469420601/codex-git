"""Prepare a local release record and reproducible validation sources; no devices."""
from pathlib import Path
import hashlib
import json
import shutil

root=Path(__file__).resolve().parents[1]
work=root/'work/robot_control/initial-1.0.6'
release=root/'releases'
validation=release/'validation/initial-1.0.6'
validation.mkdir(parents=True,exist_ok=True)
names=('native_protocol_fixture.cpp','build_native_fixture.py','native_link.py','test_native_integration.py',
       'serve_product_fixture.py','check_product.mjs','check_package.py','audit_delivery.py')
for name in names:
    shutil.copy2(work/name,validation/name)
spec=(work/'ArmStudio.spec').read_text(encoding='utf-8')
spec=spec.replace("project = 'D:/arms/outputs/robot_control/Arm-Studio-1.0'", "from pathlib import Path\nproject = str(Path(SPECPATH).resolve().parent / 'outputs/robot_control/Arm-Studio-1.0')")
(release/'ArmStudio.spec').write_text(spec,encoding='utf-8')
audit=json.loads((work/'delivery-audit.json').read_text(encoding='utf-8'))
record={
    'schema':1,'recorded_date':'2026-11-28','repository':'D:/arms','branch':'main',
    'desktop':{'version':'1.0.6','tag':'arm-studio/v1.0.6','deployment':'installed',
               'source':'outputs/robot_control/Arm-Studio-1.0','sha256':audit['executable_sha256'],
               'startup_verified':'idle_simulation_no_devices'},
    'firmware':{'version':'0.3.6','tag':'servo-console/v0.3.6','deployment':'candidate_not_flashed',
                'currently_installed':'0.3.5','source':'outputs/firmware/servo-console-0.3.6',
                'bytes':340112,'sha256':audit['firmware_sha256']},
    'verification':{'backend_tests':204,'browser_checks':67,'browser_javascript_errors':0,
                    'firmware_native_programs':7,'firmware_native_runs':9,'deployment_offline_tests':13,
                    'cpp_python_integration_tests':8,'production_page_flows':5,'package_acceptance':True,
                    'hardware_motion_verified':False,'actual_initial_pose_saved':False},
    'factory_gripper':{'source_url':'https://www.waveshare.net/w/upload/1/11/Gripper_ST.zip',
                       'source_sha256':'8be5dfe304fa4a4951d0dbabf517cea653abf4fe78864e80be4a5cd7705427b1',
                       'angle_convention':'roarm-existing-gripper-a-factory-v1','open_ticks':2047,'close_ticks':3150},
    'local_evidence':'work/robot_control/initial-1.0.6/delivery-audit.json',
    'integration_source_sha256':{name:hashlib.sha256((validation/name).read_bytes()).hexdigest() for name in names}
}
(release/'2026-11-28.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print(json.dumps({'record':'releases/2026-11-28.json','validation_sources':len(names),'hardware_accessed':False}))
