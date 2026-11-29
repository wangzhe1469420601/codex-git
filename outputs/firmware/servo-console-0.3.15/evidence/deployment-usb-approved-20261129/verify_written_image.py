"""Verify an already-written image; never erase or write flash/servo targets."""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

ROOT=Path('D:/arms')
HERE=Path(__file__).resolve().parent
SOURCE=HERE/'write'
sys.dont_write_bytecode=True

def verify_flash(esp, current, image, layout, report):
    offset,covered=layout['write_offset'],layout['erase_covered_bytes']
    expected=image+b'\xff'*(covered-len(image))
    actual=esp.read_flash(offset,covered)
    if actual!=expected:raise RuntimeError('Application readback mismatch; no reboot or rewrite')
    report['readback_verified']=True
    report['readback_sha256']=hashlib.sha256(actual).hexdigest()
    for begin,end in ((0,offset),(offset+covered,len(current))):
        if esp.flash_md5sum(begin,end-begin).lower()!=hashlib.md5(current[begin:end]).hexdigest():
            raise RuntimeError('Outside-app checksum mismatch; no reboot or rewrite')
    report['outside_app_unchanged']=True

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--complete-approved-upgrade-usb-only',action='store_true')
    args=parser.parse_args()
    if not args.complete_approved_upgrade_usb_only:raise RuntimeError('Existing approved upgrade and USB-only preparation required')
    output=SOURCE/'verification-completion.json'
    if output.exists():raise RuntimeError('Completion attempt already exists; inspect it before proceeding')
    attempt=json.loads((SOURCE/'deployment-report.json').read_text(encoding='utf-8'))
    assert attempt['error']=='FatalError: Corrupt data, expected 0x1000 bytes but received 0xa12 bytes'
    assert attempt['site_confirmed'] and attempt['flash_may_have_been_modified'] and attempt['transport_closed']
    assert not attempt['rebooted'] and not attempt['readback_verified']
    assert attempt['pre_update_state']['startup_power_off_verified'] and attempt['pre_update_state']['startup_power_mv']<=1000
    spec=importlib.util.spec_from_file_location('deployment0315',ROOT/'outputs/firmware/servo-console-0.3.15/host/deploy_manual_range.py')
    deploy=importlib.util.module_from_spec(spec);spec.loader.exec_module(deploy)
    current,image,layout,_,identity=deploy.prepare()
    backup=(SOURCE/'private-preupdate/full-flash.bin').read_bytes()
    assert backup==current and hashlib.sha256(backup).hexdigest()==attempt['preupdate_backup_sha256']
    assert hashlib.sha256(image).hexdigest()==attempt['image_sha256']==deploy.EXPECTED_IMAGE
    report=dict(created_utc=datetime.now(timezone.utc).isoformat(),passed=False,
        flash_write_commands=0,flash_erase_commands=0,host_servo_write_commands=0,
        baud=115200,readback_verified=False,outside_app_unchanged=False,rebooted=False,
        usb_boot_verified=False,transport_closed=False,error=None,
        original_write_attempt='deployment-report.json',original_readback_error=attempt['error'])
    link=None
    try:
        deploy.load_flash_dependencies();deploy.workbench_idle()
        from esptool.targets.esp32 import ESP32ROM
        link=deploy.helpers.SerialTransport()
        esp=ESP32ROM(link.link,baud=115200)
        esp.connect(mode='default_reset',attempts=1)
        if (esp.get_chip_description()!=identity['chip'] or esp.get_chip_revision()!=identity['revision']
            or esp.get_secure_boot_enabled() or esp.get_flash_encryption_enabled()):
            raise RuntimeError('Device identity or security mismatch')
        esp=esp.run_stub()
        if hex(esp.flash_id())!=identity['flash_id_hex']:raise RuntimeError('Flash identity mismatch')
        esp.flash_set_parameters(len(current))
        # Keep 115200 through the read and the final application boot.
        verify_flash(esp,current,image,layout,report)
        print('PASS: exact application readback and both outside-app checksums',flush=True)
        esp.hard_reset();report['rebooted']=True
        link.link.timeout=.1;link.link.write_timeout=.5
        time.sleep(1)
        report['post_update_state']=deploy.verify_usb_boot(link)
        report['usb_boot_verified']=True;report['passed']=True
    except Exception as exc:
        report['error']=type(exc).__name__+': '+str(exc)
        raise
    finally:
        if link is not None:link.close();report['transport_closed']=True
        output.write_bytes((json.dumps(report,indent=2)+'\n').encode('utf-8'))
        print(json.dumps({k:v for k,v in report.items() if k!='post_update_state'},indent=2),flush=True)

if __name__=='__main__':main()
