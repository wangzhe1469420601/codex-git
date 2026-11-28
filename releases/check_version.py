"""Check source versions, release hashes and Git tags without device access."""
from pathlib import Path
import hashlib
import json
import re
import subprocess

root=Path(__file__).resolve().parents[1]
record=json.loads((root/'releases/2026-11-28.json').read_text(encoding='utf-8'))
app=root/record['desktop']['source']
fw=root/record['firmware']['source']
version=re.search(r'^VERSION = "([^"]+)"', (app/'app.py').read_text(encoding='utf-8'),re.M).group(1)
assert version==record['desktop']['version']
for relative, expected in record.get('desktop_source_sha256',{}).items():
    assert hashlib.sha256((app/relative).read_bytes()).hexdigest()==expected, relative
version_header=fw/'firmware/include/firmware_version.h'
if version_header.exists():
    firmware_version=re.search(r'#define ROARM_SERVO_VERSION "([^"]+)"', version_header.read_text(encoding='utf-8')).group(1)
    build='roarm-servo-console-'+firmware_version
else:
    build=re.search(r'BUILD="([^"]+)"', (fw/'firmware/include/control_api.h').read_text(encoding='utf-8')).group(1)
assert build=='roarm-servo-console-'+record['firmware']['version']
manifest=json.loads((fw/'artifacts/manifest.json').read_text(encoding='utf-8'))
assert manifest['image_sha256']==record['firmware']['sha256']
assert manifest['image_bytes']==record['firmware']['bytes']
for relative, expected in manifest['source_hashes'].items():
    assert hashlib.sha256((fw/relative).read_bytes()).hexdigest()==expected, relative
for relative, expected in record['integration_source_sha256'].items():
    source=root/record.get('integration_source_directory','releases/validation/initial-1.0.6')/relative
    assert hashlib.sha256(source.read_bytes()).hexdigest()==expected, relative
image=fw/'artifacts'/('roarm-servo-console-'+record['firmware']['version']+'.bin')
if image.exists():
    assert hashlib.sha256(image.read_bytes()).hexdigest()==record['firmware']['sha256']
executable=root/record['desktop'].get('artifact',record['desktop']['source']+'/dist/ArmStudio/ArmStudio.exe')
if executable.exists():
    assert hashlib.sha256(executable.read_bytes()).hexdigest()==record['desktop']['sha256']
for part in ('desktop','firmware'):
    tag='refs/tags/'+record[part]['tag']
    result=subprocess.run(['git','-C',str(root),'cat-file','-t',tag],capture_output=True,text=True,check=True)
    assert result.stdout.strip()=='tag'
    frozen=subprocess.run(['git','-C',str(root),'show',tag+':releases/2026-11-28.json'],capture_output=True,check=True)
    assert json.loads(frozen.stdout.decode('utf-8'))[part]['version']==record[part]['version']
print(json.dumps({'passed':True,'desktop':version,'firmware':build,
                  'firmware_source_hashes':len(manifest['source_hashes']),
                  'integration_source_hashes':len(record['integration_source_sha256']),
                  'firmware_image_checked':image.exists(),
                  'desktop_executable_checked':executable.exists(),
                  'annotated_tags':2,'hardware_accessed':False}))
