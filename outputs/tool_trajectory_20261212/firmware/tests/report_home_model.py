"""Generate a synthetic-only before/after table; never opens a device."""
from pathlib import Path
import csv
import io
import json
import shutil
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]
BASELINE=ROOT/'baseline/dev11'


def main():
    outputs=[];commands=[]
    with tempfile.TemporaryDirectory(prefix='home-model-report-',dir=ROOT) as directory:
        for stage,include,flags in [('before',BASELINE/'include',['-DHOME_RED_BASELINE']),
                                    ('after',ROOT/'firmware/include',[])]:
            binary=Path(directory)/(stage+'.exe')
            command=[shutil.which('g++') or 'g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic','-O2',
                     '-I'+str(include),'-I'+str(ROOT/'firmware/tests'),*flags,
                     str(ROOT/'firmware/tests/report_home_model.cpp'),'-o',str(binary)]
            subprocess.run(command,check=True,capture_output=True,text=True,timeout=90)
            result=subprocess.run([str(binary)],check=True,capture_output=True,text=True,timeout=15)
            commands.append(dict(command=command,stdout=result.stdout,exit_code=result.returncode))
            rows=list(csv.DictReader(io.StringIO(result.stdout)))
            if len(rows)!=6 or any(row['evidence_kind']!='synthetic' for row in rows):
                raise ValueError('Invalid simulated output')
            outputs.extend(rows)
    after=[row for row in outputs if row['stage']=='after']
    if any(row['reached']!='true' or abs(int(row['residual_ticks']))>8 or row['hold_ms']!='2000' for row in after):
        raise ValueError('Synthetic new HOME did not pass original target tolerance and hold')
    with (ROOT/'reports/synthetic-home-before-after.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(outputs[0]));writer.writeheader();writer.writerows(outputs)
    (ROOT/'reports/synthetic-home-before-after.json').write_text(json.dumps(
        dict(device_access=False,evidence_kind='synthetic',rows=outputs,commands=commands),indent=2)+'\n',encoding='utf-8')
    print(json.dumps(dict(rows=len(outputs),after_residuals=[int(row['residual_ticks']) for row in after],
                         device_access=False,evidence_kind='synthetic')))


if __name__=='__main__':main()
