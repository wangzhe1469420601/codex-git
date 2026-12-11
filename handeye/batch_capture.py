"""Execute an explicit finite list of bounded acquisition steps; stop on failure."""

import argparse
import json
from pathlib import Path
import subprocess
import sys

from .acquisition import AXES,validate_move
from .camera import write_json


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('plan',type=Path)
    p.add_argument('--execute',action='store_true')
    a=p.parse_args();plan=json.loads(a.plan.read_text(encoding='utf-8'))
    scope=json.loads(Path(plan['scope']).read_text(encoding='utf-8'))
    if not a.execute:
        print(json.dumps(plan,indent=2));return 0
    if scope.get('user_authorized') is not True:raise ValueError('Missing user authorization')
    last=Path(plan['initial_sample']);results=[]
    for step in plan['steps']:
        prior=json.loads((last/'stationary-sample.json').read_text(encoding='utf-8'))
        if not prior['ok']:raise ValueError('Previous sample failed')
        state=prior['robot_rows'][-1]['state']
        axis=step['axis'];delta=step['delta_ticks']
        if type(delta) is not int or not 1<=abs(delta)<=30:raise ValueError('Invalid batch step')
        target=state['positions'][AXES[axis]]+delta
        validate_move(state,scope,axis,target)
        output=Path(step['output'])
        if output.exists():raise FileExistsError(output)
        print(json.dumps({'event':'starting_step','axis':axis,'target':target,'output':str(output)}),flush=True)
        command=[sys.executable,'-B','-X','utf8','-m','handeye.acquisition','--scope',plan['scope'],
                 '--axis',axis,'--target',str(target),'--output',str(output),'--execute']
        code=subprocess.run(command,check=False).returncode
        results.append({'axis':axis,'delta':delta,'target':target,'output':str(output),'exit_code':code})
        write_json(a.plan.with_suffix('.result.json'),{'steps':results,'complete':False})
        if code:return code
        last=output
    write_json(a.plan.with_suffix('.result.json'),{'steps':results,'complete':True})
    return 0


if __name__=='__main__':raise SystemExit(main())
