"""Offline direction matrix through controller and MockDriver feedback.

No serial module is imported. Each case gets its own mock and temporary log.
CAD nominal geometry and explicit simulated encoder mapping; no physical execution.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from app.controller import AngleController
from app.mock_driver import MockDriver
from app.model import default_config, save_config
from app.cad_tool import load_cad_tool_model


def expected_axes(ticks):
    """Independent hand convention: forward/left/up at yaw=0,pitch=180.

    Synthetic mounting rotates the legacy wrist frame 180 degrees about X.
    Positive physical tool elevation is 180 minus the legacy pitch.
    """
    yaw = math.radians(180-ticks[0]*360/4096)
    pitch = math.radians((ticks[1]*360/4096-180)
                         +(ticks[3]*360/4096-90)+ticks[4]*360/4096-90)
    elevation = math.pi-pitch
    cy,sy,ce,se = math.cos(yaw),math.sin(yaw),math.cos(elevation),math.sin(elevation)
    return [[ce*cy,ce*sy,se],[-sy,cy,0.],[-se*cy,-se*sy,ce]]


def run():
    config=default_config()
    model=load_cad_tool_model(config)
    cases=[]
    for yaw in (-120,-60,0,60,120):
        for pitch in (120,180,240):
            initial=[round((180-yaw)*4096/360),2048,2048,2048,round(pitch*4096/360),2514]
            for axis in range(4):
                for direction in (-1,1):
                    with tempfile.TemporaryDirectory() as folder:
                        path=Path(folder)/'arm.json';save_config(path,config)
                        driver=MockDriver(config,motion_duration_s=0,initial_positions=initial)
                        controller=AngleController(path,driver_factory=lambda *_:driver,log_directory=folder)
                        try:
                            controller.connect().result(2)
                            before=model.forward(initial)
                            if axis==3:
                                controller.move_gripper_tool(direction*5,speed_deg_s=200*360/4096).result(3)
                            else:
                                delta=[0.,0.,0.];delta[axis]=direction*10.
                                controller.move_tool(delta,speed_deg_s=200*360/4096).result(5)
                            feedback=controller.snapshot()['positions']
                            after=model.forward(feedback)
                            world_delta=[b-a for a,b in zip(before['position_mm'],after['position_mm'])]
                            local_actual=[sum(v*a for v,a in zip(world_delta,basis)) for basis in expected_axes(initial)]
                            if axis==3:
                                passed=(feedback[:5]==initial[:5] and direction*(initial[5]-feedback[5])>0
                                        and max(abs(v) for v in world_delta)<1e-10)
                                residual=0.
                            else:
                                desired=[0.,0.,0.];desired[axis]=direction*10.
                                residual=math.dist(local_actual,desired)
                                passed=(direction*local_actual[axis]>9. and residual<=1.
                                        and feedback[5]==initial[5])
                            cases.append(dict(yaw_deg=yaw,legacy_pitch_deg=pitch,axis='XYZT'[axis],
                                              direction=direction,start_ticks=initial,feedback_ticks=feedback,
                                              actual_local_delta_mm=local_actual,position_error_mm=residual,
                                              gripper_tick_delta=feedback[5]-initial[5],passed=passed))
                        except Exception as exc:
                            cases.append(dict(yaw_deg=yaw,legacy_pitch_deg=pitch,axis='XYZT'[axis],
                                              direction=direction,passed=False,error=str(exc)))
                        finally:
                            controller.disconnect().result(3);controller.shutdown()
    return dict(schema='tool-frame-offline-simulation/1',date='2026-12-12',device_access=False,
                physical_validation=False,synthetic_geometry=False,geometry_kind='cad_nominal',encoder_mapping='simulation_only',reference_home_gripper_ticks=2514,
                fixed_tcp=True,case_count=len(cases),passed_count=sum(c['passed'] for c in cases),
                max_position_error_mm=max(c.get('position_error_mm',0.) for c in cases),cases=cases)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'reports/tool-frame-simulation.json')
    args=parser.parse_args()
    report=run();args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print(json.dumps({k:v for k,v in report.items() if k!='cases'},ensure_ascii=False))
    return 0 if report['case_count']==report['passed_count'] else 1


if __name__=='__main__':
    raise SystemExit(main())
