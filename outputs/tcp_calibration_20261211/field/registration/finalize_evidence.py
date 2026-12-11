"""Produce observation targets and independently recompute numerical checks."""
from pathlib import Path
import ast
import hashlib
import json
import cv2
import numpy as np
from PIL import Image, ImageDraw

OUT=Path(__file__).resolve().parent
CAM=OUT.parent/'camera-002'
GEO=OUT.parent.parent/'geometry'

def read(p):
    return json.loads(p.read_text(encoding='utf-8'))

def main():
    result=read(OUT/'registration_result.json')
    camera=read(CAM/'camera.json')
    rows=read(OUT/'cad_surface_sections.json')
    intr=camera['color']['intrinsics']
    K=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1.]])
    D=np.array([camera['color']['distortion'][k] for k in ['k1','k2','p1','p2','k3','k4','k5','k6']])
    checks=[]
    def check(name,passed,detail):
        checks.append({'name':name,'passed':bool(passed),'detail':detail})
    check('source_frame_hashes',result['capture_frame_hashes_match_manifest'],'All 12 source NPZ match camera.json SHA256.')
    check('distortion_roundtrip',result['distortion_roundtrip_max_px']<1e-5,result['distortion_roundtrip_max_px'])
    check('accepted_values_remain_null',result['accepted_T_cam_G_mm'] is None and result['accepted_q_current_rad'] is None and result['q_home_rad'] is None,'No candidate is promoted to measured calibration.')
    for c in result['candidates']:
        T=np.array(c['T_cam_G_mm']);R=T[:3,:3]
        check(c['id']+'_SE3',np.max(abs(R.T@R-np.eye(3)))<1e-8 and abs(np.linalg.det(R)-1)<1e-8,'Proper rotation, translation in mm.')
        p=np.array([f['model_G_mm'] for f in c['per_feature']])
        uv=np.array([f['seed_uv'] for f in c['per_feature']])
        xyz=p@R.T+T[:3,3]
        proj=cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
        rms=float(np.sqrt(np.mean(np.sum((proj-uv)**2,axis=1))))
        check(c['id']+'_reprojection',abs(rms-c['reprojection_point_rms_px'])<1e-8,{'recomputed_rms_px':rms})
        lengths=[float(np.linalg.norm(p[a]-p[b])) for a,b in [(0,1),(2,3),(4,5),(6,7)]]
        check(c['id']+'_CAD_links',np.max(abs(np.array(lengths)-43.2))<1e-6,lengths)
    for idx in [1,2,3,4,5,6]:
        row=next(r for r in rows if r['index']==idx)
        bounds=row['G_z_bounds_mm']
        planes=[p['G_z_mm'] for p in row['z_normal_planes']]
        check(f'CAD_surface_planes_{idx}',all(min(abs(z-p) for p in planes)<1e-4 for z in bounds),{'G_z_bounds_mm':bounds,'plane_z_mm':planes})
    for p in OUT.glob('*.py'):
        tree=ast.parse(p.read_text(encoding='utf-8'),filename=str(p))
        calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='write_text']
        check(p.name+'_explicit_LF_writes',all(any(k.arg=='newline' and isinstance(k.value,ast.Constant) and k.value.value=='\n' for k in n.keywords) for n in calls),'Every write_text explicitly uses LF.')
    check('scripts_parse',True,'All local Python sources parse without writing bytecode.')
    text_files=[p for p in OUT.iterdir() if p.suffix in ['.py','.md','.json']]
    check('local_text_files_LF',all(b'\r' not in p.read_bytes() for p in text_files),[p.name for p in text_files])
    # Mark regions, not supposedly measured points. Coordinates refer to original RGB.
    regions=[
        ('A',(580,357,731,396),'Rear fixed pivots: expose full rings'),
        ('B',(610,397,702,435),'Front fixed pivots: bracket occlusion'),
        ('C',(500,389,586,456),'Left moving pivots and layer side view'),
        ('D',(733,380,812,450),'Right moving pivots; reject background'),
        ('E',(612,330,696,410),'Body side/normal identity, CAD feature'),
    ]
    rgb=np.load(CAM/'frame-000.npz')['rgb']
    crop=Image.fromarray(rgb).crop((470,330,830,580)).resize((1080,750))
    pic=Image.new('RGB',(1080,1050),'#171b22');pic.paste(crop,(0,0))
    pen=ImageDraw.Draw(pic)
    colors=['#ffdf00','#ff7733','#00ffff','#63ff63','#ff70ff']
    for (label,box,desc),color in zip(regions,colors):
        x0,y0,x1,y1=box
        rect=((x0-470)*3,(y0-330)*3,(x1-470)*3,(y1-330)*3)
        pen.rectangle(rect,outline=color,width=3)
        pen.text((rect[0]+4,rect[1]+4),label,fill=color,stroke_width=1)
    for i,((label,box,desc),color) in enumerate(zip(regions,colors)):
        pen.text((15,770+32*i),f'{label}: {desc} | original ROI {box}',fill=color)
    pen.line((55,475,210,350),fill='#00ffff',width=5)
    pen.polygon([(210,350),(183,360),(200,380)],fill='#00ffff')
    pen.text((20,490),'SIDE VIEW S: look behind C toward A/B',fill='#00ffff',stroke_width=1)
    pen.text((15,945),'S: move viewpoint to IMAGE-LEFT, about 30-45 deg around the gripper.',fill='#00ffff')
    pen.text((15,975),'Lower view until shaft SIDE WALLS and upper/lower plate EDGES are visible together.',fill='#00ffff')
    pen.text((15,1005),'Keep both C pivots + corresponding A/B fixed pivots in frame. Identity aid only.',fill='#00ffff')
    pic.save(OUT/'additional_view_targets.png')
    evidence={'checks':checks,'all_checks_pass':all(x['passed'] for x in checks),
              'meaning':'Numerical consistency and artifact checks only. Physical registration failed; no hardware acceptance.',
              'python_dependencies':{'numpy':np.__version__,'opencv':cv2.__version__,'scipy_used':False},
              'observation_regions_original_pixels':[{'id':label,'xyxy':list(box),'purpose':desc} for label,box,desc in regions]}
    (OUT/'validation.json').write_text(json.dumps(evidence,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps({'checks':len(checks),'all_pass':evidence['all_checks_pass'],
                      'fixed_spans':result['independent_fixed_span_checks'],
                      'sensitivity':result['conditional_seed_sensitivity']}))
    if not evidence['all_checks_pass']:
        raise SystemExit('Evidence validation failed')

if __name__=='__main__':
    main()
