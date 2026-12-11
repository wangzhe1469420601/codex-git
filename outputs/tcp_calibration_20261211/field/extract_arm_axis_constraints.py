"""Read nominal arm axes from existing official STEP horn cylinders."""
from pathlib import Path
import hashlib
import json
import math
import sys

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'geometry'))
from extract_geometry import read_assembly,surfaces,SOURCE


def distance(a,b):return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))


def main():
    path=next(SOURCE.rglob('*TYPE-1*WRIST.step'))
    _,_,parts=read_assembly(path)
    groups={'base':(15,16),'shoulder':(514,521),'elbow':(552,553),'wrist':(562,563)}
    result={}
    for name,indices in groups.items():
        rows=[]
        axis_index=2 if name=='base' else 1
        for index in indices:
            item=parts[index]
            assert '舵盘' in item['name']
            cylinders=[c for c in surfaces(item['shape'])['cylinders']
                       if abs(c['radius_mm']-9.6)<1e-5 and abs(c['axis'][axis_index])>.999999]
            assert cylinders, (name,index)
            for c in cylinders:
                point=list(c['origin_mm']);point[axis_index]=0.
                rows.append({'source_instance':index,'name':item['name'],'face_index':c['face_index'],
                             'radius_mm':c['radius_mm'],'axis_origin_C_mm':c['origin_mm'],
                             'axis_direction_C':c['axis'],'closest_point_C_mm':point})
        mean=[sum(r['closest_point_C_mm'][i] for r in rows)/len(rows) for i in range(3)]
        residual=max(distance(mean,r['closest_point_C_mm']) for r in rows)
        assert residual<1e-5
        direction=[0.,0.,0.];direction[axis_index]=1.
        result[name]={'line_point_C_mm':mean,'direction_C':direction,
                      'coaxial_residual_mm':residual,'evidence':rows}
    plane_y=result['base']['line_point_C_mm'][1]
    for name in ('shoulder','elbow','wrist'):
        point=list(result[name]['line_point_C_mm']);point[1]=plane_y
        result[name]['intersection_with_declared_motion_plane_C_mm']=point
    s,e,w=[result[name]['intersection_with_declared_motion_plane_C_mm'] for name in ('shoulder','elbow','wrist')]
    geometry={'upper_a':e[2]-s[2],'upper_b':e[0]-s[0],'fore_a':w[0]-e[0],'fore_b':w[2]-e[2]}
    previous={'upper_a':236.82,'upper_b':30.,'fore_a':215.99,'fore_b':0.}
    differences={key:geometry[key]-previous[key] for key in geometry}
    assert all(abs(value)<.01 for value in differences.values())
    old=json.loads((ROOT.parent/'geometry/geometry.json').read_text('utf-8'))
    wrist_mid=old['wrist']['origin_C_mm']
    assert abs(w[0]-wrist_mid[0])<1e-5 and abs(w[2]-wrist_mid[2])<1e-5
    output={'schema':'cad-arm-axis-constraints/1','status':'nominal_cad_determined',
            'device_access':False,'physical_mapping_verified':False,
            'source_path':str(path),'source_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
            'units':'mm','axes':result,'declared_motion_plane_y_C_mm':plane_y,
            'nominal_planar_geometry_mm':geometry,'previous_reference_mm':previous,
            'cad_minus_previous_reference_mm':differences,
            'Wc_mid_horns_minus_motion_plane_wrist_mm':[a-b for a,b in zip(wrist_mid,w)],
            'limitations':['Direction signs are CAD conventions, not encoder signs.',
                          'Axis-line positions do not define an axial origin without a datum.',
                          'The motion plane is declared through the base axis, not a physically surveyed plane.',
                          'The wrist horn midpoint differs from the planar model wrist along the wrist axis.',
                          'No encoder zero or program-wrist mounting rotation is inferred from the saved CAD pose.']}
    (ROOT/'cad-arm-axis-constraints.json').write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n','utf-8',newline='\n')
    print(json.dumps({'geometry_mm':geometry,'reference_differences_mm':differences,
                     'wrist_midplane_offset_mm':output['Wc_mid_horns_minus_motion_plane_wrist_mm'],
                     'physical_mapping_verified':False}))


if __name__=='__main__':main()
