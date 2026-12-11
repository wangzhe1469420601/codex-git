"""Meaningful offline geometry checks; does not test hardware or motion limits."""
import hashlib
import json
import math
from pathlib import Path

OUT = Path(__file__).resolve().parent


def apply(t, p):
    return [sum(t[i][j]*p[j] for j in range(3))+t[i][3] for i in range(3)]


def main():
    g=json.loads((OUT/'geometry.json').read_text(encoding='utf8'))
    checked=[]
    for name, record in g['source_files'].items():
        h=hashlib.sha256()
        with Path(record['path']).open('rb') as f:
            for block in iter(lambda:f.read(1048576),b''):h.update(block)
        assert h.hexdigest()==record['sha256'],name
        checked.append(name)
    for name,p in g['points'].items():
        assert math.dist(apply(g['transforms']['T_C_S'],p['S_mm']),p['C_mm'])<1e-8,name
        assert math.dist(apply(g['transforms']['T_C_Wc'],p['Wc_mm']),p['C_mm'])<1e-8,name
        assert math.dist(apply(g['transforms']['T_Wc_G'],p['G_mm']),p['Wc_mm'])<1e-8,name
    for name,t in g['transforms'].items():
        if t is None:continue
        assert t[3]==[0,0,0,1],name
        r=[row[:3] for row in t[:3]]
        determinant=sum(r[0][i]*(r[1][(i+1)%3]*r[2][(i+2)%3]-r[1][(i+2)%3]*r[2][(i+1)%3]) for i in range(3))
        assert abs(determinant-1)<1e-10,name
        for i in range(3):
            for j in range(3):assert abs(sum(r[k][i]*r[k][j] for k in range(3))-(i==j))<1e-10,name
    samples=[]
    L=g['mechanism']['L_mm']
    tip=g['candidates_saved_cad']['tip_front_face_centroid']
    for angle in (0,30,-30,60):
        q=math.radians(angle)
        moving={}
        for side,sign in [('left',1),('right',-1)]:
            for label in ('front','rear'):
                start=g['points'][f'{side}_{label}_fixed']['G_mm']
                end=[start[0]+L*math.sin(q),start[1]+sign*L*math.cos(q),start[2]]
                assert abs(math.dist(start,end)-L)<1e-9
                moving[f'{side}_{label}']=end
            saved_tip=g['points'][side+'_tip_front_face_centroid']['G_mm']
            saved_pivot=g['points'][side+'_front_moving']['G_mm']
            moving[side+'_tip']=[moving[side+'_front'][i]+saved_tip[i]-saved_pivot[i] for i in range(3)]
            assert abs(math.dist(moving[side+'_front'],moving[side+'_rear'])-g['mechanism']['parallelogram_checks'][side]['ground_length_mm'])<1e-9
        centre=[(moving['left_tip'][i]+moving['right_tip'][i])/2 for i in range(3)]
        width=math.dist(moving['left_tip'],moving['right_tip'])
        assert abs(centre[0]-tip['G_mm'][0]-L*math.sin(q))<1e-8
        assert abs(width-(tip['saved_cad_reference_separation_mm']-2*L+2*L*math.cos(q)))<1e-8
        samples.append({'algebraic_angle_deg':angle,'reference_centre_G_mm':centre,'tip_reference_separation_mm':width,'is_authorized_motion':False})
    assert abs(samples[1]['tip_reference_separation_mm']-samples[2]['tip_reference_separation_mm'])<1e-8
    assert abs(samples[1]['reference_centre_G_mm'][0]-samples[2]['reference_centre_G_mm'][0])>40
    assert g['fixed_tcp']['original_home_tick']==2514
    assert g['fixed_tcp']['q_home_rad'] is None
    assert g['fixed_tcp']['reference_in_G_at_home_mm'] is None
    assert g['transforms']['T_Wr_TCP_fixed'] is None
    assert g['transforms']['tool_frame_offset_tool_axes_mm'] is None
    assert g['hardware_xyz_ready'] is False
    result={'status':'passed','source_sha256_verified':checked,'named_points_transform_checks':len(g['points']),'right_handed_transforms':True,'four_bar_closure_and_reference_motion_samples':samples,'opening_alone_cannot_resolve_signed_branch':True,'home_tcp_remains_null':True,'hardware_access':False,'validation_scope':'STEP identity, analytic frame composition, four-bar geometry; no physical precision, collision or motion-limit claim'}
    (OUT/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf8',newline='\n')
    print(json.dumps({'status':'passed','sha_files':len(checked),'named_points':len(g['points']),'algebraic_samples':len(samples),'hardware_xyz_ready':False}))


if __name__=='__main__':main()
