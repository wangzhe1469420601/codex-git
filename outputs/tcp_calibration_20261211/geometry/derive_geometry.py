"""Derive named frames, references and kinematic constraints from extracted faces."""
from pathlib import Path
import json
import math

OUT = Path(__file__).resolve().parent


def read(name):
    folder = OUT / 'work' if name.endswith('_features.json') else OUT
    return json.loads((folder / name).read_text(encoding='utf-8'))


def write(name, data):
    (OUT / name).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8', newline='\n')


def mean(points):
    return [sum(p[i] for p in points) / len(points) for i in range(3)]


def sub(a, b):
    return [x-y for x, y in zip(a, b)]


def transform(p, t):
    return [p[1] + t[0], -p[0] + t[1], p[2] + t[2]]


def matrix(t, r=None):
    r = r or [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    return [[*r[i], t[i]] for i in range(3)] + [[0, 0, 0, 1]]


def unique_axes(row, radius, axis):
    result = []
    for c in row['cylinders']:
        if abs(c['radius_mm']-radius) > 1e-4 or abs(c['axis'][axis]) < .999999:
            continue
        if not any(math.dist(c['origin_mm'], d['origin_mm']) < 1e-4 for d in result):
            result.append(c)
    return result


def main():
    rows = read('source_gripper_features.json')
    provenance = read('provenance.json')
    report = json.loads(Path(provenance['legacy_report']['path']).read_text(encoding='utf-8'))
    assert provenance['source_gripper']['sha256']==report['source_sha256']['gripper']
    shift = report['translation_source_to_arm_mm']
    wc = report['wrist_axis_point_source_cad_mm']
    bracket = next(r for r in rows if 'Theta' in r['name'])
    ears = unique_axes(bracket, 5.4, 0)
    assert len(ears) == 2
    ear_plane_x = sorted(set(round(f['origin_mm'][0], 8) for f in bracket['planes'] if abs(f['normal'][0])>.999999 and f['area_mm2']>600))
    assert len(ear_plane_x)==4
    ear_thickness = ((ear_plane_x[1]-ear_plane_x[0])+(ear_plane_x[3]-ear_plane_x[2]))/2
    small_ears=unique_axes(bracket,1.6,0)
    assert len(small_ears)==8
    bolt_radii=[min(math.dist(h['origin_mm'][1:],e['origin_mm'][1:]) for e in ears) for h in small_ears]
    bolt_circle=2*sum(bolt_radii)/len(bolt_radii)
    assert max(abs(r-7) for r in bolt_radii)<1e-5
    origin_s = mean([e['origin_mm'] for e in ears])
    origin_c = transform(origin_s, shift)
    def located(p):
        pc = transform(p, shift)
        return {'S_mm': p, 'C_mm': pc, 'Wc_mm': sub(pc, wc), 'G_mm': sub(pc, origin_c)}
    points = {}
    z_plane = (rows[5]['bounds'][2] + rows[5]['bounds'][5]) / 2
    fixed = unique_axes(rows[0], 3.06, 2)
    assert len(fixed) == 4
    for side, indices, sign in [('left', (1, 4, 5), -1), ('right', (2, 3, 6), 1)]:
        for label, index in zip(('front', 'rear'), indices[:2]):
            axes = unique_axes(rows[index], 3.06, 2)
            assert len(axes) == 2
            axes.sort(key=lambda e: abs(e['origin_mm'][0]-origin_s[0]))
            for kind, axis in zip(('fixed', 'moving'), axes):
                p = [*axis['origin_mm'][:2], z_plane]
                points[f'{side}_{label}_{kind}'] = {**located(p), 'definition': 'Cylinder axis intersected with central finger plate mid-plane; z is a chosen common section, not cylinder endpoint', 'source_instance_index': index, 'source_face_index': axis['face_index'], 'radius_mm': axis['radius_mm']}
                if kind == 'fixed':
                    assert min(math.dist(p[:2], c['origin_mm'][:2]) for c in fixed) < 1e-6
        item = rows[indices[2]]
        terminal_axes=unique_axes(item,3.06,2)
        for label in ('front','rear'):
            assert min(math.dist(points[f'{side}_{label}_moving']['S_mm'][:2],axis['origin_mm'][:2]) for axis in terminal_axes)<1e-6
        face = max((f for f in item['planes'] if abs(f['normal'][1]) > .999999), key=lambda f:f['centroid_mm'][1])
        points[side + '_tip_front_face_centroid'] = {**located(face['centroid_mm']), 'source_instance_index': item['index'], 'source_face_index': face['face_index'], 'face_area_mm2': face['area_mm2'], 'definition': 'Area centroid of furthest forward planar end face of central 1.5 mm finger plate; a geometric candidate, not a contact centroid'}
        valley = [f for f in item['planes'] if abs(f['normal'][0]) > .999999 and f['centroid_mm'][1] > 570]
        assert len(valley) == 1
        points[side + '_tip_valley_face_centroid'] = {**located(valley[0]['centroid_mm']), 'source_instance_index': item['index'], 'source_face_index': valley[0]['face_index'], 'definition': 'Last straight inward-facing tooth valley planar face centroid on central finger plate'}
    length = {}
    closure = {}
    for side in ('left','right'):
        for label in ('front','rear'):
            length[side+'_'+label] = math.dist(points[f'{side}_{label}_fixed']['S_mm'], points[f'{side}_{label}_moving']['S_mm'])
        ground = sub(points[f'{side}_front_fixed']['G_mm'], points[f'{side}_rear_fixed']['G_mm'])
        coupler = sub(points[f'{side}_front_moving']['G_mm'], points[f'{side}_rear_moving']['G_mm'])
        closure[side] = {'ground_vector_G_mm':ground, 'coupler_vector_G_mm':coupler, 'ground_length_mm':math.dist(ground,[0,0,0]), 'coupler_length_mm':math.dist(coupler,[0,0,0]), 'vector_residual_mm':math.dist(ground,coupler)}
    candidate = {}
    for feature in ('tip_front_face_centroid','tip_valley_face_centroid'):
        left, right = [points[side+'_'+feature] for side in ('left','right')]
        centre = mean([left['S_mm'],right['S_mm']])
        candidate[feature] = {**located(centre), 'saved_cad_reference_separation_mm':math.dist(left['S_mm'],right['S_mm']), 'definition':'Midpoint of explicitly located left and right CAD reference points', 'is_home':False, 'is_physical_contact_centre':False}
    # Readback validation compares all 67 located solids, independently in both deliveries.
    verification = {}
    mounting = {}
    for file in ('delivered_detail_features.json','delivered_assembly_features.json'):
        assembly = read(file)
        gripper = next(r for r in assembly if 'Gripper-A_original' in r['name'])
        assert len(gripper['solids']) == len(rows) == 67
        residuals=[]
        matched=[]
        for row in rows:
            b=row['bounds']
            expected=[b[1]+shift[0],-b[3]+shift[1],b[2]+shift[2],b[4]+shift[0],-b[0]+shift[1],b[5]+shift[2]]
            distances=[max(abs(x-y) for x,y in zip(expected,s['bounds_mm'])) for s in gripper['solids']]
            best=min(range(len(distances)),key=distances.__getitem__)
            assert distances[best]<1e-5
            matched.append(best);residuals.append(distances[best])
        assert len(set(matched)) == 67
        db = gripper['solids'][matched[bracket['index']]]
        ear_c = unique_axes(db,5.4,1)
        assert len(ear_c)==2
        horn = next(r for r in assembly if 'output_horns' in r['name'])
        hb=[s['bounds_mm'] for s in horn['solids']]
        # Horn radial bounds are centred on the physical rotation axis in C x/z.
        active, passive=sorted(hb,key=lambda b:b[1])
        recovered_wc=[(active[0]+active[3])/2,(active[1]+passive[4])/2,(active[2]+active[5])/2]
        assert math.dist(wc,recovered_wc)<1e-5
        axis_evidence=[]
        for solid in horn['solids']:
            centre_axes=[c for c in solid['cylinders'] if abs(c['axis'][1])>.999999 and math.hypot(c['origin_mm'][0]-wc[0],c['origin_mm'][2]-wc[2])<1e-5]
            assert len(centre_axes)>=3
            axis_evidence.append({'solid_index':solid['solid_index'],'coaxial_face_count':len(centre_axes),'max_xz_residual_mm':max(math.hypot(c['origin_mm'][0]-wc[0],c['origin_mm'][2]-wc[2]) for c in centre_axes),'radii_mm':sorted(set(round(c['radius_mm'],6) for c in centre_axes))})
        feature_residual=[]
        for name,point in points.items():
            solid=gripper['solids'][matched[point['source_instance_index']]]
            if 'fixed' in name or 'moving' in name:
                axes=unique_axes(solid,3.06,2)
                residual=min(math.dist(point['C_mm'][:2],c['origin_mm'][:2]) for c in axes)
            else:
                residual=min(math.dist(point['C_mm'],f['centroid_mm']) for f in solid['planes'])
            assert residual<1e-5
            feature_residual.append(residual)
        plane_rows=[]
        for label,normal_axis,normal_sign,predicate in [
            ('active_ear_inner',1,-1,lambda f:abs(f['origin_mm'][1]-min(e['origin_mm'][1] for e in ear_c))<1e-5),
            ('passive_ear_inner',1,1,lambda f:abs(f['origin_mm'][1]-max(e['origin_mm'][1] for e in ear_c))<1e-5),
            ('bracket_gripper_contact',0,1,lambda f:abs(f['origin_mm'][0]-(max(r['origin_mm'][1] for r in bracket['planes'] if abs(r['normal'][1])>.999999)+shift[0]))<1e-5)]:
            candidates=[f for f in db['planes'] if abs(f['normal'][normal_axis])>.999999 and predicate(f)]
            assert candidates
            f=max(candidates,key=lambda f:f['area_mm2'])
            normal=[0,0,0];normal[normal_axis]=normal_sign
            plane_rows.append({'name':label,'point_C_mm':f['centroid_mm'],'normal_C':normal,'face_index':f['face_index'],'area_mm2':f['area_mm2'],'equation':'normal_C dot (p_C - point_C) = 0; normal sign is declared geometric convention'})
        mounting={'planes':plane_rows,'ear_inner_spacing_mm':abs(ear_c[0]['origin_mm'][1]-ear_c[1]['origin_mm'][1]),'ear_plate_thickness_mm':ear_thickness,'ear_plate_thickness_status':'measured opposing source STEP plane separation','active_horn_mating_plane_y_C_mm':active[1],'passive_horn_mating_plane_y_C_mm':passive[4],'nominal_passive_gap_mm':max(e['origin_mm'][1] for e in ear_c)-passive[4],'gap_is_prescribed_spacer':False,'small_hole_diameter_mm':sum(2*h['radius_mm'] for h in small_ears)/len(small_ears),'ear_centre_hole_diameter_mm':sum(2*e['radius_mm'] for e in ears)/2,'bolt_circle_diameter_mm':bolt_circle}
        verification[file]={'gripper_unique_solid_matches':67,'max_bounds_residual_mm':max(residuals),'max_named_feature_residual_mm':max(feature_residual),'recovered_wrist_origin_C_mm':recovered_wc,'wrist_origin_residual_mm':math.dist(wc,recovered_wc),'wrist_coaxial_cylinder_evidence':axis_evidence,'bracket_ear_axis_centres_C_mm':[e['origin_mm'] for e in ear_c], 'bracket_solid_index':matched[bracket['index']]}
    assert max(abs(v-43.2) for v in length.values())<1e-6
    assert max(v['vector_residual_mm'] for v in closure.values())<1e-6
    L=sum(length.values())/4
    d0=candidate['tip_front_face_centroid']['saved_cad_reference_separation_mm']
    result={
        'schema':'tcp-cad-geometry/1','units':{'length':'mm','angle':'rad'},'hardware_access':False,'hardware_xyz_ready':False,
        'source_files':provenance,
        'convention':{'vectors':'column','T_A_B':'p_A = T_A_B @ p_B; maps B coordinates to A','axes':'right-handed'},
        'frames':{'C':'Delivered assembly STEP global frame, not controller base','S':'Official supplier Gripper-A STEP global frame; not body frame G','Wc':'Origin at wrist axis midway between horn mating planes; axes parallel C','G':'Origin midway between bracket ear centre-hole axes at inner faces; X forward, Y left, Z up in CAD nominal pose; axes parallel C','Wr':'Program wrist reference; installation and encoder mapping to Wc uncalibrated','TCP':'Selected reference midpoint frozen at original HOME ID1=2514; orientation to be chosen/measured'},
        'transforms':{'T_C_S':matrix(shift,[[0,1,0],[-1,0,0],[0,0,1]]),'T_C_Wc':matrix(wc),'T_C_G':matrix(origin_c),'T_Wc_G':matrix(sub(origin_c,wc)),'T_Wr_Wc':None,'T_Wc_Wr':None,'T_Wr_TCP_fixed':None,'tool_frame_offset_tool_axes_mm':None},
        'wrist':{'origin_C_mm':wc,'axis_C':[0,1,0],'axis_sign_note':'Geometric +C.Y convention only; positive encoder direction unknown','bracket_midpoint_C_mm':origin_c,'bracket_midpoint_Wc_mm':sub(origin_c,wc),'saved_horn_clocking_deg':45,'clocking_is_encoder_zero':False,'two_sides_four_screws_each':'user-confirmed topology only'},
        'mounting':mounting,
        'points':points,'candidates_saved_cad':candidate,
        'finger_dimensions':{'central_plate_envelope_G_xyz_mm':[rows[5]['bounds'][4]-rows[5]['bounds'][1],rows[5]['bounds'][3]-rows[5]['bounds'][0],rows[5]['bounds'][5]-rows[5]['bounds'][2]],'upper_stiffener_envelope_G_xyz_mm':[rows[36]['bounds'][4]-rows[36]['bounds'][1],rows[36]['bounds'][3]-rows[36]['bounds'][0],rows[36]['bounds'][5]-rows[36]['bounds'][2]],'finger_stack_outer_height_mm':rows[36]['bounds'][5]-rows[38]['bounds'][2],'left_front_pivot_to_tip_G_mm':sub(points['left_tip_front_face_centroid']['G_mm'],points['left_front_moving']['G_mm']),'left_front_pivot_to_valley_G_mm':sub(points['left_tip_valley_face_centroid']['G_mm'],points['left_front_moving']['G_mm']),'custom_sleeve_or_pad_offset_mm':None,'physical_shape_match_verified':False},
        'mechanism':{'classification':'CAD supports bilateral planar parallelogram four-bar mechanism','physical_verified':False,'link_lengths_mm':length,'parallelogram_checks':closure,'L_mm':L,'saved_q_rad':0.0,'q_definition':'Both links rotate from saved transverse-outward pose toward +G.X; positive q translates fingers forward; symmetry/meshing assumed ideal','centre_motion_formula_G':'p_ref(q) = p_ref_saved + [L*sin(q), 0, 0]','front_tip_reference_separation_formula':'d_tip(q) = d_tip_saved - 2*L + 2*L*cos(q)','front_tip_separation_constant_mm':d0-2*L,'valley_reference_separation_formula':'d_valley(q) = 2*L*cos(q)','inverse_opening_branch':'q = +/-acos((d_tip - (d_tip_saved-2*L))/(2*L)); branch requires signed forward displacement or pivot orientation','centre_is_constant_with_opening':False,'servo_tick_to_q':None,'saved_cad_servo_tick':None,'q_home_rad':None,'allowed_motion_range_rad':None,'gear_backlash_rad':None,'side_symmetry_physical_verified':False},
        'fixed_tcp':{'original_home_servo_id':1,'original_home_tick':2514,'reference_choice':None,'q_home_rad':None,'reference_in_G_at_home_mm':None,'formula':'T_Wr_TCP_fixed = T_Wr_Wc * T_Wc_G * T_G_TCP(q_home); evaluate once at original HOME; current ID1 does not update this constant','formula_if_axes_selected_parallel_G':'T_G_TCP(q_home) = [I, p_ref_saved_G + (L*sin(q_home),0,0); 0,1]','orientation_selected':False,'tool_frame_conversion':'Compute offset in program tool axes using its measured basis; Wc or C coordinates must not be pasted directly into tool_frame offset'},
        'readback_verification':verification,
        'optional_arm_dimensions':{'official_reference_mm':[236.82,30,215.99],'verified_from_step':False,'reason':'Not a prerequisite for end-effector extraction; no claim of controller/CAD frame equivalence'},
        'measurement_template':'measurements.json',
    }
    result['mechanism']['model_assumptions']=['Rigid links and revolute pivots at extracted cylindrical axes','Parallel corresponding pivot axes and unchanged coupler geometry','Single q formulas additionally assume mirrored motion of both fingers','No physical backlash, compliance, collision range or gear transmission inferred from saved STEP']
    result['mechanism']['asymmetric_centre_displacement_G_formula']='[L*(sin(q_left)+sin(q_right))/2, L*(cos(q_left)-cos(q_right))/2, 0] relative to saved CAD midpoint'
    write('geometry.json',result)
    write('view_metadata.json',{'frame':'C','A_alias':'A in drawing request is identical to C delivered assembly global; S is different','points':{k:v['C_mm'] for k,v in points.items()},'points_A_mm':{k:v['C_mm'] for k,v in points.items()},'tool_axes_A':{'X_forward':[1,0,0],'Y_left':[0,1,0],'Z_up':[0,0,1]},'wrist_axis':{'origin_C_mm':wc,'direction_C':[0,1,0]},'views':{'top':{'look_direction_C':[0,0,-1],'up_C':[1,0,0]},'side':{'look_direction_C':[0,-1,0],'up_C':[0,0,1]}},'reference_midpoints':{k:v['C_mm'] for k,v in candidate.items()},'link_pairs':[[f'{s}_{p}_fixed',f'{s}_{p}_moving'] for s in ('left','right') for p in ('front','rear')],'home_reference_is_unknown':True})
    print(json.dumps({'candidate':candidate,'T_Wc_G':result['transforms']['T_Wc_G'],'link_lengths':length,'readback':verification},ensure_ascii=True,indent=2))


if __name__=='__main__':
    main()
