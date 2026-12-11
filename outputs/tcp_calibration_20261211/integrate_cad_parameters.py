"""Populate documented nominal CAD evidence; leave HOME/mapping unknown."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT.parent/'angle_control_20261211/config'


def save(path, value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8',newline='\n')


def main():
    geometry_path = ROOT/'geometry/geometry.json'
    raw = geometry_path.read_bytes()
    geometry = json.loads(raw)
    sha = hashlib.sha256(raw).hexdigest()
    save(CONFIG/'tool_geometry_cad.json',geometry)
    record = json.loads((CONFIG/'tcp_measurements.template.json').read_text('utf-8'))
    record['wrist_cad_frame'] = {
        'name':'Wc',
        'origin':'Wrist axis at midpoint of two horn mating planes; see tool_geometry_cad.json',
        'axes':{'x':'Parallel +C.X in nominal CAD pose, forward',
                'y':'Parallel +C.Y in nominal CAD pose, left, wrist geometric axis',
                'z':'Parallel +C.Z in nominal CAD pose, up'},
        'source':{'kind':'cad','reference':f'tool_geometry_cad.json sha256={sha}; frames.Wc, wrist.origin_C_mm'}}
    record['cad_to_program_wrist']['from_frame'] = 'Wc'
    record['tool_rotation_in_cad'] = {'value':[[1,0,0],[0,1,0],[0,0,1]],
        'source':{'kind':'cad','reference':'tool_geometry_cad.json; nominal G axes in Wc only; physical installation still unmeasured'}}
    record['cad_reference'] = {
        'geometry_file':'tool_geometry_cad.json', 'geometry_sha256':sha,
        'status':'cad_nominal_only', 'is_home_tcp':False,
        'wrist_origin_C_mm':geometry['wrist']['origin_C_mm'],
        'T_Wc_G':geometry['transforms']['T_Wc_G'],
        'saved_cad_candidate_midpoint_Wc_mm':geometry['candidates_saved_cad']['tip_front_face_centroid']['Wc_mm'],
        'saved_cad_candidate_point_separation_mm':geometry['candidates_saved_cad']['tip_front_face_centroid']['saved_cad_reference_separation_mm'],
        'candidate_definition':'Central 1.5 mm finger plate front end face centroid; not selected physical TCP',
        'link_length_mm':geometry['mechanism']['L_mm'],
        'p_ref_G_formula':'[108.535744458503 + 43.2*sin(q_home), 0, -10.207566461051]',
        'q_home_rad':None,
        'nominal_mounting_dimensions':{k:geometry['mounting'][k] for k in (
            'ear_inner_spacing_mm','ear_plate_thickness_mm','small_hole_diameter_mm',
            'ear_centre_hole_diameter_mm','bolt_circle_diameter_mm','nominal_passive_gap_mm')},
        'installation_topology':{'kind':'user_confirmed','reference':'User photos and explicit identical mounting on both sides; four screws each side; no extra adapter plate'},
        'physical_axis_commissioning':'pending', 'physical_acceptance':'pending'}
    save(CONFIG/'tcp_measurements.json',record)
    profile = json.loads((CONFIG/'tool_frame.json').read_text('utf-8'))
    profile['evidence'] = {'cad_geometry_file':'tool_geometry_cad.json','cad_geometry_sha256':sha,
                           'measurement_record':'tcp_measurements.json',
                           'source_status':'CAD nominal geometry read back; HOME TCP and wrist mapping unknown',
                           'current_cad_opening_is_original_home':False}
    profile['calibration_status'] = {
        'cad_geometry':'determined_nominal', 'offline_transform_calculation':'implemented_and_tested',
        'physical_measurement':'pending', 'physical_acceptance':'pending'}
    profile['angle_mapping_status'] = 'Unverified geometric mapping from previous simulation; not physical encoder calibration'
    profile['cad_reference'] = record['cad_reference']
    if any(x is not None for x in profile['tool_offset_mm']):
        raise ValueError('An unmeasured physical offset must remain null')
    save(CONFIG/'tool_frame.json',profile)
    print(json.dumps({'nominal_geometry_sha256':sha,'home_tcp':None,'hardware_available':False}))


if __name__ == '__main__':
    main()
