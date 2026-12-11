"""Read-only RGB-D/CAD inspection; all artifacts remain beside this script."""
from pathlib import Path
import json
import cv2
import numpy as np
from PIL import Image, ImageDraw

OUT = Path(__file__).resolve().parent
FIELD = OUT.parent
CAM = FIELD / 'camera-002'
GEO = FIELD.parent / 'geometry'

SEEDS = {
    'left_rear_fixed': [594, 374],
    'left_rear_moving': [516, 404],
    'left_front_fixed': [627, 418],
    'left_front_moving': [559, 421],
    'right_rear_fixed': [718, 376],
    'right_rear_moving': [795, 395],
    'right_front_fixed': [684, 419],
    'right_front_moving': [756, 416],
}

def dump(name, data):
    (OUT / name).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8', newline='\n')

def main():
    frames = [np.load(p) for p in sorted(CAM.glob('frame-*.npz'))]
    rgb = frames[0]['rgb']
    depths = np.stack([f['depth_raw'] for f in frames]).astype(float)
    depths[depths == 0] = np.nan
    # Preserve all-frame invalid pixels while avoiding an all-NaN reduction.
    all_invalid = np.isnan(depths).all(axis=0)
    depths[0, all_invalid] = 0
    med = np.nanmedian(depths, axis=0)
    med[all_invalid] = np.nan
    depths[0, all_invalid] = np.nan
    canvas = Image.new('RGB', (1000, 8*150), 'white')
    draw = ImageDraw.Draw(canvas)
    records = []
    for i, (name, (u, v)) in enumerate(SEEDS.items()):
        x0, y0 = u-16, v-12
        crop = rgb[y0:v+13, x0:u+17]
        gray = cv2.cvtColor(crop, cv2.COLOR_RGB2GRAY)
        edge = cv2.Canny(gray, 25, 70)
        contours, _ = cv2.findContours(edge, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        choices = []
        for contour in contours:
            if len(contour) < 10:
                continue
            (cx, cy), (a, b), angle = cv2.fitEllipse(contour)
            if min(a,b) < 2 or max(a,b)>24 or min(a,b)/max(a,b)<.2:
                continue
            distance = np.hypot(cx-16,cy-12)
            if distance > 5:
                continue
            choices.append({'center_uv':[cx+x0,cy+y0], 'axes_px':[a,b],
                            'angle_deg':angle,'contour_count':len(contour),
                            'seed_distance_px':float(distance)})
        choices.sort(key=lambda x:x['seed_distance_px'])
        panel = Image.fromarray(crop).resize((165,125))
        canvas.paste(panel,(0,i*150))
        canvas.paste(Image.fromarray(edge).convert('RGB').resize((165,125)),(170,i*150))
        ds=med[y0:v+13,x0:u+17]
        dc=cv2.applyColorMap(np.clip((np.nan_to_num(ds,nan=500)-230)*1.8,0,255).astype('uint8'),cv2.COLORMAP_TURBO)
        canvas.paste(Image.fromarray(cv2.cvtColor(dc,cv2.COLOR_BGR2RGB)).resize((165,125)),(340,i*150))
        draws=ImageDraw.Draw(canvas)
        draws.line([(80,i*150),(80,i*150+125)],fill='red')
        draws.line([(0,i*150+60),(165,i*150+60)],fill='red')
        per_frame = []
        for d in depths:
            patch=d[v-2:v+3,u-2:u+3]
            values=patch[np.isfinite(patch)]
            per_frame.append({'center_z_mm':None if not np.isfinite(d[v,u]) else float(d[v,u]),
                              'patch_valid_fraction':float(len(values)/25),
                              'patch_median_mm':float(np.median(values)) if len(values) else None,
                              'patch_p10_p90_mm':np.percentile(values,[10,90]).tolist() if len(values) else None})
        records.append({'name':name,'manual_seed_uv':[u,v], 'seed_status':'unverified visual ROI, not measured CAD correspondence',
                        'ellipse_candidates_frame0':choices,'depth_5x5_by_frame':per_frame})
        draws.text((515,i*150+4),name,fill='black')
        draws.text((515,i*150+25),f'uv={u},{v}; z={med[v,u]:.1f} mm',fill='black')
        draws.text((515,i*150+45),f'ellipse candidates: {len(choices)}',fill='black')
        if choices:
            draws.text((515,i*150+65),f'nearest: {np.round(choices[0]["center_uv"],2)}',fill='black')
        draws.text((515,i*150+90),'RGB | Canny | depth (230..372 mm)',fill='black')
    canvas.save(OUT/'feature_evidence.png')
    overview=Image.fromarray(rgb).crop((470,330,830,580)).resize((1080,750))
    pen=ImageDraw.Draw(overview)
    for i,(name,(u,v)) in enumerate(SEEDS.items()):
        x,y=(u-470)*3,(v-330)*3
        pen.ellipse((x-9,y-9,x+9,y+9),outline='red',width=2)
        pen.text((x+11,y-9),str(i),fill='yellow')
    overview.save(OUT/'feature_labels.png')
    dump('feature_inspection.json',records)
    rows=json.loads((GEO/'work/source_gripper_features.json').read_text(encoding='utf-8'))
    geometry=json.loads((GEO/'geometry.json').read_text(encoding='utf-8'))
    shift=np.asarray(geometry['transforms']['T_C_S'])[:3,3]-np.asarray(geometry['transforms']['T_C_G'])[:3,3]
    summary=[]
    for r in rows:
        if r['index'] in [0,1,2,3,4,5,6,10,11,12,13,18,19,20,21,22,23,24,25,29,30,31,32]:
            summary.append({'index':r['index'],'name':r['name'],'S_bounds_mm':r['bounds'],
                            'G_z_bounds_mm':[r['bounds'][2]+shift[2],r['bounds'][5]+shift[2]],
                            'z_normal_planes':[{'face_index':f['face_index'],'G_z_mm':f['origin_mm'][2]+shift[2],
                                                'normal_S':f['normal'],'area_mm2':f['area_mm2']}
                                               for f in r['planes'] if abs(f['normal'][2])>.99999],
                            'z_parallel_cylinders':[{'face_index':f['face_index'],'radius_mm':f['radius_mm'],
                                                     'axis_S':f['axis'],'axis_origin_S_mm':f['origin_mm']}
                                                    for f in r['cylinders'] if abs(f['axis'][2])>.99999]})
    dump('cad_surface_sections.json',summary)
    for f in frames:
        f.close()
    print(json.dumps({'frames':len(frames),'features':len(records),'artifacts':['feature_evidence.png','feature_labels.png','feature_inspection.json','cad_surface_sections.json']}))

if __name__=='__main__':
    main()
