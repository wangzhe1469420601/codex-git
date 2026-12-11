"""Conditional CAD registration, never an accepted calibration.

Visual ROI seeds are explicitly unverified correspondences. RGB fitting and
RGB-D cross-checks are kept separate. No board pose enters the objective.
"""
from pathlib import Path
import hashlib
import json
import cv2
import numpy as np
from types import SimpleNamespace
from PIL import Image, ImageDraw

OUT = Path(__file__).resolve().parent
CAM = OUT.parent/'camera-002'
GEO = OUT.parent.parent/'geometry'

def read(path):
    return json.loads(path.read_text(encoding='utf-8'))

def dump(name, obj):
    def clean(v):
        if isinstance(v,dict):
            return {k:clean(x) for k,x in v.items()}
        if isinstance(v,list):
            return [clean(x) for x in v]
        if isinstance(v,float) and not np.isfinite(v):
            return None
        return v
    (OUT/name).write_text(json.dumps(clean(obj), ensure_ascii=False, indent=2, allow_nan=False)+'\n',encoding='utf-8',newline='\n')

def main():
    geometry=read(GEO/'geometry.json')
    camera=read(CAM/'camera.json')
    features=read(OUT/'feature_inspection.json')
    intr=camera['color']['intrinsics']
    K=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1.]])
    D=np.array([camera['color']['distortion'][k] for k in ['k1','k2','p1','p2','k3','k4','k5','k6']])
    names=[f['name'] for f in features]
    uv=np.array([f['manual_seed_uv'] for f in features],float)
    rays2=cv2.undistortPoints(uv[:,None],K,D,criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,100,1e-12)).reshape(-1,2)
    rays=np.c_[rays2,np.ones(len(uv))]
    repro=cv2.projectPoints(rays,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
    ray_error=float(np.max(np.linalg.norm(repro-uv,axis=1)))
    length=geometry['mechanism']['L_mm']
    zref=geometry['points']['left_front_fixed']['G_mm'][2]
    # These are actual bearing bounds from CAD, not fitted plane offsets.
    surfaces={
        'upper_bearings':{'rear':zref+7.35,'front':zref+1.35},
        'upper_link_bearings':{'rear':zref+7.35,'front':zref-4.85},
        'lower_link_bearings':{'rear':zref+4.85,'front':zref-7.35},
    }
    def points(q, swapped, surface):
        result=[]
        for name in names:
            n=name
            if swapped:
                n=('right' if name.startswith('left') else 'left')+name[name.index('_'):]
            p=np.array(geometry['points'][n]['G_mm'],float)
            p[2]=surfaces[surface]['rear' if '_rear_' in n else 'front']
            if n.endswith('moving'):
                p[0]+=length*np.sin(q)
                p[1]+=(1 if n.startswith('left') else -1)*length*(np.cos(q)-1)
            result.append(p)
        return np.array(result)
    def project(x, swapped, surface):
        p=points(x[6],swapped,surface)
        return cv2.projectPoints(p,x[:3],x[3:6],K,D)[0].reshape(-1,2)
    def solve(swapped,surface):
        def evaluate(q):
            model=points(q,swapped,surface)
            ok,rv,tv=cv2.solvePnP(model,uv,K,D,flags=cv2.SOLVEPNP_EPNP)
            if not ok:
                return np.inf,None
            ok,rv,tv=cv2.solvePnP(model,uv,K,D,rv,tv,True,flags=cv2.SOLVEPNP_ITERATIVE)
            x=np.r_[rv.ravel(),tv.ravel(),q]
            xyz=model@cv2.Rodrigues(rv)[0].T+tv.ravel()
            if not ok or np.min(xyz[:,2])<=0:
                return np.inf,None
            return float(np.sum((project(x,swapped,surface)-uv)**2)),x
        grid=np.linspace(-1.3,1.3,53)
        values=[evaluate(q) for q in grid]
        idx=int(np.argmin([v[0] for v in values]))
        a,b=grid[max(0,idx-1)],grid[min(len(grid)-1,idx+1)]
        ratio=(np.sqrt(5)-1)/2
        c,d=b-ratio*(b-a),a+ratio*(b-a)
        fc,fd=evaluate(c),evaluate(d)
        for _ in range(32):
            if fc[0]<fd[0]:
                b,d,fd=d,c,fc;c=b-ratio*(b-a);fc=evaluate(c)
            else:
                a,c,fc=c,d,fd;d=a+ratio*(b-a);fd=evaluate(d)
        value,x=min([values[idx],fc,fd],key=lambda v:v[0])
        jac=[]
        for j in range(7):
            h=1e-6 if j in [0,1,2,6] else 1e-3
            xp=x.copy();xm=x.copy();xp[j]+=h;xm[j]-=h
            jac.append(((project(xp,swapped,surface)-project(xm,swapped,surface))/(2*h)).ravel())
        return SimpleNamespace(x=x,jac=np.array(jac).T,success=np.isfinite(value),
                               message='OpenCV EPNP + ITERATIVE; 53 q samples then bounded golden-section refinement')
    candidates=[]
    fits=[]
    # A small, declared hypothesis set. No iterative reselection of blurry pixels.
    for swapped in [False,True]:
        for surface in surfaces:
            fit=solve(swapped,surface)
            R=cv2.Rodrigues(fit.x[:3])[0]
            T=np.eye(4);T[:3,:3]=R;T[:3,3]=fit.x[3:6]
            model=points(fit.x[6],swapped,surface)
            xyz=model@R.T+fit.x[3:6]
            residual_uv=project(fit.x,swapped,surface)-uv
            zobs=np.array([np.median([x['patch_median_mm'] for x in f['depth_5x5_by_frame'] if x['patch_median_mm'] is not None]) for f in features])
            sv=np.linalg.svd(fit.jac,compute_uv=False)
            c={'id':f'{"image_left_is_G_right" if swapped else "image_left_is_G_left"}__{surface}',
               'status':'rejected_as_measurement_unverified_correspondence_and_large_residual',
               'left_right_swapped':swapped,'surface_hypothesis':surface,
               'T_cam_G_mm':T.tolist(),'q_current_rad':float(fit.x[6]),'q_current_deg':float(np.rad2deg(fit.x[6])),
               'valley_reference_separation_mm':float(2*length*np.cos(fit.x[6])),
               'front_tip_reference_separation_mm':float(geometry['mechanism']['front_tip_separation_constant_mm']+2*length*np.cos(fit.x[6])),
               'reprojection_point_rms_px':float(np.sqrt(np.mean(np.sum(residual_uv**2,axis=1)))),
               'reprojection_max_px':float(np.max(np.linalg.norm(residual_uv,axis=1))),
               'per_feature':[{'image_feature':n,'assumed_cad_name':(('right' if n.startswith('left') else 'left')+n[n.index('_'):]) if swapped else n,
                               'model_G_mm':p.tolist(),'predicted_cam_mm':pc.tolist(),'seed_uv':u.tolist(),
                               'residual_uv_px':e.tolist(),'median_patch_depth_mm':float(z),
                               'depth_minus_model_mm':float(z-pc[2])}
                              for n,p,pc,u,e,z in zip(names,model,xyz,uv,residual_uv,zobs)],
               'depth_minus_model_median_mm':float(np.median(zobs-xyz[:,2])),
               'depth_minus_model_abs_p95_mm':float(np.percentile(abs(zobs-xyz[:,2]),95)),
               'optimizer_success':bool(fit.success),'optimizer_message':fit.message,
               'local_jacobian_rank':int(np.linalg.matrix_rank(fit.jac)),
               'local_jacobian_singular_values_mixed_units':sv.tolist(),
               'jacobian_note':'Local rank assumes exact correspondence and chosen CAD surface; not proof of physical identifiability.'}
            candidates.append(c);fits.append((fit,swapped,surface))
    order=np.argsort([c['reprojection_point_rms_px'] for c in candidates])
    best=candidates[order[0]]
    fit,swapped,surface=fits[order[0]]
    # Local linear sensitivity only; this does not repair correspondence ambiguity.
    pinv=np.linalg.pinv(fit.jac)
    covariance=1.5**2*pinv@pinv.T
    std=np.sqrt(np.diag(covariance))
    sensitivity={'type':'local_linear_response_to_assumed_1.5px_seed_noise_not_accuracy_or_confidence_interval',
                 'translation_std_mm':std[3:6].tolist(),'q_std_deg':float(np.rad2deg(std[6])),
                 'assumptions':'Correct pixel/CAD identities, exact surface section, exact CAD and camera calibration; not established.'}
    # Independent RGB-D geometric diagnostics using patch depth, including bad samples.
    dframes=np.array([[x['patch_median_mm'] for x in f['depth_5x5_by_frame']] for f in features],float).T
    pairs=[]
    for side in ['left','right']:
        for station in ['front','rear']:
            ia=names.index(f'{side}_{station}_fixed');ib=names.index(f'{side}_{station}_moving')
            values=np.linalg.norm(dframes[:,ia,None]*rays[ia]-dframes[:,ib,None]*rays[ib],axis=1)
            pairs.append({'features':[names[ia],names[ib]],'expected_same_section_distance_mm':length,
                          'depth_derived_distance_each_frame_mm':values.tolist(),
                          'valid_frame_count':int(np.isfinite(values).sum()),
                          'median_mm':float(np.nanmedian(values)),'min_max_mm':[float(np.nanmin(values)),float(np.nanmax(values))],
                          'median_minus_CAD_mm':float(np.nanmedian(values)-length)})
    fixed_pairs=[]
    for station in ['front','rear']:
        ia=names.index(f'left_{station}_fixed');ib=names.index(f'right_{station}_fixed')
        expected=21. if station=='front' else 63.
        for bias in [0.,3.115]:
            values=np.linalg.norm((dframes[:,ia,None]+bias)*rays[ia]-(dframes[:,ib,None]+bias)*rays[ib],axis=1)
            fixed_pairs.append({'features':[names[ia],names[ib]],'expected_mm':expected,
                                'hypothetical_additive_depth_correction_mm':bias,
                                'correction_is_validated':False,'median_measured_mm':float(np.nanmedian(values)),
                                'residual_mm':float(np.nanmedian(values)-expected)})
    rgb=np.load(CAM/'frame-000.npz')['rgb']
    pic=Image.fromarray(rgb).crop((470,330,830,580)).resize((1080,750))
    pen=ImageDraw.Draw(pic)
    prediction=project(fit.x,swapped,surface)
    for i,(seed,pred) in enumerate(zip(uv,prediction)):
        s=(seed-np.array([470,330]))*3;p=(pred-np.array([470,330]))*3
        pen.ellipse((s[0]-7,s[1]-7,s[0]+7,s[1]+7),outline='red',width=2)
        pen.line((p[0]-9,p[1],p[0]+9,p[1]),fill='cyan',width=2)
        pen.line((p[0],p[1]-9,p[0],p[1]+9),fill='cyan',width=2)
        pen.line((s[0],s[1],p[0],p[1]),fill='yellow',width=1)
        pen.text((s[0]+8,s[1]+3),str(i),fill='white')
    pen.text((10,715),'UNVERIFIED: red visual seeds; cyan conditional CAD projection',fill='yellow')
    pic.save(OUT/'candidate_overlay.png')
    hashes={}
    for p in [GEO/'geometry.json',GEO/'view_metadata.json',GEO/'work/source_gripper_features.json',CAM/'camera.json',*sorted(CAM.glob('frame-*.npz'))]:
        hashes[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
    capture_hash_ok=all(hashes[str(CAM/f['file'])]==f['sha256'] for f in camera['frames'])
    result={
        'schema':'gripper-registration-candidates/1','status':'blocked_physical_identifiability',
        'accepted_T_cam_G_mm':None,'accepted_q_current_rad':None,'q_home_rad':None,
        'can_pass_stage1_from_this_registration':False,'physical_accuracy_verified':False,
        'hardware_access':False,'network_access':False,
        'coordinate_convention':'p_cam_mm = T_cam_G_mm @ p_G_mm_homogeneous; camera x right, y down, z forward',
        'feedback_ticks_supplied_by_coordinator':[2066,2058,2029,2153,2572,2510],
        'home_gripper_tick':2514,'current_is_home':False,
        'q_definition':geometry['mechanism']['q_definition'],
        'source_hashes':hashes,'capture_frame_hashes_match_manifest':capture_hash_ok,
        'brown_k6_opencv_order':['k1','k2','p1','p2','k3','k4','k5','k6'],
        'distortion_roundtrip_max_px':ray_error,
        'board_depth_bias_context_mm':{'median':-3.115,'abs_p95':4.004,'applied_as_gripper_correction':False,'source':'coordinator report'},
        'candidate_selection':'lowest RGB seed residual among six predeclared correspondence/surface hypotheses; not physical acceptance',
        'best_conditional_candidate_id':best['id'],
        'candidates':[candidates[i] for i in order],
        'conditional_seed_sensitivity':sensitivity,'independent_depth_link_checks':pairs,
        'independent_fixed_span_checks':fixed_pairs,
        'blocked_reasons':[
            'All six hypotheses have RGB RMS above 7 px and depth abs P95 above 80 mm; none supports a usable measured transform.',
            'Visual seeds and CAD identities are not independently confirmed; two central fixed circles are partly occluded.',
            'Bearing and screw visible surface sections differ from named CAD mid-plane; surface identity is unverified.',
            'Depth support contains foreground/background and surface mixing; static repetition does not eliminate systematic bias.',
            'Bilateral mirror correspondence and surface hypotheses must be resolved by a signed/asymmetric body feature.',
            'Current tick 2510 is not original HOME tick 2514, and no tick-to-q mapping or measured q_home exists.'
        ],
        'minimum_observations_needed':[
            'An unobstructed view of at least three non-collinear body-fixed CAD-identifiable axis/plane features, including a feature fixing G side and surface normal.',
            'A visible fixed-to-moving pivot pair on each side with known bearing/shaft section (43.2 mm links); verify 21 mm components, not a fictitious 21 mm diagonal.',
            'Depth support from actual identified broad gripper surfaces, excluding hole/background pixels; quantify local depth bias or use independently constrained RGB geometry.',
            'A measurement at original HOME for q_home remains separate from this current-pose registration.'
        ]
    }
    dump('registration_result.json',result)
    print(json.dumps({'best_id':best['id'],'T_cam_G_mm':best['T_cam_G_mm'],'q_deg':best['q_current_deg'],
                      'rms_px':best['reprojection_point_rms_px'],'depth_abs_p95_mm':best['depth_minus_model_abs_p95_mm'],
                      'all_candidates':[(c['id'],round(c['reprojection_point_rms_px'],3),round(c['q_current_deg'],3)) for c in result['candidates']],
                      'depth_pairs':[(p['features'],p['median_mm']) for p in pairs]}))

if __name__=='__main__':
    main()
