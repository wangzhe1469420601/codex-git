"""Metric board-pose estimation from saved RGB-D; no hardware access."""
from pathlib import Path
import hashlib
import json
import sys
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parent
SOURCE=Path('D:/codex/机械臂/eye_to_hand_20261211')
sys.path.insert(0,str(SOURCE))
from handeye.board import detect, camera_matrix, distortion_vector


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rms(values):
    return float(np.sqrt(np.mean(np.asarray(values)**2)))


def main():
    capture=ROOT/'camera-002'
    metadata=json.loads((capture/'camera.json').read_text('utf-8'))
    config=json.loads((SOURCE/'config/board.json').read_text('utf-8'))
    assert config['physical_dimensions_confirmed'] is True
    assert metadata['status']=='stream_verified' and metadata['robot_io'] is False
    k=camera_matrix(metadata['color']['intrinsics'])
    d=distortion_vector(metadata['color']['distortion'])
    results=[]
    previous=np.array(metadata['discarded_camera_timestamps_us'],dtype=np.int64)
    for index,record in enumerate(metadata['frames']):
        path=capture/record['file']
        assert sha(path)==record['sha256']
        stamps=np.array(record['camera_timestamps_us'],dtype=np.int64)
        assert np.all(stamps>previous), 'Accepted timestamps must be strictly increasing'
        assert abs(int(stamps[0])-int(stamps[1]))<=20000, 'RGB-depth skew exceeds 20 ms'
        previous=stamps
        arrays=np.load(path)
        rgb,depth=arrays['rgb'],arrays['depth_raw']*metadata['depth_scale_m_per_raw_unit']
        item=detect(rgb,config,metadata['color']['intrinsics'],metadata['color']['distortion'])
        transform=np.array(item['T_cam_target'])
        obj=np.array(item['object_points_m'],dtype=np.float64)
        pixels=np.array(item['image_points_px'],dtype=np.float64)
        projected=obj@transform[:3,:3].T+transform[:3,3]
        depth_rows=[]
        for uv,predicted in zip(pixels,projected):
            x,y=np.rint(uv).astype(int)
            patch=depth[max(0,y-2):y+3,max(0,x-2):x+3]
            valid=patch[(patch>0)&np.isfinite(patch)]
            if len(valid)<20:continue
            z=float(np.median(valid))
            ray=cv2.undistortPoints(uv.reshape(1,1,2),k,d).reshape(2)
            xyz=np.array([*ray,1.])*z
            board_xyz=transform[:3,:3].T@(xyz-transform[:3,3])
            depth_rows.append({'pixel':uv.tolist(),'depth_mm':z*1000,
                'predicted_z_mm':float(predicted[2]*1000),'z_ratio':z/float(predicted[2]),
                'board_plane_residual_mm':float(board_xyz[2]*1000)})
        # Spatially interleaved corners are held out from each PnP fit.
        heldout=[]
        for parity in (0,1):
            train=np.arange(len(obj))%2==parity
            ok,rv,tv=cv2.solvePnP(obj[train],pixels[train],k,d,flags=cv2.SOLVEPNP_ITERATIVE)
            assert ok
            pred=cv2.projectPoints(obj[~train],rv,tv,k,d)[0].reshape(-1,2)
            heldout.extend(np.linalg.norm(pred-pixels[~train],axis=1).tolist())
        item.update(frame=index,frame_sha256=record['sha256'],depth_checks=depth_rows,
                    heldout_corner_rms_px=rms(heldout),rgb_depth_skew_us=record['rgb_depth_skew_us'])
        results.append(item)
    translations=np.array([np.array(r['T_cam_target'])[:3,3] for r in results])*1000
    mean=translations.mean(axis=0)
    r0=np.array(results[0]['T_cam_target'])[:3,:3]
    angles=[float(np.linalg.norm(cv2.Rodrigues(r0.T@np.array(r['T_cam_target'])[:3,:3])[0])*180/np.pi) for r in results]
    planes=[row['board_plane_residual_mm'] for r in results for row in r['depth_checks']]
    ratios=[row['z_ratio'] for r in results for row in r['depth_checks']]
    report={'schema':'tcp-board-metric/1','device_access':False,'evidence_kind':'physical',
        'board_dimensions_source':'User confirmed exact board dimensions; existing board.json',
        'board_config':config,'board_config_sha256':sha(SOURCE/'config/board.json'),
        'detector_source_sha256':sha(SOURCE/'handeye/board.py'),
        'camera_manifest_sha256':sha(capture/'camera.json'),
        'frame_count':len(results),'accepted_timestamps_strictly_increasing':True,
        'startup_sdk_timestamp_warning':'Occurred during warmup; accepted-frame monotonicity/skew checked independently',
        'corner_counts':[r['corner_count'] for r in results],
        'reprojection_rms_px_range':[min(r['reprojection_error_px'] for r in results),max(r['reprojection_error_px'] for r in results)],
        'heldout_corner_rms_px_range':[min(r['heldout_corner_rms_px'] for r in results),max(r['heldout_corner_rms_px'] for r in results)],
        'board_origin_cam_mean_mm':mean.tolist(),'board_origin_cam_std_mm':translations.std(axis=0,ddof=1).tolist(),
        'max_origin_deviation_from_mean_mm':float(np.linalg.norm(translations-mean,axis=1).max()),
        'max_rotation_difference_from_first_deg':max(angles),
        'depth_to_pnp_z_ratio_median':float(np.median(ratios)),
        'depth_board_plane_residual_median_mm':float(np.median(planes)),
        'depth_board_plane_residual_abs_p95_mm':float(np.percentile(np.abs(planes),95)),
        'T_cam_target_reference':results[-1]['T_cam_target'],
        'translation_units':'m','T_cam_G':None,'T_Wr_TCP':None,'tcp_calibrated':False,
        'limitation':'Board pose alone does not determine the unknown wrist or tool mounting transform.',
        'frames':results}
    assert max(r['reprojection_error_px'] for r in results)<1
    assert max(r['heldout_corner_rms_px'] for r in results)<1
    (ROOT/'board-metric-002.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n','utf-8',newline='\n')
    image=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
    for uv in pixels:
        cv2.circle(image,tuple(np.rint(uv).astype(int)),4,(0,220,0),1)
    rv=cv2.Rodrigues(np.array(results[-1]['T_cam_target'])[:3,:3])[0]
    tv=np.array(results[-1]['T_cam_target'])[:3,3]
    cv2.drawFrameAxes(image,k,d,rv,tv,.04,2)
    cv2.putText(image,'25 mm squares / 18 mm markers / 175 x 125 mm',(25,690),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,220,0),2)
    cv2.imencode('.png',image)[1].tofile(str(capture/'board-metric-preview.png'))
    print(json.dumps({key:value for key,value in report.items() if key not in ('frames','board_config')},ensure_ascii=True,indent=2))


if __name__=='__main__':main()
