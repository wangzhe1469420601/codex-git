"""Manual scene annotations plus saved-depth probes; no device or pose solver."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

# Half-open boxes and visible-surface probes chosen on the saved 1280x720 RGB.
REGIONS = [
    ("T1", "wood_table_patch", [910,620,1000,675], [945,650], "visible_surface"),
    ("T2", "cutting_mat", [330,640,815,720], [650,690], "visible_surface"),
    ("O1", "scissors", [340,548,488,638], [448,581], "visible_object_depth_mixed"),
    ("O2", "screwdriver", [475,550,605,648], [545,575], "visible_object"),
    ("O3", "cable_loop", [735,603,880,679], [804,615], "thin_object_depth_untrusted"),
    ("O4", "propped_rectangle", [982,540,1088,644], [1030,588], "identity_candidate"),
    ("O5", "left_box", [0,538,195,609], [100,575], "visible_object"),
    ("O6", "light_flat_base", [1080,525,1280,639], [1170,595], "identity_candidate_not_bottle_tray"),
    ("B1", "partial_white_cap", [1230,610,1280,674], [1263,649], "partial_container_candidate"),
    ("B2", "partial_transparent_body", [1177,675,1280,720], [1235,700], "transparent_depth_untrusted"),
    ("M0", "unmounted_board_fragment", [0,600,350,720], [180,658], "unmounted_not_world_reference"),
    ("R1", "robot_visible_region", [528,190,825,596], [660,321], "self_occluded_not_swept_volume"),
    ("O7", "slender_metal_tools", [832,653,937,720], [884,696], "thin_object_depth_untrusted"),
    ("O8", "light_bag_or_box", [1030,479,1144,567], [1053,518], "identity_candidate_depth_untrusted"),
    ("BG1", "left_chair", [30,80,500,560], [260,350], "background_not_registered_obstacle"),
]


def probe(depth, uv, K, D, scale):
    u,v = [int(np.floor(x+.5)) for x in uv]
    if not (2 <= u < depth.shape[1]-2 and 2 <= v < depth.shape[0]-2):
        return dict(valid_fraction=0., xyz_m=None, z_m=None, spread_mm=None)
    patch = depth[v-2:v+3,u-2:u+3]
    good = patch[(patch>0)&(patch<65535)]
    fraction = len(good)/25
    if fraction < .5:
        return dict(valid_fraction=fraction, xyz_m=None, z_m=None, spread_mm=None)
    z = float(np.median(good)*scale)
    xy = cv2.undistortPoints(np.array([[[u,v]]],float),K,D).ravel()
    return dict(valid_fraction=fraction, xyz_m=(z*np.r_[xy,1.]).tolist(), z_m=z,
                spread_mm=float((np.percentile(good,95)-np.percentile(good,5))*scale*1000))


def summarize(probes):
    valid = [p for p in probes if p["xyz_m"] is not None]
    result = dict(supported_frames=len(valid), probe_valid_fraction_min=float(min(p["valid_fraction"] for p in probes)),
                  xyz_m_median=None, z_p05_p95_m=None, patch_spread_mm_median=None)
    if valid:
        result.update(xyz_m_median=np.median([p["xyz_m"] for p in valid],axis=0).tolist(),
                      z_p05_p95_m=np.percentile([p["z_m"] for p in valid],[5,95]).tolist(),
                      patch_spread_mm_median=float(np.median([p["spread_mm"] for p in valid])))
    return result


def run(root, output):
    output.mkdir(parents=True,exist_ok=False)
    cam = json.loads((root/"camera.json").read_text(encoding="utf8"))
    intr, dist = cam["color"]["intrinsics"], cam["color"]["distortion"]
    K = np.array([[intr["fx"],0,intr["cx"]],[0,intr["fy"],intr["cy"]],[0,0,1]])
    D = np.array([dist[k] for k in ("k1","k2","p1","p2","k3","k4","k5","k6")])
    scale = cam["depth_scale_m_per_raw_unit"]
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    probes = {r[0]:[] for r in REGIONS}
    roi_valid = {r[0]:[] for r in REGIONS}
    markers = {}
    frame_rows = []
    previews = []
    marker_last = []
    for i, frame in enumerate(cam["frames"]):
        path = root/frame["file"]
        if hashlib.sha256(path.read_bytes()).hexdigest() != frame["sha256"]:
            raise ValueError("Source hash mismatch")
        with np.load(path) as data:
            rgb, depth = data["rgb"], data["depth_raw"]
            for rid, label, box, uv, grade in REGIONS:
                p = probe(depth,uv,K,D,scale)
                probes[rid].append(p)
                x0,y0,x1,y1 = box
                roi = depth[y0:y1,x0:x1]
                roi_valid[rid].append(float(((roi>0)&(roi<65535)).mean()))
                frame_rows.append(dict(frame=i,id=rid,pixel_u=uv[0],pixel_v=uv[1],
                                       valid_fraction=p["valid_fraction"], xyz_m=p["xyz_m"], spread_mm=p["spread_mm"]))
            corners, ids, _ = detector.detectMarkers(cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY))
            current = []
            if ids is not None:
                for polygon, mid in zip(corners,ids.ravel()):
                    uv = polygon.reshape(4,2).mean(axis=0)
                    record = dict(frame=i,pixel=uv.tolist(), probe=probe(depth,uv,K,D,scale))
                    markers.setdefault(int(mid),[]).append(record)
                    current.append((int(mid),polygon.reshape(4,2)))
            if i in (0,14,29):
                tile = cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                cv2.putText(tile,"saved frame "+str(i),(20,30),cv2.FONT_HERSHEY_SIMPLEX,1,(0,0,255),2)
                previews.append(cv2.resize(tile,(640,360)))
            if i == len(cam["frames"])-1:
                last = cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                marker_last = current
    inventory = []
    for rid,label,box,uv,grade in REGIONS:
        stats = summarize(probes[rid])
        inventory.append(dict(id=rid,label=label,bbox_xyxy_px=box,probe_pixel_px=uv,
                              interpretation=grade,**stats,
                              roi_valid_fraction_minmax=[min(roi_valid[rid]),max(roi_valid[rid])],
                              object_center_verified=False, base_coordinates=None))
    marker_report = []
    for mid, records in sorted(markers.items()):
        median_uv = np.median([r["pixel"] for r in records],axis=0)
        frames = len(set(r["frame"] for r in records))
        inside = 0 <= median_uv[0] < 350 and 600 <= median_uv[1] < 720 and 0 <= mid <= 16
        grade = ("repeatable_unmounted_image_feature" if frames >= 27 else "intermittent_not_ready") if inside else "reject_outside_known_board_or_id"
        marker_report.append(dict(dictionary="DICT_4X4_50",id=mid,
                                  detections=len(records),frame_count=frames,
                                  detected_frame_indices=sorted(set(r["frame"] for r in records)),
                                  pixel_median=median_uv.tolist(), interpretation=grade,
                                  **summarize([r["probe"] for r in records]),
                                  fixed_world_anchor=False, pose_not_solved=True))
    for index,(rid, label, box, uv, grade) in enumerate(REGIONS):
        color = ((37*index+30)%200,(73*index+60)%200,220)
        x0,y0,x1,y1 = box
        cv2.rectangle(last,(x0,y0),(x1-1,y1-1),color,2)
        cv2.circle(last,tuple(uv),4,color,-1)
        cv2.putText(last,rid,(x0+3,max(y0+17,18)),cv2.FONT_HERSHEY_SIMPLEX,.55,color,2)
    for mid, polygon in marker_last:
        cv2.polylines(last,[polygon.astype(np.int32)],True,(0,255,255),1)
    cv2.imwrite(str(output/"annotated-local.png"),last)
    cv2.imwrite(str(output/"frames-000-014-029-local.png"),np.hstack(previews))
    # Local crops permit checking that each numeric probe actually lies on its label.
    crops = []
    plain = cv2.imread(str(root/"rgb.png"))
    for rid,label,box,uv,grade in REGIONS:
        u,v = uv
        crop = cv2.resize(plain[v-12:v+13,u-12:u+13],(150,150),interpolation=cv2.INTER_NEAREST)
        cv2.drawMarker(crop,(75,75),(0,0,255),cv2.MARKER_CROSS,18,1)
        cv2.putText(crop,rid,(5,20),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,255),1)
        crops.append(crop)
    cv2.imwrite(str(output/"probe-crops-local.png"),np.vstack([np.hstack(crops[i:i+5]) for i in range(0,15,5)]))
    result = dict(source_capture="840/capture-827-01", camera_serial=cam["serial"], source_frames=30,
                  camera_metadata_sha256=hashlib.sha256((root/"camera.json").read_bytes()).hexdigest(),
                  frame_hashes_verified=30, image_units="px; u right,v down; bbox half-open",
                  camera_units="m; optical origin; +X right,+Y down,+Z forward",
                  point_definition="median of valid 5x5 optical Z, undistorted rounded centre ray; not object centroid",
                  robot_io=False, device_access=False, T_Bbase_W=None, T_base_cam=None,
                  collision_clearance_verified=False, items=inventory, markers=marker_report)
    with (output/"inventory.json").open("x",encoding="utf8",newline="\n") as out:
        json.dump(result,out,indent=2,allow_nan=False)
    with (output/"inventory.csv").open("x",encoding="utf8",newline="") as out:
        fields=["id","label","bbox_xyxy_px","probe_pixel_px","interpretation","supported_frames",
                "xyz_m_median","z_p05_p95_m","probe_valid_fraction_min","patch_spread_mm_median"]
        writer=csv.DictWriter(out,fieldnames=fields,lineterminator="\n",extrasaction="ignore")
        writer.writeheader()
        writer.writerows(inventory)
    with (output/"probes-per-frame.csv").open("x",encoding="utf8",newline="") as out:
        writer=csv.DictWriter(out,fieldnames=list(frame_rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(frame_rows)
    return result


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    result=run(args.root,args.output)
    print(json.dumps(dict(items=len(result["items"]),marker_candidates=len(result["markers"])),ensure_ascii=False))
