"""Offline ordering/review only. Emits IDs and risk metrics, no motion packets."""
import argparse
import csv
import hashlib
import json
import math
from itertools import permutations
from pathlib import Path

import numpy as np

from layout_study import (ROOT, image_check, occlusion, load_cad_tool_model,
                          default_config, CadTcpModel)

CONTRACT = {
    "status": "design_assumption_not_calibration",
    "translation_unit": "mm", "geometric_joint_unit": "deg",
    "transform_direction": "p_A = T_A_B @ p_B; column vectors; right handed",
    "T_G_tag": "Tag to G_body", "T_B_cam": "Cam optical to B_shoulder_height",
    "T_cam_tag": "Tag to Cam optical",
    "T_G_TCP": "fixed TCP to G_body; translation mm, identity rotation",
    "Cam": "optical origin; +X right, +Y down, +Z forward",
    "Tag": "printed 175x125 mm top-left outer corner; +X along 175, +Y along 125; printed face -Z",
    "G": "rigid gripper body, not moving fingers or virtual_wrist",
    "B": "shoulder-height base axis; +X CAD forward, +Y left, +Z up",
    "joint_order": ["base", "shoulder", "elbow", "wrist"],
    "q_reference": "right-handed geometric increments relative to saved STEP",
    "wrist_convention": "nominal q_wrist=(n15-2560)*360/4096 deg; subtract phase45 once upstream; do not subtract again",
    "simulation_warning": "CAD internal tick mapping is simulation only; no tick or command output",
    "handeye_adaptation": "divide transform translation by1000 exactly once; keep rotation unchanged",
    "T_base_cam_calibrated": None,
}


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def route_score(order, q):
    if len(order) < 2:
        return (0., 0., 0.)
    delta = np.abs(np.diff(np.array([q[x] for x in order]), axis=0))
    return (float(delta.max()), float(np.max(delta, axis=1).sum()), float(delta.sum()))


def optimize(fit, held, q):
    """Deterministic minimax heuristic. Fixed role blocks, no global-optimum claim."""
    best = list(fit)+list(held)
    best_score = route_score(best, q)
    for first in fit:
        route, unused = [first], set(fit)-{first}
        while unused:
            nxt = min(unused, key=lambda x: (float(np.max(np.abs(q[x]-q[route[-1]]))), x))
            route.append(nxt)
            unused.remove(nxt)
        for oriented in (route, route[::-1]):
            for tail in permutations(held):
                candidate = oriented+list(tail)
                score = route_score(candidate, q)
                if (score, candidate) < (best_score, best):
                    best, best_score = candidate, score
    improved = True
    while improved:
        improved = False
        for lo, hi in ((0, len(fit)), (len(fit), len(best))):
            for i in range(lo, hi-1):
                for j in range(i+1, hi):
                    candidate = best[:i]+best[i:j+1][::-1]+best[j+1:]
                    score = route_score(candidate, q)
                    if (score, candidate) < (best_score, best):
                        best, best_score, improved = candidate, score, True
    return best


def parse_source(path):
    source = json.loads(path.read_text(encoding="utf8"))
    if source.get("status") != "planning_assumptions_only" or source.get("T_base_cam_calibrated") is not None:
        raise ValueError("Expected frozen R3 planning assumptions with no official extrinsic")
    layout = next(l for l in source["layouts"] if l["name"] == "preferred")
    rows = layout["rows"]
    roles = {role: [r["id"] for r in rows if r["role"] == role]
             for role in ("拟合", "留出", "备拟合", "备留出")}
    if [len(roles[k]) for k in roles] != [15, 5, 4, 2] or len({r["id"] for r in rows}) != 26:
        raise ValueError("Expected fixed 15/5/4/2 split")
    q = {}
    for row in rows:
        a = row["adjustment"]
        if a["status"] != "pass" or a["corrected_exact_ik"]["status"] != "pass":
            raise ValueError("R3 replacement was not approved by its offline checks")
        value = np.asarray(a["q_deg"], float)
        if value.shape != (4,) or not np.isfinite(value).all():
            raise ValueError("Invalid geometric q")
        q[row["id"]] = value
    return source, layout, roles, q


class Reviewer:
    def __init__(self, layout, q, K, D, step_deg):
        if not np.isfinite(step_deg) or step_deg <= 0:
            raise ValueError("Positive screening step required")
        self.layout, self.q, self.K, self.D, self.step = layout, q, K, D, step_deg
        self.model, self.cad = load_cad_tool_model(default_config()), CadTcpModel.load()
        self.camera = np.array(layout["T_B_cam"])
        self.camera_inv = np.linalg.inv(self.camera)
        self.mount = np.array(layout["T_G_tag"])
        self.cache = {}

    def edge(self, left, right):
        key = tuple(sorted((left, right)))
        if key not in self.cache:
            self.cache[key] = self._edge(*key)
        result = dict(self.cache[key], start=left, end=right)
        if left != key[0]:
            if result["worst_occlusion_fraction"] is not None:
                result["worst_occlusion_fraction"] = 1-result["worst_occlusion_fraction"]
            result["sample_errors"] = [dict(x, fraction=1-x["fraction"]) for x in result["sample_errors"]]
        return result

    def _edge(self, left, right):
        a, b = self.q[left], self.q[right]
        delta = np.abs(b-a)
        steps = max(1, int(math.ceil(float(delta.max())/self.step)))
        reason = None
        try:
            # Reuse the existing pure nominal model's continuous joint-segment check.
            # Simulated ticks stay internal; no targets or transport are constructed.
            ta = self.model.geometric_to_simulated_ticks(a.tolist())
            tb = self.model.geometric_to_simulated_ticks(b.tolist())
            _, branch = self.model._check_path_pose(ta)
            self.model._check_segment(ta, tb, branch)
        except ValueError as exc:
            reason = str(exc)
        minima = dict(margin_px=math.inf, spacing_px=math.inf, tcp_z_mm=math.inf)
        image_failures = 0
        blocked = {str(r): 0 for r in (15, 25, 35)}
        worst_occlusion_t = None
        sample_errors = []
        for k in range(steps+1):
            t = k/steps
            q = (1-t)*a+t*b
            try:
                state = self.model.forward_geometric(q.tolist())
                G = np.asarray(state["T_base_ee"])
                B_M = G @ self.mount
                image = image_check(self.camera_inv @ B_M, self.K, self.D)
                image_failures += image["status"] != "pass"
                minima["margin_px"] = min(minima["margin_px"], image.get("margin_px", -math.inf))
                minima["spacing_px"] = min(minima["spacing_px"], image.get("min_corner_spacing_px", 0.))
                minima["tcp_z_mm"] = min(minima["tcp_z_mm"], state["position_mm"][2])
                occ = occlusion(q.tolist(), G, B_M, self.camera, self.cad)
                for radius in blocked:
                    count = occ[radius]["count"]
                    if count > blocked[radius]:
                        blocked[radius] = count
                        worst_occlusion_t = t
            except ValueError as exc:
                sample_errors.append(dict(fraction=t, reason=str(exc)))
        return dict(delta_by_joint_deg=delta.tolist(), max_delta_deg=float(delta.max()),
                    angular_L1_deg=float(delta.sum()), certificate="pass" if reason is None else "flag",
                    certificate_reason=reason, samples=steps+1, screening_step_deg=self.step,
                    image_fail_samples=image_failures, minimums={k: v if np.isfinite(v) else None for k, v in minima.items()},
                    max_blocked_corners=blocked, worst_occlusion_fraction=worst_occlusion_t,
                    sample_errors=sample_errors,
                    actual_joint_limits="unknown", actual_occlusion="unknown",
                    actual_collision="unknown", timed_trajectory="not_defined")

    def route(self, order):
        edges = [self.edge(a, b) for a, b in zip(order, order[1:])]
        return dict(order=order, score=route_score(order, self.q), edges=edges,
                    max_delta_by_joint_deg=np.max([e["delta_by_joint_deg"] for e in edges], axis=0).tolist(),
                    certificate_flags=[e["start"]+"->"+e["end"] for e in edges if e["certificate"] != "pass"],
                    image_flag_edges=[e["start"]+"->"+e["end"] for e in edges if e["image_fail_samples"]],
                    proxy_occlusion_edges=[e["start"]+"->"+e["end"] for e in edges
                                           if e["max_blocked_corners"]["35"] > 0],
                    large_change_edges=[e["start"]+"->"+e["end"] for e in edges if e["max_delta_deg"] > 20])


def alternatives(order, roles, q, reviewer):
    values = []
    for i, failed in enumerate(order):
        role = "拟合" if failed in roles["拟合"] else "留出"
        pool = roles["备拟合" if role == "拟合" else "备留出"]
        prev = order[i-1] if i else None
        nxt = order[i+1] if i+1 < len(order) else None
        def cost(spare):
            local = [x for x in (prev, spare, nxt) if x is not None]
            return route_score(local, q), spare
        ranked = sorted(pool, key=cost)
        choice = ranked[0]
        entry = reviewer.edge(prev, choice) if prev else None
        exit_edge = reviewer.edge(choice, nxt) if nxt else None
        values.append(dict(failed_id=failed, role=role, priority_pool=ranked,
                           preferred=choice, entering=entry, leaving=exit_edge,
                           reuse_spare_twice_allowed=False,
                           source_endpoint_conflict=False))
    return values


def run(source_path, camera_path, step_deg=.5):
    source, layout, roles, q = parse_source(source_path)
    camera = json.loads(camera_path.read_text(encoding="utf8"))
    intr, dist = camera["color"]["intrinsics"], camera["color"]["distortion"]
    K = np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1]])
    D = np.array([dist[k] for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")])
    profile = ROOT/"outputs/angle_control_20261211/config/tcp_cad_fixed.json"
    if checksum(profile) != source["cad_sha256"] or checksum(camera_path) != source["camera_sha256"]:
        raise ValueError("Frozen CAD/camera profile mismatch: all segments require re-review")
    before = roles["拟合"]+roles["留出"]
    after = optimize(roles["拟合"], roles["留出"], q)
    reviewer = Reviewer(layout, q, K, D, step_deg)
    prior, sorted_route = reviewer.route(before), reviewer.route(after)
    substitutes = alternatives(after, roles, q, reviewer)
    return dict(schema="c-acquisition-review/1", status="offline_review_not_motion_plan",
                source_commit="6afd150", source_sha256=checksum(source_path),
                source_file=source_path.name,
                cad_sha256=source["cad_sha256"], camera_sha256=source["camera_sha256"],
                model_sources_sha256={name: checksum(ROOT/"outputs/angle_control_20261211/app"/name)
                                      for name in ("cad_tool.py", "cad_tcp.py", "tool_frame.py", "model.py")},
                tcp_floor_z_mm=reviewer.model.floor,
                contract=CONTRACT, roles=roles, before=prior, after=sorted_route,
                substitutes=substitutes, unique_edges_checked=len(reviewer.cache),
                initialization="unknown current pose; entry to first and final departure not reviewed",
                source_conflicts=[], b_review="message653 static transforms/IK consistent; no new IK solve here",
                ordering_method="deterministic nearest-neighbour starts + heldout permutations + role-local 2opt; lexicographic max-joint-step, sum-Linf, sum-L1",
                caveat="joint-linear samples/certificate are hypotheses; real controller timing/asynchrony and collision unknown",
                device_access=False, command_payloads_generated=False)


def write(result, path):
    with path.open("x", encoding="utf8", newline="\n") as out:
        json.dump(result, out, indent=2, allow_nan=False)
    with path.with_suffix(".csv").open("x", encoding="utf8", newline="") as out:
        fields = ["block", "position", "id", "source_proposal", "previous_id",
                  "max_joint_change_deg", "nominal_certificate", "b_conflict_ids", "sampled_image", "proxy_occlusion",
                  "actual_clearance", "capture_accepted"]
        writer = csv.DictWriter(out, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for i, node in enumerate(result["after"]["order"]):
            edge = result["after"]["edges"][i-1] if i else None
            conflicts = set(edge.get("b_conflict_ids", [])) if edge else set()
            if node in result.get("source_conflicts", []):
                conflicts.add(node)
            writer.writerow(dict(block="fit" if node in result["roles"]["拟合"] else "holdout",
                                 position=i+1, id=node, source_proposal="preferred-r3-"+node,
                                 previous_id=result["after"]["order"][i-1] if i else "UNKNOWN_ENTRY",
                                 max_joint_change_deg=edge["max_delta_deg"] if edge else "",
                                 nominal_certificate="B_CONFLICT" if conflicts else edge["certificate"] if edge else "unknown",
                                 b_conflict_ids=",".join(sorted(conflicts)),
                                 sampled_image="pass" if edge and not edge["image_fail_samples"] else "unknown",
                                 proxy_occlusion="clear_in_proxy" if edge and edge["max_blocked_corners"]["35"] == 0 else "unknown",
                                 actual_clearance="unknown", capture_accepted=""))
        for role in ("备拟合", "备留出"):
            for node in result["roles"][role]:
                writer.writerow(dict(block="spare_fit" if role == "备拟合" else "spare_holdout",
                                     id=node, source_proposal="preferred-r3-"+node,
                                     actual_clearance="unknown", capture_accepted=""))


def apply_b_conflicts(result, ids):
    """Record affected segments without silently reordering or removing endpoints."""
    known = set(x for group in result["roles"].values() for x in group)
    conflicts = set(ids)
    if not conflicts <= known:
        raise ValueError("B conflict IDs must belong to the frozen 26")
    result["source_conflicts"] = sorted(conflicts)
    affected = []
    for block in ("before", "after"):
        for edge in result[block]["edges"]:
            hit = sorted({edge["start"], edge["end"]} & conflicts)
            if hit:
                edge["b_conflict_ids"] = hit
                affected.append(dict(scope=block, start=edge["start"], end=edge["end"], ids=hit))
    for sub in result["substitutes"]:
        sub["b_conflict_pool"] = sorted(set(sub["priority_pool"]) & conflicts)
        for edge in (sub["entering"], sub["leaving"]):
            if edge:
                hit = sorted({edge["start"], edge["end"]} & conflicts)
                if hit:
                    edge["b_conflict_ids"] = hit
                    affected.append(dict(scope="substitute_"+sub["failed_id"],
                                         start=edge["start"], end=edge["end"], ids=hit))
    result["b_conflict_affected_segments"] = affected
    if conflicts:
        result["status"] = "offline_review_requires_B_conflict_resolution"
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--camera", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--step-deg", type=float, default=.5)
    parser.add_argument("--b-conflict-id", action="append", default=[])
    args = parser.parse_args()
    result = run(args.source, args.camera, args.step_deg)
    if args.b_conflict_id:
        apply_b_conflicts(result, args.b_conflict_id)
    write(result, args.output)
