"""Independent degree/mm kinematics and Cartesian route planner; no device I/O."""
from dataclasses import dataclass
import math

AXES = ("base", "shoulder", "elbow", "wrist", "gripper")
LABELS = ("底盘", "肩部", "肘部", "腕部", "夹爪")
IDS = (11, 12, 13, 14, 15, 1)
LEADERS = (11, 12, 14, 15, 1)
TICK_DEG = 360 / 4096
MANUAL_PROFILE = "roarm-gripper-a-factory-v1"
ANGLE_CONVENTION = "roarm-existing-gripper-a-factory-v1"
RANGE_FIRMWARE = 'roarm-servo-console-0.3.13'
ENVELOPE_FIRMWARE = 'roarm-servo-console-0.3.14'
SUPPLY_FIRMWARE = 'roarm-servo-console-0.3.15'
POSE_FIRMWARE = 'roarm-servo-console-0.3.16'
ENVELOPE_FIRMWARES = {ENVELOPE_FIRMWARE, SUPPLY_FIRMWARE, POSE_FIRMWARE}
RANGE_FIRMWARES = {RANGE_FIRMWARE, *ENVELOPE_FIRMWARES}
JOINT_LIMITS_PROFILE = 'roarm-observed-20261129-v1'
LEGACY_MANUAL_BOUNDS = {11: (0,4095), 12: (1024,3072), 13: (1024,3072),
                        14: (1024,3071), 15: (700,3396), 1: (2047,3150)}
MANUAL_BOUNDS = {11: (0,4095), 12: (949,3071), 13: (1023,3151),
                 14: (512,3097), 15: (700,3396), 1: (2047,3150)}

def bounds_for_firmware(firmware):
    return MANUAL_BOUNDS if firmware in (*RANGE_FIRMWARES, 'simulation') else LEGACY_MANUAL_BOUNDS

ANGLE_LIMITS = ((180-4095*TICK_DEG, 180), (949*TICK_DEG-180, 3071*TICK_DEG-180),
                (512*TICK_DEG-90, 3097*TICK_DEG-90),
                (0, 4095*TICK_DEG), (2047*TICK_DEG-90, 3150*TICK_DEG-90))

def finite(value, label="value"):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number")
    return float(value)

def point3(value):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError("Each point requires X, Y, Z in millimetres")
    return tuple(finite(v, "coordinate") for v in value)

def to_ticks(axis, degrees, firmware='simulation'):
    degrees = finite(degrees, "joint angle")
    if type(axis) is not int or not 0 <= axis < 5:
        raise ValueError("Unknown joint")
    low, high = ANGLE_LIMITS[axis]
    if axis in (1, 2):
        bounds = bounds_for_firmware(firmware)[LEADERS[axis]]
        low, high = (from_ticks(axis, value) for value in bounds)
    if not low <= degrees <= high:
        raise ValueError(f"{AXES[axis]} exceeds its joint limits")
    value = 180-degrees if axis == 0 else degrees+180 if axis == 1 else degrees+90 if axis in (2,4) else degrees
    ticks = round(value / TICK_DEG)
    if not 0 <= ticks <= 4095:
        raise ValueError("Joint target is outside the encoder range")
    return ticks

def from_ticks(axis, ticks):
    if type(ticks) is not int or not 0 <= ticks <= 4095:
        raise ValueError("Invalid encoder position")
    angle = ticks * TICK_DEG
    return 180-angle if axis == 0 else angle-180 if axis == 1 else angle-90 if axis in (2,4) else angle

def validate_angles(angles):
    if len(angles) != 5:
        raise ValueError("Five joint angles are required")
    return tuple(from_ticks(i, to_ticks(i, v)) for i, v in enumerate(angles))

@dataclass(frozen=True)
class Geometry:
    upper_a: float
    upper_b: float
    forearm_a: float
    forearm_b: float
    tool_a: float
    tool_b: float
    floor_z: float = 0

    @classmethod
    def from_profile(cls, profile):
        keys = ("upper_a_mm", "upper_b_mm", "forearm_a_mm", "forearm_b_mm", "tool_a_mm", "tool_b_mm")
        if any(profile.get(k) is None for k in keys):
            raise ValueError("Installed tool dimensions are unknown; XYZ execution is unavailable")
        values = [finite(profile[k], k) for k in keys]
        if not (10 <= values[0] <= 500 and 10 <= values[2] <= 500 and 1 <= values[4] <= 300):
            raise ValueError("Link lengths are outside the supported range")
        if any(abs(values[i]) > 200 for i in (1, 3, 5)):
            raise ValueError("Link offsets are outside the supported range")
        floor = finite(profile.get("floor_z_mm", 0), "floor height")
        if not -100 <= floor <= 100:
            raise ValueError("Floor height is outside the supported range")
        return cls(*values, floor)

    def chain(self, angles):
        yaw, shoulder, elbow, wrist = map(math.radians, angles[:4])
        pitch = shoulder+elbow+wrist-math.pi/2
        r1 = self.upper_a*math.sin(shoulder)+self.upper_b*math.cos(shoulder)
        z1 = self.upper_a*math.cos(shoulder)-self.upper_b*math.sin(shoulder)
        r2 = r1+self.forearm_a*math.sin(shoulder+elbow)+self.forearm_b*math.cos(shoulder+elbow)
        z2 = z1+self.forearm_a*math.cos(shoulder+elbow)-self.forearm_b*math.sin(shoulder+elbow)
        r3 = r2-self.tool_a*math.cos(pitch)+self.tool_b*math.sin(pitch)
        z3 = z2+self.tool_a*math.sin(pitch)+self.tool_b*math.cos(pitch)
        return [(0.,0.,0.)]+[(r*math.cos(yaw),r*math.sin(yaw),z) for r,z in ((r1,z1),(r2,z2),(r3,z3))]

    def forward(self, angles):
        return self.chain(angles)[-1], sum(angles[1:4])-90

    def check_pose(self, angles):
        for i,a in enumerate(angles):
            to_ticks(i,a)
        points = self.chain(angles)
        if any(p[2] < self.floor_z+5 for p in points[1:]):
            raise ValueError("Arm or tool enters the configured floor clearance")
        if math.hypot(*points[-1][:2]) < 25:
            raise ValueError("Tool target is too close to the base axis")
        return points

    def inverse(self, target, pitch_deg, current):
        x,y,z = point3(target)
        pitch = math.radians(finite(pitch_deg,"tool pitch"))
        radial = math.hypot(x,y)
        if radial < 25:
            raise ValueError("Target is too close to the base axis")
        yaw = math.degrees(math.atan2(y,x))
        wr = radial+self.tool_a*math.cos(pitch)-self.tool_b*math.sin(pitch)
        wz = z-self.tool_a*math.sin(pitch)-self.tool_b*math.cos(pitch)
        upper,fore = math.hypot(self.upper_a,self.upper_b),math.hypot(self.forearm_a,self.forearm_b)
        alpha,beta = math.atan2(self.upper_b,self.upper_a),math.atan2(self.forearm_b,self.forearm_a)
        cosine = (wr*wr+wz*wz-upper*upper-fore*fore)/(2*upper*fore)
        if not -1-1e-9 <= cosine <= 1+1e-9:
            raise ValueError("Target is outside the reachable workspace")
        bend = math.acos(max(-1,min(1,cosine)))
        candidates = []
        for relative in (-bend,bend):
            elevation = math.atan2(wz,wr)-math.atan2(fore*math.sin(relative),upper+fore*math.cos(relative))
            shoulder = 90-math.degrees(elevation+alpha)
            elbow = math.degrees(alpha-beta-relative)
            wrist = pitch_deg-shoulder-elbow+90
            try:
                result = validate_angles((yaw,shoulder,elbow,wrist,current[4]))
                self.check_pose(result)
                if math.dist(self.forward(result)[0],target) <= 1.5:
                    candidates.append(result)
            except ValueError:
                continue
        if not candidates:
            raise ValueError("No solution within joint limits and floor clearance")
        return min(candidates,key=lambda q:sum((a-b)**2 for a,b in zip(q,current)))

def segment_distance(point,start,end):
    delta = [b-a for a,b in zip(start,end)]
    denom = sum(d*d for d in delta)
    t = 0 if denom < 1e-12 else max(0,min(1,sum((p-a)*d for p,a,d in zip(point,start,delta))/denom))
    return math.dist(point,[a+t*d for a,d in zip(start,delta)])

def cartesian_plan(model,current,points,pitch_deg,spacing_mm=2):
    if not isinstance(points,(list,tuple)) or not 1 <= len(points) <= 400:
        raise ValueError("A route requires between 1 and 400 points")
    targets = [point3(p) for p in points]
    pitch_deg = finite(pitch_deg,"tool pitch")
    origin,origin_pitch = model.forward(current)
    samples, requested, previous = [], [origin], tuple(current)
    length = 0
    for target in targets:
        distance = math.dist(origin,target)
        count = max(1,math.ceil(distance/spacing_mm),math.ceil(abs(pitch_deg-origin_pitch)/.5))
        if len(samples)+count > 3000:
            raise ValueError("Route exceeds the bounded planner size")
        length += distance
        for step in range(1,count+1):
            t=step/count
            desired = tuple(a+(b-a)*t for a,b in zip(origin,target))
            solved = model.inverse(desired,origin_pitch+(pitch_deg-origin_pitch)*t,previous)
            if any(abs(a-b)>12 for a,b in zip(solved[:4],previous[:4])):
                raise ValueError("Route crosses a singularity or changes joint branch")
            samples.append(solved)
            requested.append(desired)
            previous = solved
        origin,origin_pitch = target,pitch_deg
    return {"samples":tuple(samples),"requested_mm":tuple(requested),"length_mm":length,
            "targets_mm":tuple(targets),"start_angles":tuple(current),"pitch_deg":pitch_deg,
            "collision_checked":False,"max_quantization_error_mm":max((math.dist(model.forward(q)[0],p) for q,p in zip(samples,requested[1:])),default=0)}
