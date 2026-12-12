"""Pure numerical four-DOF tool frame for synthetic or nominal CAD simulation.

R columns are body axes in base coordinates. Mounting is Rz(yaw) Ry(pitch)
Rx(roll), postmultiplied onto the supplied wrist basis. TCP = wrist + R offset.
Synthetic mounting roll=180 gives R=I at yaw=0,pitch=180; physical axes remain
unmeasured. The synthetic floor constrains only TCP, not links or finger surfaces.
Explicit rotations are body-frame rotation vectors, applied by R exp([v]x).
No device, dispatch, timing or physical collision capability is provided.
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path

from .model import AXIS_INDEX, HOME_TICKS, TICKS_PER_DEGREE, ConfigError, validate_config


class ToolFrameError(ConfigError):
    def __init__(self, code, message):
        self.code = code
        super().__init__(f"{code}: {message}")


def _fail(code, message):
    raise ToolFrameError(code, message)


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        _fail('invalid_input', f'{name} must be finite numeric, not bool')
    return float(value)


def _vector(value, name, size=3):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        _fail('invalid_input', f'{name} requires {size} numbers')
    return [_number(x, name) for x in value]


def _norm(v):
    return math.sqrt(sum(x*x for x in v))


def _mv(a, v):
    return [sum(x*y for x, y in zip(row, v)) for row in a]


def _transpose(a):
    return [list(row) for row in zip(*a)]


def _mm(a, b):
    return [[sum(x*y for x, y in zip(row, col)) for col in zip(*b)] for row in a]


def _rotation_vector(degrees):
    v = [math.radians(x) for x in degrees]
    theta = _norm(v)
    if theta < 1e-15:
        return [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    x, y, z = [a/theta for a in v]
    k = [[0., -z, y], [z, 0., -x], [-y, x, 0.]]
    kk = _mm(k, k)
    return [[float(i == j) + math.sin(theta)*k[i][j] + (1-math.cos(theta))*kk[i][j]
             for j in range(3)] for i in range(3)]


def _rotation_error(a, b):
    cosine = (sum(a[i][j]*b[i][j] for i in range(3) for j in range(3))-1)/2
    return math.degrees(math.acos(max(-1., min(1., cosine))))


def _lift_near(angle, reference):
    """Lift atan2's coordinate chart to its seed, never retry a servo wrap."""
    return angle + 2*math.pi*round((reference-angle)/(2*math.pi))


class ToolFrameModel:
    def __init__(self, profile, arm_config):
        if not isinstance(profile, dict) or profile.get('schema') != 'arm-tool-frame/1':
            _fail('invalid_profile', 'Unsupported tool profile schema')
        # This numeric layer also serves the measured adapter. That adapter
        # validates raw metrology; these labels alone never authorize dispatch.
        self.kind = profile.get('model_kind', 'synthetic')
        cad_simulation = (self.kind == 'cad_nominal' and profile.get('synthetic') is False
                          and profile.get('angle_mapping_status') in ('simulation_only', 'measured_absolute_mapping'))
        if profile.get('synthetic') is not True and not cad_simulation:
            _fail('tool_geometry_unverified', 'XYZ is available only as synthetic simulation')
        self.profile = copy.deepcopy(profile)
        try:
            self.arm_config = validate_config(arm_config)
        except ConfigError as exc:
            _fail('invalid_profile', str(exc))
        try:
            g = profile['geometry_mm']
            self.ua, self.ub, self.fa, self.fb = [_number(g[k], k) for k in ('upper_a', 'upper_b', 'fore_a', 'fore_b')]
            self.offset = _vector(profile['tool_offset_mm'], 'tool_offset_mm')
            mount = profile['installation_deg']
            yaw, pitch, roll = [_number(mount[k], k) for k in ('yaw', 'pitch', 'roll')]
            self.mapping = {}
            for name in ('base', 'shoulder', 'elbow', 'wrist'):
                entry = profile['angle_mapping'][name]
                scale = _number(entry['scale_deg_per_tick'], name)
                if abs(scale) < 1e-9 or abs(scale) > 1:
                    _fail('invalid_profile', 'Mapping scale must be nonzero and at most one degree per tick')
                self.mapping[name] = (scale, _number(entry['offset_deg'], name))
        except (KeyError, TypeError) as exc:
            _fail('invalid_profile', f'Missing or malformed geometry/mapping: {exc}')
        self.mount = _mm(_mm(_rotation_vector([0, 0, yaw]), _rotation_vector([0, pitch, 0])), _rotation_vector([roll, 0, 0]))
        self.lu, self.lf = math.hypot(self.ua, self.ub), math.hypot(self.fa, self.fb)
        if min(self.lu, self.lf) < 1e-6:
            _fail('invalid_profile', 'Link lengths must be nonzero')
        self.au, self.af = math.atan2(self.ub, self.ua), math.atan2(self.fb, self.fa)
        self.floor = (None if cad_simulation and profile.get('tcp_floor_z_mm') is None
                      else _number(profile.get('tcp_floor_z_mm'), 'tcp_floor_z_mm'))
        if profile.get('floor_constraint') != 'tcp_only':
            _fail('invalid_profile', 'Only a tcp_only floor constraint is implemented')
        settings = {'max_delta_mm': (100., 100.), 'max_rotation_deg': (15., 30.),
                    'min_axis_radius_mm': (2., 100.), 'min_elbow_sine': (.02, .5),
                    'position_tolerance_mm': (1., 2.), 'orientation_tolerance_deg': (.3, 1.)}
        for name, (default, upper) in settings.items():
            value = _number(profile.get(name, default), name)
            if not 0 < value <= upper:
                _fail('invalid_profile', f'{name} outside (0, {upper}]')
            setattr(self, name, value)
        self.max_sample_ticks = profile.get('max_sample_ticks', 4)
        if type(self.max_sample_ticks) is not int or not 1 <= self.max_sample_ticks <= 4:
            _fail('invalid_profile', 'max_sample_ticks must be an integer in 1..4')

    def info(self):
        return {'schema': 'arm-tool-frame/1', 'synthetic': self.kind == 'synthetic', 'verified': False,
                'model_kind': self.kind, 'hardware_available': False,
                'hardware_unavailable_reason': ('encoder_mapping_unverified' if self.kind == 'cad_nominal' else 'tool_geometry_unverified'),
                'rotation_convention': 'body_rotation_vector_degrees',
                'tcp_floor_z_mm': self.floor, 'floor_constraint': 'tcp_only', 'collision_verified': False,
                'physical_axes_verified': False,
                'max_delta_mm': self.max_delta_mm, 'max_sample_ticks': self.max_sample_ticks,
                'tcp_definition': self.profile.get('tcp_definition', '')}

    def _check_ticks(self, ticks, integer=False):
        ticks = _vector(ticks, 'positions_ticks', 6)
        for i, (tick, limits) in enumerate(zip(ticks, self.arm_config['servo_limits'])):
            if integer and not tick.is_integer():
                _fail('invalid_input', 'Feedback ticks must be integral')
            if not limits[0] <= tick <= limits[1]:
                _fail('joint_limit', f'Servo index {i} outside limits before/after quantization')
        if abs(ticks[1]+ticks[2]-4096) > 20:
            _fail('shoulder_pair_mismatch', 'Shoulder leader/follower sum differs from 4096 by more than 20 ticks')
        for name, i in AXIS_INDEX.items():
            deg = (ticks[i]-HOME_TICKS[i])/TICKS_PER_DEGREE
            bounds = self.arm_config['axes'][name]
            if not bounds['min_deg'] <= deg <= bounds['max_deg']:
                _fail('joint_limit', f'{name} outside configured soft limits')
        return ticks

    def _angles(self, ticks):
        return [math.radians(ticks[AXIS_INDEX[name]]*self.mapping[name][0]+self.mapping[name][1])
                for name in self.mapping]

    def _basis(self, yaw, pitch):
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        return _mm([[-cp*cy, sy, sp*cy], [-cp*sy, -cy, sp*sy], [sp, 0., cp]], self.mount)

    def _fk(self, ticks):
        yaw, s, e, w = self._angles(ticks)
        pitch = s+e+w-math.pi/2
        r = self.ua*math.sin(s)+self.ub*math.cos(s)+self.fa*math.sin(s+e)+self.fb*math.cos(s+e)
        z = self.ua*math.cos(s)-self.ub*math.sin(s)+self.fa*math.cos(s+e)-self.fb*math.sin(s+e)
        rotation = self._basis(yaw, pitch)
        offset = _mv(rotation, self.offset)
        position = [r*math.cos(yaw)+offset[0], r*math.sin(yaw)+offset[1], z+offset[2]]
        return {'position_mm': position, 'rotation': rotation, 'pitch_deg': math.degrees(pitch),
                'yaw_deg': math.degrees(yaw), 'joint_angles_deg': dict(zip(self.mapping, map(math.degrees, (yaw,s,e,w))))}

    def forward(self, positions_ticks):
        return self._fk(self._check_ticks(positions_ticks, integer=True))

    def _check_path_pose(self, ticks, branch=None):
        self._check_ticks(ticks)
        f = self._fk(ticks)
        yaw, s, e, w = self._angles(ticks)
        beta = e+self.af-self.au
        if abs(math.sin(beta)) <= self.min_elbow_sine:
            _fail('singularity', 'Near extended/folded elbow')
        p = f['position_mm']
        radial = p[0]*math.cos(yaw)+p[1]*math.sin(yaw)
        if abs(radial) <= self.min_axis_radius_mm:
            _fail('singularity', 'Near base axis / signed radial ambiguity')
        current_branch = (math.floor(beta/math.pi), 1 if radial > 0 else -1)
        if branch is not None and current_branch != branch:
            _fail('branch_change', 'Path leaves the starting elbow/radial branch')
        if self.floor is not None and p[2] < self.floor:
            _fail('floor_limit', 'TCP below synthetic TCP floor; links are not collision checked')
        return f, current_branch

    def _ik(self, position, pitch, seed, branch, rotation=None):
        yaw0, s0, e0, w0 = self._angles(seed)
        # At yaw zero, offset components are radial, tangent, height.
        off = _mv(self._basis(0., pitch), self.offset)
        rho2 = position[0]**2+position[1]**2-off[1]**2
        if rho2 <= self.min_axis_radius_mm**2:
            _fail('singularity', 'Target too close to base axis or lateral-offset envelope')
        q = branch[1]*math.sqrt(rho2)
        yaw = _lift_near(math.atan2(position[1], position[0])-math.atan2(off[1], q), yaw0)
        if abs(yaw-yaw0) >= math.pi/2:
            _fail('branch_change', 'Large base jump on a local path')
        r, z = q-off[0], position[2]-off[2]
        cosine = (r*r+z*z-self.lu*self.lu-self.lf*self.lf)/(2*self.lu*self.lf)
        if not -1 <= cosine <= 1:
            _fail('unreachable', 'Target outside two-link reach')
        beta0 = e0+self.af-self.au
        beta = math.copysign(math.acos(cosine), math.sin(beta0))
        beta = _lift_near(beta, beta0)
        e = beta-self.af+self.au
        s = _lift_near(math.atan2(r,z)-math.atan2(self.lf*math.sin(beta), self.lu+self.lf*math.cos(beta))-self.au, s0)
        w = pitch+math.pi/2-s-e
        if rotation is not None and _rotation_error(self._basis(yaw,pitch), rotation) > 1e-5:
            _fail('orientation_unreachable', 'Four spatial DOF cannot satisfy this full orientation and position')
        result = list(seed)
        for name, angle in zip(self.mapping, (yaw,s,e,w)):
            scale, offset = self.mapping[name]
            result[AXIS_INDEX[name]] = (math.degrees(angle)-offset)/scale
        result[2] = 4096-result[1]
        self._check_path_pose(result, branch)
        rounded = [int(round(x)) for x in result]
        rounded[2] = 4096-rounded[1]
        self._check_path_pose(rounded, branch)
        return result, rounded

    def _check_segment(self, start, end, branch):
        """Certify limits, branch, axis and synthetic floor on a linear joint segment.

        Joint limits are convex. Elbow beta is linear and stays in the same
        open half-period, where endpoint sine margins bound the interior.
        For position and signed radius, a second-derivative bound C bounds
        deviation from the endpoint chord by C/8 on t in [0,1].
        """
        fa, _ = self._check_path_pose(start, branch)
        fb, _ = self._check_path_pose(end, branch)
        a, b = self._angles(start), self._angles(end)
        dy, ds, de, dw = [v-u for u,v in zip(a,b)]
        dp = ds+de+dw
        offset_norm = _norm(self.offset)
        curvature = (self.lu*(abs(ds)+abs(dy))**2
                     + self.lf*(abs(ds+de)+abs(dy))**2
                     + offset_norm*(abs(dp)+abs(dy))**2)
        radial_curvature = self.lu*ds*ds+self.lf*(ds+de)**2+offset_norm*dp*dp
        radii = [f['position_mm'][0]*math.cos(angles[0])+f['position_mm'][1]*math.sin(angles[0])
                 for f,angles in ((fa,a),(fb,b))]
        if min(abs(r) for r in radii)-radial_curvature/8 <= self.min_axis_radius_mm:
            _fail('singularity', 'Joint segment cannot clear base-axis margin')
        if self.floor is not None and min(fa['position_mm'][2],fb['position_mm'][2])-curvature/8 < self.floor:
            _fail('floor_limit', 'Joint segment TCP cannot clear synthetic TCP floor')
        return curvature

    def plan(self, positions_ticks, delta_mm, rotation_deg=None, preserve_orientation=False, *, hold_pitch_deg=None):
        start = [int(x) for x in self._check_ticks(positions_ticks, integer=True)]
        delta = _vector(delta_mm, 'delta_mm')
        if type(preserve_orientation) is not bool:
            _fail('invalid_input', 'preserve_orientation must be bool')
        rot = [0.,0.,0.] if rotation_deg is None else _vector(rotation_deg, 'rotation_deg')
        if _norm(delta) > self.max_delta_mm:
            _fail('step_too_large', f'Displacement exceeds {self.max_delta_mm} mm')
        if _norm(rot) > self.max_rotation_deg:
            _fail('rotation_too_large', f'Rotation exceeds {self.max_rotation_deg} degrees')
        if preserve_orientation and _norm(rot) > 0:
            _fail('invalid_input', 'Cannot preserve and change orientation simultaneously')
        first, branch = self._check_path_pose(start)
        world_delta = _mv(first['rotation'], delta)
        requested = [x+d for x,d in zip(first['position_mm'],world_delta)]
        strict = preserve_orientation or rotation_deg is not None
        reference_pitch = first['pitch_deg'] if hold_pitch_deg is None else _number(hold_pitch_deg, 'hold_pitch_deg')
        if hold_pitch_deg is not None:
            if strict:
                _fail('invalid_input', 'A held pitch reference cannot be combined with a full orientation request')
            if abs(first['pitch_deg']-reference_pitch) > self.orientation_tolerance_deg:
                _fail('hold_pitch_lost', 'Current pitch departed from the original press reference')
        samples = [start]
        steps = [{'targets_ticks': start[:], 'requested_position_mm': first['position_mm'][:], 'actual_position_mm': first['position_mm'][:]}]
        count = max(1, math.ceil(_norm(delta)), math.ceil(_norm(rot)/.5))
        requested_rotation = first['rotation']
        previous_fraction = 0.
        # Exact zero move must not normalize the saved HOME shoulder feedback.
        if _norm(delta) == 0 and _norm(rot) == 0:
            count = 0
        for j in range(1,count+1):
            fraction = j/count
            position = [a+d*fraction for a,d in zip(first['position_mm'],world_delta)]
            desired = _mm(first['rotation'],_rotation_vector([x*fraction for x in rot])) if strict else None
            pitch = math.radians(reference_pitch)
            if desired is not None:
                unmounted = _mm(desired, _transpose(self.mount))
                pitch = _lift_near(math.atan2(unmounted[2][0],unmounted[2][2]),pitch)
            raw, target = self._ik(position,pitch,samples[-1],branch,desired)
            actual = self._fk(target)
            error = _norm([a-b for a,b in zip(actual['position_mm'],position)])
            if error > self.position_tolerance_mm:
                _fail('quantization_error', 'Rounded TCP residual exceeds tolerance')
            requested_rotation = desired if desired is not None else self._basis(math.radians(self._fk(raw)['yaw_deg']),pitch)
            if _rotation_error(actual['rotation'],requested_rotation) > self.orientation_tolerance_deg:
                _fail('quantization_error', 'Rounded orientation residual exceeds tolerance')
            previous = samples[-1]
            previous_position = steps[-1]['requested_position_mm']
            subdivisions = max(1, math.ceil(max(abs(a-b) for a,b in zip(previous,target))/self.max_sample_ticks))
            segment_fraction = previous_fraction
            for k in range(1,subdivisions+1):
                f = k/subdivisions
                interpolated = [a+(b-a)*f for a,b in zip(previous,target)]
                rounded = [int(round(x)) for x in interpolated]
                path_position = [a+(b-a)*f for a,b in zip(previous_position,position)]
                path_fraction = previous_fraction+(fraction-previous_fraction)*f
                # Check actual joint-space interpolation, not just Cartesian waypoints.
                before = samples[-1]
                before_position = steps[-1]['requested_position_mm']
                checked = before
                checked_expected = before_position
                checked_rotation = (_mm(first['rotation'],_rotation_vector([x*segment_fraction for x in rot]))
                                    if strict else self._basis(self._angles(before)[0],math.radians(reference_pitch)))
                for n in range(1,9):
                    check = [a+(b-a)*n/8 for a,b in zip(before,rounded)]
                    curvature = self._check_segment(checked,check,branch)
                    expected = [a+(b-a)*n/8 for a,b in zip(before_position,path_position)]
                    error_a = _norm([a-b for a,b in zip(self._fk(checked)['position_mm'],checked_expected)])
                    error_b = _norm([a-b for a,b in zip(self._fk(check)['position_mm'],expected)])
                    if max(error_a,error_b)+curvature/8 > self.position_tolerance_mm:
                        _fail('path_deviation', 'Continuous joint interpolation exceeds Cartesian tolerance')
                    part_fraction = segment_fraction+(path_fraction-segment_fraction)*n/8
                    expected_rotation = (_mm(first['rotation'],_rotation_vector([x*part_fraction for x in rot]))
                                         if strict else self._basis(self._angles(check)[0],math.radians(reference_pitch)))
                    if strict:
                        da = [abs(v-u) for u,v in zip(self._angles(checked),self._angles(check))]
                        angular_bound = math.degrees(sum(da)) + _norm(rot)*abs(path_fraction-segment_fraction)/8
                        ea = _rotation_error(self._fk(checked)['rotation'],checked_rotation)
                        eb = _rotation_error(self._fk(check)['rotation'],expected_rotation)
                        if max(ea,eb)+angular_bound/2 > self.orientation_tolerance_deg:
                            _fail('path_deviation', 'Continuous joint interpolation exceeds orientation tolerance')
                    elif _rotation_error(self._fk(check)['rotation'],expected_rotation) > self.orientation_tolerance_deg:
                        _fail('path_deviation', 'Joint interpolation does not preserve pitch')
                    checked, checked_expected, checked_rotation = check, expected, expected_rotation
                self._check_path_pose(interpolated,branch)
                fwd, _ = self._check_path_pose(rounded,branch)
                if _norm([a-b for a,b in zip(fwd['position_mm'],path_position)]) > self.position_tolerance_mm:
                    _fail('path_deviation', 'Joint interpolation exceeds Cartesian path tolerance')
                if rounded != samples[-1]:
                    samples.append(rounded)
                    steps.append({'targets_ticks': rounded[:], 'requested_position_mm': path_position,
                                  'actual_position_mm': fwd['position_mm']})
                    segment_fraction = path_fraction
            previous_fraction = fraction
        actual = self._fk(samples[-1])
        # Residual tolerance alone cannot establish that a requested motion occurred.
        # In particular, normalizing the HOME follower does not move this TCP.
        actual_delta = [a-b for a,b in zip(actual['position_mm'],first['position_mm'])]
        if any(delta) and math.fsum(a*b for a,b in zip(actual_delta,world_delta)) <= 0:
            _fail('below_resolution', 'Quantized TCP has no positive displacement along the requested direction')
        if any(rot):
            # Compare matrix entries rather than acos(trace): identical rotations
            # can otherwise appear nonzero because of floating-point trace error.
            rotation_change = max(abs(a-b) for row_a,row_b in zip(actual['rotation'],first['rotation'])
                                  for a,b in zip(row_a,row_b))
            if rotation_change <= 1e-12:
                _fail('below_resolution', 'Quantized tool orientation has not changed')
        return {'start_ticks': start, 'targets_ticks': samples[-1][:], 'samples_ticks': samples,
                'steps': steps, 'target_angles_deg': {name: (samples[-1][i]-HOME_TICKS[i])/TICKS_PER_DEGREE for name,i in AXIS_INDEX.items()},
                'requested_position_mm': requested, 'actual_position_mm': actual['position_mm'],
                'position_error_mm': _norm([a-b for a,b in zip(actual['position_mm'],requested)]),
                'requested_rotation': requested_rotation, 'actual_rotation': actual['rotation'],
                'orientation_error_deg': _rotation_error(actual['rotation'],requested_rotation),
                'pitch_reference_deg': reference_pitch,
                'branch': {'elbow_interval': branch[0], 'radial_sign': branch[1]},
                'path_checked': True, 'path_check_method': 'linear_joint_segments_with_curvature_bounds',
                'collision_verified': False, 'floor_constraint': 'tcp_only',
                'tcp_floor_z_mm': self.floor, 'physical_axes_verified': False,
                'model_kind': self.kind,
                'angle_mapping_status': self.profile.get('angle_mapping_status', 'simulation_only'),
                'hardware_available': False, 'hardware_unavailable_reason': self.info()['hardware_unavailable_reason']}


def load_tool_model(path, arm_config, mode):
    if mode == 'hardware':
        _fail('tool_geometry_unverified', 'Physical XYZ has no measurement evidence in this release')
    if mode != 'simulation':
        _fail('invalid_input', 'mode must be simulation or hardware')
    try:
        with Path(path).open(encoding='utf-8') as stream:
            profile = json.load(stream)
    except (OSError, ValueError) as exc:
        _fail('invalid_profile', str(exc))
    return ToolFrameModel(profile, arm_config)
