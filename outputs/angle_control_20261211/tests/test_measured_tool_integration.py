"""Fabricated metrology envelope fixtures test wiring, never hardware evidence."""
import hashlib
import json

import pytest

from app.cad_tool import cad_motion_profile, load_cad_tool_model
from app.drivers import HardwareDriver
from app.measured_tool import load_measured_tool_model, mapping_api
from app.model import default_config, TOOL_RUNTIME, TOOL_IDENTITY, AXIS_INDEX
from test_hardware_driver import FakeService


def measured_fixture():
    api = mapping_api()
    cad_hash = cad_motion_profile()['source_cad_sha256']
    source = {'datums': {}, 'observations': {}}
    joints = {}
    for name in ('base', 'shoulder', 'elbow', 'wrist'):
        sign = -1 if name == 'base' else 1
        source['datums'][name] = dict(joint=name, frame=api.FRAME,
            cad_profile_sha256=cad_hash, absolute_zero_registered=True,
            definition='TEST ONLY fabricated datum', measurement_method='Synthetic parser test')
        rows = []
        for number, delta in enumerate((-80, 80, 0)):
            ticks = [2048]*5 + [2514]
            ticks[AXIS_INDEX[name]] += delta
            ticks[2] = 4096-ticks[1]
            rows.append(dict(capture_id=name+str(number), role='holdout' if number == 2 else 'fit',
                             ticks=ticks, q_deg=sign*delta*360/4096, uncertainty_deg=.01))
        source['observations'][name] = rows
        joints[name] = dict(angle_kind='absolute_cad_delta',
            datum={'evidence_id':'test','pointer':'/datums/'+name},
            observations=[{'evidence_id':'test','pointer':f'/observations/{name}/{j}'} for j in range(3)])
    raw = json.dumps(source)
    document = dict(schema='encoder-cad-measurements/1', cad_profile_sha256=cad_hash,
        frame=api.FRAME, calibration_kind='measured',
        evidence={'test':dict(path='TEST_ONLY_NOT_REAL.json',kind='measured',source_text=raw,
                             sha256=hashlib.sha256(raw.encode()).hexdigest())},
        policy=dict(max_residual_deg=.05,min_span_ticks=10,max_uncertainty_deg=.03,
                    shoulder_max_sum_residual_ticks=2,shoulder_min_span_ticks=10),joints=joints)
    return api.solve(document)


def candidate(mapping=None):
    return dict(default_config(), runtime_profile=TOOL_RUNTIME,
                identity=TOOL_IDENTITY, encoder_mapping=mapping)


def test_actual_model_uses_evidence_mapping_and_independent_t():
    model = load_measured_tool_model(candidate(measured_fixture()))
    ticks = [2048]*5+[2514]
    assert model.forward(ticks) == load_cad_tool_model(default_config()).forward(ticks)
    state = model.state(ticks)
    assert state['angle_mapping_status'] == 'measured_absolute_mapping'
    changed = model.state(ticks[:5]+[2600])
    assert changed['T_base_tcp'] == state['T_base_tcp']
    assert changed['gripper'] != state['gripper']
    assert not state['physical_trajectory_accepted']


def test_missing_tampered_and_out_of_range_mapping_rejected():
    with pytest.raises(ValueError, match='encoder_mapping_unverified'):
        load_measured_tool_model(candidate())
    record = measured_fixture()
    record['joints']['wrist']['reference_delta_deg'] += 1
    with pytest.raises(ValueError):
        load_measured_tool_model(candidate(record))
    model = load_measured_tool_model(candidate(measured_fixture()))
    with pytest.raises(ValueError, match='measured_range'):
        model.forward([2200,2048,2048,2048,2048,2514])


def test_driver_uses_real_service_api_once_and_never_blocking_poses():
    config = candidate(measured_fixture())
    model = load_measured_tool_model(config)
    plan = model.plan([2048]*5+[2514], [2,0,0])
    class TimedService(FakeService):
        def follow_trajectory(self, points, **options):
            self.ops.append(('follow_trajectory', options))
            self.points = list(points)
            return {'status':'reached','feedback':self.snapshot()}
    service = TimedService()
    service.current.update(lease=True,positions=plan['start_ticks'])
    driver = HardwareDriver(config,service_factory=lambda *a,**kw:service,port_provider=lambda:[])
    driver._service = service
    driver._connected = True
    result = driver.follow_tool_plan(plan,speed_ticks_s=12)
    assert result['status'] == 'reached'
    assert service.points[-1]['targets_ticks'] == plan['targets_ticks']
    assert [op for op,_ in service.ops if op != 'snapshot'] == ['follow_trajectory']


def test_mapping_failure_precedes_lease_or_service_calls():
    service = FakeService()
    driver = HardwareDriver(candidate(),service_factory=lambda *a,**kw:service)
    driver._service = service
    driver._connected = True
    with pytest.raises(ValueError, match='encoder_mapping_unverified'):
        driver.follow_tool_plan({})
    assert not service.ops
