"""CAD motion with evidence-bound physical encoder mapping, never guessed zeros."""
from __future__ import annotations

from functools import lru_cache
import hashlib
import importlib.util
import json
from pathlib import Path

from .cad_tool import CadToolModel, cad_motion_profile
from .model import AXIS_INDEX, TOOL_RUNTIME


@lru_cache(maxsize=1)
def mapping_api():
    path = (Path(__file__).resolve().parents[2] / 'tool_trajectory_20261212'
            / 'calibration/encoder_mapping.py')
    spec = importlib.util.spec_from_file_location('_arm_measured_encoder_mapping', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class MeasuredCadToolModel(CadToolModel):
    def __init__(self, arm_config):
        if arm_config.get('runtime_profile') != TOOL_RUNTIME:
            raise ValueError('tool_trajectory_runtime_required')
        self.record = arm_config.get('encoder_mapping')
        if self.record is None:
            raise ValueError('encoder_mapping_unverified: 需要实际测量的四轴零位与正方向记录。')
        profile = cad_motion_profile()
        api = mapping_api()
        api.validate_mapping(self.record, expected_cad_sha256=profile['source_cad_sha256'])
        self.mapping_sha256 = hashlib.sha256(json.dumps(
            self.record, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()
        profile['angle_mapping'] = api.model_mapping(self.record)
        profile['angle_mapping_status'] = 'measured_absolute_mapping'
        super().__init__(profile, arm_config)

    def _check_ticks(self, ticks, integer=False):
        checked = super()._check_ticks(ticks, integer=integer)
        for name, index in AXIS_INDEX.items():
            if name == 'gripper':
                continue
            low, high = self.record['joints'][name]['validated_tick_range']
            if not low <= checked[index] <= high:
                raise ValueError('encoder_mapping_outside_measured_range: ' + name)
        return checked

    def check_feedback(self, ticks):
        mapping_api().validate_ticks(self.record, list(ticks))
        return self._check_ticks(ticks, integer=True)

    def info(self):
        return dict(super().info(), angle_mapping_status='measured_absolute_mapping',
                    hardware_available=True, hardware_unavailable_reason=None,
                    physical_axes_verified=True, physical_trajectory_accepted=False)

    def _state(self, ticks, pose, input_kind):
        return dict(super()._state(ticks, pose, input_kind),
                    angle_mapping_status='measured_absolute_mapping',
                    hardware_available=True,
                    physical_trajectory_accepted=False)

    def state(self, ticks):
        self.check_feedback(ticks)
        return self._state(ticks, self._fk(ticks), 'measured_encoder_ticks')

    def plan(self, *args, **kwargs):
        result = super().plan(*args, **kwargs)
        result.update(angle_mapping_status='measured_absolute_mapping',
                      encoder_mapping_sha256=self.mapping_sha256,
                      physical_axes_verified=True, hardware_available=True,
                      hardware_unavailable_reason=None, physical_trajectory_accepted=False)
        return result


def load_measured_tool_model(arm_config):
    return MeasuredCadToolModel(arm_config)
