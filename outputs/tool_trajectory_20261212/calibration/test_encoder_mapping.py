"""Synthetic fixtures only: none represents measured hardware calibration."""
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import encoder_mapping as em


def fixture(kind='synthetic'):
    data = {'datums': {}, 'observations': {}}
    joints = {}
    for index, name in enumerate(em.JOINTS):
        sign = (-1, 1, -1, 1)[index]
        data['datums'][name] = {
            'joint': name, 'frame': em.FRAME, 'cad_profile_sha256': 'a'*64,
            'absolute_zero_registered': True,
            'definition': 'Synthetic indexed parent/child datum',
            'measurement_method': 'Synthetic exact angles, not physical evidence',
        }
        rows = []
        for j, delta in enumerate((0, 20, 10)):
            ticks = [2000, 2010, 2080, 2200, 2500, 2514]
            ticks[em.INDEX[name]] += delta
            if name == 'shoulder':
                ticks[2] -= delta
            rows.append({'capture_id': name+str(j), 'role': 'holdout' if j == 2 else 'fit',
                         'ticks': ticks, 'q_deg': 13.7+sign*delta*em.SCALE,
                         'uncertainty_deg': 0.01})
        data['observations'][name] = rows
        joints[name] = {'angle_kind': 'absolute_cad_delta',
                        'datum': {'evidence_id': 'angles', 'pointer': '/datums/'+name},
                        'observations': [{'evidence_id': 'angles', 'pointer': f'/observations/{name}/{j}'} for j in range(3)]}
    raw = json.dumps(data)
    return {'schema': 'encoder-cad-measurements/1', 'cad_profile_sha256': 'a'*64,
            'frame': em.FRAME, 'calibration_kind': kind,
            'evidence': {'angles': {'path': 'synthetic-fixture.json', 'kind': kind,
                                   'sha256': hashlib.sha256(raw.encode()).hexdigest(), 'source_text': raw}},
            'policy': {'max_residual_deg': .05, 'min_span_ticks': 10,
                       'max_uncertainty_deg': .03, 'shoulder_max_sum_residual_ticks': 2,
                       'shoulder_min_span_ticks': 10}, 'joints': joints}


def change_source(doc, edit):
    evidence = doc['evidence']['angles']
    data = json.loads(evidence['source_text'])
    edit(data)
    raw = json.dumps(data)
    evidence.update(source_text=raw, sha256=hashlib.sha256(raw.encode()).hexdigest())


class MappingTests(unittest.TestCase):
    def test_recovers_signed_absolute_mapping(self):
        result = em.solve(fixture())
        self.assertEqual(result['status'], 'absolute_mapping_validated')
        for name, sign in zip(em.JOINTS, (-1, 1, -1, 1)):
            self.assertEqual(result['joints'][name]['sign'], sign)
            self.assertAlmostEqual(result['joints'][name]['reference_delta_deg'], 13.7)
        self.assertEqual(result['shoulder_linkage']['reference_sum_ticks'], 4090)
        self.assertFalse(result['hardware_xyz_ready'])

    def test_synthetic_cannot_enter_production_api(self):
        with self.assertRaisesRegex(ValueError, 'synthetic'):
            em.validate_mapping(em.solve(fixture()))

    def test_object_api_and_elbow_offset(self):
        # This tests the measured envelope parser, not physical provenance truth.
        result = em.solve(fixture('measured'))
        self.assertEqual(em.validate_mapping(result, expected_cad_sha256='a'*64), result)
        internal = em.model_mapping(result)
        for name in em.JOINTS:
            joint = result['joints'][name]
            value = internal[name]['scale_deg_per_tick']*joint['reference_tick']+internal[name]['offset_deg']
            self.assertAlmostEqual(value, 13.7+(90 if name == 'elbow' else 0))

    def test_relative_only_never_gets_absolute_zero(self):
        doc = fixture()
        doc['joints']['base']['angle_kind'] = 'relative_angle'
        doc['joints']['base']['datum'] = None
        result = em.solve(doc)
        self.assertEqual(result['joints']['base']['status'], 'direction_only')
        self.assertIsNone(result['joints']['base']['reference_delta_deg'])
        self.assertEqual(result['joints']['base']['sign'], -1)
        self.assertNotEqual(result['status'], 'absolute_mapping_validated')

    def test_missing_datum(self):
        doc = fixture()
        doc['joints']['base']['datum'] = None
        with self.assertRaises(ValueError):
            em.solve(doc)

    def test_no_excitation(self):
        doc = fixture()
        change_source(doc, lambda d: d['observations']['base'][1]['ticks'].__setitem__(0, 2000))
        self.assertEqual(em.solve(doc)['joints']['base']['status'], 'insufficient_excitation')

    def test_ambiguous_sign(self):
        doc = fixture()
        doc['policy']['max_residual_deg'] = 3
        self.assertEqual(em.solve(doc)['joints']['base']['status'], 'ambiguous_sign')

    def test_holdout_cannot_select_or_fix_sign(self):
        doc = fixture()
        change_source(doc, lambda d: d['observations']['base'][2].update(q_deg=50))
        self.assertEqual(em.solve(doc)['joints']['base']['status'], 'holdout_failed')

    def test_shared_capture_is_not_independent(self):
        doc = fixture()
        change_source(doc, lambda d: d['observations']['base'][2].update(capture_id='base0'))
        with self.assertRaisesRegex(ValueError, 'capture'):
            em.solve(doc)

    def test_changed_source_hash(self):
        doc = fixture()
        doc['evidence']['angles']['source_text'] += ' '
        with self.assertRaisesRegex(ValueError, 'hash'):
            em.solve(doc)

    def test_artifact_tamper_and_wrong_cad(self):
        result = em.solve(fixture('measured'))
        with self.assertRaisesRegex(ValueError, 'CAD'):
            em.validate_mapping(result, expected_cad_sha256='b'*64)
        result['joints']['base']['reference_delta_deg'] = 0
        with self.assertRaisesRegex(ValueError, 'recomputed'):
            em.validate_mapping(result)

    def test_pair_failure(self):
        doc = fixture()
        change_source(doc, lambda d: d['observations']['shoulder'][2]['ticks'].__setitem__(2, 2100))
        result = em.solve(doc)
        self.assertEqual(result['shoulder_linkage']['status'], 'holdout_failed')
        self.assertNotEqual(result['status'], 'absolute_mapping_validated')

    def test_pair_without_excitation(self):
        doc = fixture()
        change_source(doc, lambda d: d['observations']['shoulder'][1]['ticks'].__setitem__(2, 2080))
        self.assertNotEqual(em.solve(doc)['shoulder_linkage']['status'], 'validated')

    def test_reject_nonfinite_boolean_or_wrapped_tick(self):
        for value in (math.nan, True, 4096, -1):
            doc = fixture()
            change_source(doc, lambda d: d['observations']['base'][0]['ticks'].__setitem__(0, value))
            with self.subTest(value=value), self.assertRaises(ValueError):
                em.solve(doc)

    def test_runtime_bounds_and_pair(self):
        result = em.solve(fixture('measured'))
        em.validate_ticks(result, [2005, 2015, 2075, 2205, 2505, 2514])
        for ticks in ([1999, 2015, 2075, 2205, 2505, 2514], [2005, 2015, 2080, 2205, 2505, 2514]):
            with self.assertRaises(ValueError):
                em.validate_ticks(result, ticks)

    def test_empty_real_input_remains_pending(self):
        doc = fixture('measured')
        for joint in doc['joints'].values():
            joint.update(observations=[], datum=None)
        result = em.solve(doc)
        self.assertEqual(result['status'], 'incomplete')
        self.assertTrue(all(j['sign'] is None for j in result['joints'].values()))

    def test_uncertainty_cannot_support_direction(self):
        doc = fixture()
        doc['policy']['max_uncertainty_deg'] = 10
        change_source(doc, lambda d: [r.update(uncertainty_deg=5) for r in d['observations']['base']])
        self.assertEqual(em.solve(doc)['joints']['base']['status'], 'direction_below_uncertainty')

    def test_no_implicit_encoder_wrap(self):
        doc = fixture()
        change_source(doc, lambda d: d['observations']['base'][1]['ticks'].__setitem__(0, 4090))
        with self.assertRaisesRegex(ValueError, 'wrapped'):
            em.solve(doc)

    def test_missing_holdout(self):
        doc = fixture()
        doc['joints']['base']['observations'].pop()
        self.assertEqual(em.solve(doc)['joints']['base']['status'], 'missing_holdout')

    def test_cli_external_source_and_production_rejection(self):
        # All transient files stay inside the worker-owned calibration directory.
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            root = Path(folder)
            doc = fixture()
            source = doc['evidence']['angles']
            (root/'source.json').write_bytes(source.pop('source_text').encode())
            source['path'] = 'source.json'
            (root/'input.json').write_text(json.dumps(doc), encoding='utf-8')
            cli = [sys.executable, '-B', str(Path(em.__file__).resolve())]
            fit = subprocess.run(cli+['solve', str(root/'input.json'), '--output', str(root/'mapping.json')], capture_output=True, text=True)
            self.assertEqual(fit.returncode, 0, fit.stderr)
            valid = subprocess.run(cli+['validate', str(root/'mapping.json')], capture_output=True, text=True)
            self.assertEqual(valid.returncode, 2)
            self.assertIn('synthetic', valid.stderr)

    def test_internal_mapping_matches_independent_cad_fk(self):
        app_root = Path(__file__).resolve().parents[2]/'angle_control_20261211'
        sys.path.insert(0, str(app_root))
        from app.cad_tool import CadToolModel, cad_motion_profile
        from app.cad_tcp import CadTcpModel
        from app.model import default_config
        record = em.solve(fixture('measured'))
        profile = cad_motion_profile()
        profile['angle_mapping'] = em.model_mapping(record)
        model = CadToolModel(profile, default_config())
        ticks = [2005, 2015, 2075, 2205, 2505, 2514]
        angles = em.validate_ticks(record, ticks)
        actual = model.forward(ticks)
        expected = CadTcpModel.load().forward(angles)
        for a, b in zip(actual['position_mm'], expected['position_B_mm']):
            self.assertAlmostEqual(a, b, places=6)
        for ra, rb in zip(actual['rotation'], expected['rotation_B_TCP']):
            for a, b in zip(ra, rb):
                self.assertAlmostEqual(a, b, places=10)


if __name__ == '__main__':
    unittest.main()
