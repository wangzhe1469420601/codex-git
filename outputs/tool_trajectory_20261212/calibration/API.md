# Main integration contract

```python
from calibration.encoder_mapping import validate_mapping, model_mapping
validate_mapping(record, expected_cad_sha256=profile_sha256)  # returns record or raises ValueError
angle_mapping = model_mapping(record)  # four ToolFrameModel scale/offset entries
```

`record` is an object, not a path. Schema `encoder-cad-mapping/1`:

- `cad_profile_sha256`: exact CAD JSON bytes digest.
- `calibration_kind`: `measured` or `synthetic`; production API rejects synthetic.
- `status`: `absolute_mapping_validated` only when all four joints and shoulder linkage pass.
- `joints`: base/shoulder/elbow/wrist each has `sign`, `reference_tick`, `reference_delta_deg`, `validated_tick_range`, fit/holdout residuals. Incomplete axes keep unknown fields null.
- `shoulder_linkage`: fitted feedback sum and residuals; never assume 4096 or rewrite HOME.
- `input`: embedded provenance-bound measurement source JSON text plus SHA256 and explicit fit policies; re-solved by validator without filesystem or devices. File paths are provenance labels, not runtime dependencies.
- `hardware_xyz_ready`: always false. Mapping validation does not certify physical trajectory/TCP accuracy.

`qCAD_deg = sign*(tick-reference_tick)*360/4096 + reference_delta_deg` for right-hand STEP-pose deltas. `model_mapping` returns scale=`sign*360/4096`, offset=`reference_delta_deg-scale*reference_tick`, plus **90 degrees only for elbow**. No other offset/sign substitution. Current CadToolModel metadata hardcodes simulation status: main owns adapting that reporting and hardware gates.

Runtime caller must enforce each measured interval and independently validate current shoulder feedback with `validate_ticks(record, ticks)`. Do not replace the controller's complementary target command policy with the fitted feedback sum: feedback calibration and target command pairing have different responsibilities.

Production config remains null until real metrology passes; no guessed artifact is supplied.

## Input and provenance

Start with `measurements.template.json`. Its null policy values are intentional: select acceptance thresholds against the actual instrument uncertainty and approved field travel before fitting. They are not calibrated defaults. This template is rejected until filled. The embedded CAD hash is the audited file snapshot; recheck against the current exact profile bytes when integrating.

Each `evidence` entry is keyed by a stable ID and contains `path`, `sha256`, `kind` (`measured` or `synthetic`), and optionally `source_text`. CLI `solve` reads a missing `source_text` from `path` (relative to the measurements JSON), verifies its SHA256, and embeds the exact UTF-8 text. API `solve(document)` expects embedded text. A source can be a metrology JSON sheet containing `datums` and `observations`; references use RFC6901-style pointers, for example:

```json
{"evidence_id": "metrology", "pointer": "/observations/base/0"}
```

An observation object has:

| Field | Meaning |
| --- | --- |
| `capture_id` | Independent stationary measurement ID, shared across joints only if role and ticks agree. Different frames of one capture must not get independent IDs. |
| `role` | `fit` or `holdout`, assigned before fitting. At least two fit poses and one independent holdout per joint. |
| `ticks` | Six actual integer feedback ticks in order `[11,12,13,14,15,1]`, acquired in that measurement window. Never command targets. |
| `q_deg` | Signed right-hand CAD delta measured from the mechanical datum; no modulo-360 discontinuity. For `relative_angle`, a signed angle in an arbitrary but consistent angular origin, with orientation still registered to the CAD positive axis. |
| `uncertainty_deg` | Nonnegative total angular uncertainty including datum registration; must meet the explicitly selected policy. |

An absolute datum reference resolves to an object with `joint`, `frame` equal to `cad_step_pose_right_hand_deltas_B`, `cad_profile_sha256`, `absolute_zero_registered: true`, a concrete `definition` of the signed parent/child physical features and STEP nominal angle, and `measurement_method` describing instruments, registration and uncertainty. Keep raw readings and instrument details in the same source JSON. A checkbox alone is not a physical registration: the caller/operator must inspect that evidence. Hashes prove integrity, not measurement truth or authorship.

Policies: `max_residual_deg` is the maximum absolute fitted or heldout angle residual, `min_span_ticks` the minimum fit excursion, `max_uncertainty_deg` the maximum accepted observation uncertainty, `shoulder_max_sum_residual_ticks` the allowed deviation from the **fitted feedback** sum, and `shoulder_min_span_ticks` minimum excitation of both shoulder encoders. All are explicit positive numbers. No training tolerance is widened to pass a holdout.

The solver fits only the intercept for each candidate sign ±1, at fixed scale 360/4096. Inverse-variance weights include a half-tick uniform quantization floor. It requires exactly one sign satisfying the fit limit and a signed angular change larger than the two declared uncertainty bounds plus one tick. It fits no encoder gear ratio. Holdouts do not select the sign or refit the intercept and must lie inside the fit tick interval. A single-turn fit spanning half a revolution or more is rejected; wrapping is never inferred.

Shoulder validation fits `feedback_ID12 + feedback_ID13 = c` from shoulder training poses, verifies both encoders moved, checks independent holdout and every other supplied pose against `c`, and requires excursion distinguishable from pair tolerance. The measured shoulder angle independently connects ID12 to CAD. This checks the local linkage over the submitted interval, not global compliance/backlash or command calibration. `command_sum_ticks` stays null; saved HOME is untouched.

`relative_angle` can produce `direction_only` with null `reference_tick/reference_delta_deg`. Missing, ambiguous or rejected measurements produce an `incomplete` artifact. Production `validate_mapping` rejects incomplete and synthetic artifacts; `solve` still returns their diagnostics for offline review. A synthetically generated source relabeled `measured` cannot be detected algorithmically: test fixtures that exercise this envelope are explicitly documented synthetic and never shipped as production mapping.

## Commands and integration

Run from `outputs/tool_trajectory_20261212`:

```powershell
python -B -m calibration.encoder_mapping solve calibration/measurements.json --output calibration/mapping.json
python -B -m calibration.encoder_mapping validate calibration/mapping.json --expected-cad-sha256 <exact-CAD-SHA256>
python -B -m unittest discover -s calibration -p test_encoder_mapping.py -v
```

`solve` exits 0 for a numerically complete fit (including explicitly synthetic diagnostics), 2 for incomplete/invalid input. `validate` exits 0 only for a measured, complete, internally reproducible object. CLI writes only the explicitly requested output; no device or network calls exist. No external dependency installation is required.

```python
import hashlib
from pathlib import Path
from calibration.encoder_mapping import validate_mapping, model_mapping, validate_ticks

cad_sha = hashlib.sha256(Path(cad_profile_path).read_bytes()).hexdigest()
record = config['encoder_mapping']  # optional object; None means unavailable
if record is not None:
    validate_mapping(record, expected_cad_sha256=cad_sha)
    profile['angle_mapping'] = model_mapping(record)
    q_cad = validate_ticks(record, actual_feedback_ticks)
    # Independent CAD route: CadTcpModel.forward(q_cad)
```

Do not replace `CadToolModel.geometric_to_simulated_ticks` with a physical target API: it still writes `ticks[2] = 4096-ticks[1]` and reports simulation metadata. Main owns adapting physical planning, inverse mapping, limits, metadata and trajectory acceptance. `model_mapping` is the affine conversion only. The composition test compares the resulting existing analytic FK against independent CAD POE at the same synthetic measured-angle envelope, including all four signs and elbow +90; it does not certify hardware.
