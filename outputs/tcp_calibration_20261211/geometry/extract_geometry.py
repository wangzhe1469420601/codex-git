"""Offline STEP extraction; writes only beside this script; no device I/O."""
from pathlib import Path
import ast
import hashlib
import json
import math
import sys
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

OUT = Path(__file__).resolve().parent
WORK = OUT / 'work'
LEGACY = Path('D:/arms-worktrees/gripper-cad-01a2645c/outputs/gripper_cad_20261211')
DELIVERY = Path('D:/codex/机械臂/交付CAD/RoArm-M2-S_Gripper-A_双侧安装_2026-12-11')
SOURCE = Path('D:/codex/机械臂/官方CAD/微雪-RoArm-M2-Gripper-A-2026-12-11')


def dump(name, data):
    folder = WORK if name.endswith('_features.json') else OUT
    folder.mkdir(exist_ok=True)
    (folder / name).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8', newline='\n')


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1048576), b''):
            h.update(block)
    return h.hexdigest()


def legacy_reader():
    # Reuse original definitions verbatim, excluding module assignments and
    # executable statements: original import would mkdir its old work directory.
    path = LEGACY / 'cad_common.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    tree.body = [node for node in tree.body if isinstance(node, (ast.Import, ast.ImportFrom, ast.FunctionDef))]
    namespace = {'__name__': 'legacy_reader_readonly'}
    exec(compile(tree, str(path), 'exec'), namespace)
    return namespace


HELP = legacy_reader()
read_assembly, bounds, volume = [HELP[key] for key in ('read_assembly', 'bounds', 'volume')]


def xyz(point):
    return [point.X(), point.Y(), point.Z()]


def surfaces(shape):
    result = {'cylinders': [], 'planes': []}
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    index = 0
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        adaptor = BRepAdaptor_Surface(face)
        props = GProp_GProps()
        if adaptor.GetType() in (GeomAbs_Cylinder, GeomAbs_Plane):
            BRepGProp.SurfaceProperties_s(face, props)
            row = {'face_index': index, 'area_mm2': props.Mass(), 'centroid_mm': xyz(props.CentreOfMass()), 'bounds_mm': bounds(face)}
            if adaptor.GetType() == GeomAbs_Cylinder:
                cylinder = adaptor.Cylinder()
                row.update(radius_mm=cylinder.Radius(), origin_mm=xyz(cylinder.Location()), axis=xyz(cylinder.Axis().Direction()))
                result['cylinders'].append(row)
            else:
                plane = adaptor.Plane()
                row.update(origin_mm=xyz(plane.Location()), normal=xyz(plane.Axis().Direction()))
                result['planes'].append(row)
        index += 1
        explorer.Next()
    return result


def solids(shape):
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    result = []
    while explorer.More():
        result.append(TopoDS.Solid_s(explorer.Current()))
        explorer.Next()
    return result


def main():
    source = next(SOURCE.rglob('Gripper-A_*.step'))
    files = {'source_gripper': source, 'delivered_assembly': DELIVERY / 'RoArm-M2-S_Gripper-A_带基座总装.step', 'delivered_detail': DELIVERY / 'RoArm-M2-S_Gripper-A_末端连接详图.step', 'legacy_reader': LEGACY / 'cad_common.py', 'legacy_build': LEGACY / 'build_assembly.py', 'legacy_report': DELIVERY / 'assembly-verification.json'}
    provenance = {key: {'path': str(path), 'sha256': sha(path)} for key, path in files.items()}
    dump('provenance.json', provenance)
    _, _, items = read_assembly(source)
    inventory = []
    for i, item in enumerate(items):
        row = {'index': i, **{k: v for k, v in item.items() if k != 'shape'}}
        row.update(surfaces(item['shape']))
        inventory.append(row)
    dump('source_gripper_features.json', inventory)
    print('Source gripper extracted: ' + str(len(items)), flush=True)
    summaries = {}
    for key in ('delivered_detail', 'delivered_assembly'):
        _, _, assembly = read_assembly(files[key])
        rows = []
        for item in assembly:
            row = {k: v for k, v in item.items() if k != 'shape'}
            part_solids = solids(item['shape'])
            row['solid_count'] = len(part_solids)
            if 'Gripper-A_original' in item['name'] or 'output_horns' in item['name']:
                row['solids'] = [{'solid_index': i, 'bounds_mm': bounds(s), 'volume_mm3': volume(s), **surfaces(s)} for i, s in enumerate(part_solids)]
            rows.append(row)
        summaries[key] = rows
        dump(key + '_features.json', rows)
        print(key + ' extracted: ' + str([(r['name'], r['solid_count']) for r in rows]), flush=True)
    dump('readback_summary.json', {key: [{k: v for k, v in r.items() if k != 'solids'} for r in rows] for key, rows in summaries.items()})


if __name__ == '__main__':
    main()
