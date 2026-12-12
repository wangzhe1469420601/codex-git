"""Create a local dev14 tool configuration, without connecting any device."""
import argparse
import copy
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT.parent / 'angle_control_20261211'
sys.path.insert(0, str(APP))
from app.model import load_config, save_config, TOOL_RUNTIME, TOOL_IDENTITY
from app.measured_tool import load_measured_tool_model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=APP/'config/arm.json')
    parser.add_argument('--mapping', type=Path)
    parser.add_argument('--output', type=Path, default=APP/'config/tool-trajectory.json')
    args = parser.parse_args()
    config = copy.deepcopy(load_config(args.source))
    config.update(runtime_profile=TOOL_RUNTIME, identity=TOOL_IDENTITY, encoder_mapping=None)
    if args.mapping:
        config['encoder_mapping'] = json.loads(args.mapping.read_text(encoding='utf-8'))
        load_measured_tool_model(config)
    save_config(args.output, config)
    print(json.dumps(dict(output=str(args.output), runtime_profile=TOOL_RUNTIME,
                         measured_mapping_loaded=config['encoder_mapping'] is not None,
                         device_access=False)))


if __name__ == '__main__':
    main()
