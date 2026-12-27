"""Verify recorded traction batches changed only the intended wheel parameters."""
import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


p = argparse.ArgumentParser()
p.add_argument('directory', type=Path)
args = p.parse_args()
directory = args.directory.resolve()
config = json.loads((directory / 'experiments.json').read_text())
reference = directory / f'baseline_seed{config["seeds"][0]}' / 'generated'
baseline = ET.parse(reference / 'robot.sdf')
inputs, records = {}, []
for condition in config['conditions']:
    for seed in config['seeds']:
        generated = directory / f'{condition["name"]}_seed{seed}' / 'generated'
        checks = {}
        try:
            launch = json.loads((generated / 'launch_config.json').read_text())
            expected = condition.get('wheel_friction')
            checks['launch_matches_treatment'] = (launch['seed'] == seed and
                launch['wheel_friction'] == expected and launch['lidar_stddev'] == .01 and
                launch['obstacles'] == 0 and launch['mode'] == 'navigation')
            tree = ET.parse(generated / 'robot.sdf')
            coefficients = []
            for name in ('wheel_left_link', 'wheel_right_link'):
                for key in ('mu', 'mu2'):
                    path = f"model/link[@name='{name}']/collision/surface/friction/ode/{key}"
                    value, nominal = tree.find(path), baseline.find(path)
                    coefficients.append(float(value.text) == (float(nominal.text) if expected is None else expected))
                    value.text = nominal.text
            checks['wheel_coefficients_match'] = all(coefficients)
            checks['all_other_robot_fields_unchanged'] = ET.tostring(tree.getroot()) == ET.tostring(baseline.getroot())
            for leaf in ('warehouse.sdf', 'nav2.yaml', 'bridge.yaml'):
                checks[leaf + '_unchanged'] = sha(generated / leaf) == sha(reference / leaf)
            for path in sorted(generated.glob('*')):
                if path.is_file():
                    inputs[str(path.relative_to(directory))] = sha(path)
        except (OSError, ValueError, AttributeError) as exc:
            checks['error'] = str(exc)
        records.append(dict(condition=condition['name'], seed=seed, checks=checks,
                            passed=bool(checks) and all(v is True for v in checks.values())))
report = dict(passed=all(r['passed'] for r in records), trials=records,
              script_sha256=sha(Path(__file__)), inputs_sha256=inputs)
(directory / 'treatment_audit.json').write_text(json.dumps(report, indent=2))
print(json.dumps(dict(passed=report['passed'], trials=len(records))))
raise SystemExit(0 if report['passed'] else 1)
