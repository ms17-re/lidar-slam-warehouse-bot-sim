"""Portable syntax / data validation; does not imply a successful ROS launch."""
import ast
import json
import importlib.util
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(__file__).resolve().parents[1]
files = list((root / 'src').rglob('*.py')) + list((root / 'scripts').glob('*.py')) + list((root / 'tests').glob('*.py'))
for path in files:
    ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
for path in (root / 'src').rglob('*.json'):
    json.loads(path.read_text(encoding='utf-8'))
ET.parse(root / 'src/warehouse_benchmark/package.xml')
print(f'Parsed {len(files)} Python files, configuration JSON and ROS package XML.')
for module in ('yaml', 'matplotlib'):
    available = importlib.util.find_spec(module) is not None
    print(f'Optional local check dependency {module}: {available}')
    if module == 'yaml' and available:
        import yaml
        for pattern in ('*.yaml', '*.rviz'):
            for path in (root / 'src').rglob(pattern):
                yaml.safe_load(path.read_text())
print('ROS imports, launch interfaces and simulator behavior require Ubuntu 24.04 integration checks.')
