#!/usr/bin/env bash
# Read-only diagnostics for the exploration extension.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
uname -a
cat /etc/os-release
ros2 pkg prefix nav2_bringup
gz sim --versions
python3 - <<'PY'
import importlib
import json
import subprocess
from pathlib import Path
versions = {}
for name in ('rclpy', 'numpy', 'scipy', 'torch', 'matplotlib', 'PIL'):
    try:
        module = importlib.import_module(name)
        versions[name] = getattr(module, '__version__', 'available')
    except ImportError:
        versions[name] = 'missing'
print(json.dumps(versions, indent=2))
print(Path('/proc/meminfo').read_text().splitlines()[0])
for line in subprocess.check_output(['ps', '-eo', 'pid,args'], text=True).splitlines():
    if any(s in line for s in ('warehouse.launch.py', '/lib/warehouse_benchmark/suite', 'gz sim -r')):
        print(line)
PY
