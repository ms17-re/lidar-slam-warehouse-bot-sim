"""Back up an actual running SLAM Toolbox pose graph; never overwrite a backup."""
import argparse
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from slam_toolbox.srv import SerializePoseGraph

parser = argparse.ArgumentParser()
parser.add_argument('prefix', type=Path)
args = parser.parse_args()
prefix = args.prefix.resolve()
for suffix in ('.posegraph', '.data'):
    if Path(str(prefix) + suffix).exists():
        parser.error(f'Backup already exists: {prefix}{suffix}')
prefix.parent.mkdir(parents=True, exist_ok=True)
rclpy.init()
node = Node('warehouse_posegraph_backup', parameter_overrides=[Parameter('use_sim_time', value=True)])
try:
    client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    if not client.wait_for_service(timeout_sec=10):
        raise RuntimeError('SLAM Toolbox serialization service unavailable; keep mapping running')
    request = SerializePoseGraph.Request()
    request.filename = str(prefix)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=30)
    if not future.done() or future.result() is None or future.result().result != 0:
        raise RuntimeError('SLAM pose-graph backup failed or timed out')
    for suffix in ('.posegraph', '.data'):
        path = Path(str(prefix) + suffix)
        if not path.is_file() or not path.stat().st_size:
            raise RuntimeError(f'Expected nonempty backup file missing: {path}')
    print(f'SLAM pose graph backed up to {prefix}.posegraph and {prefix}.data')
    print('Restoring a mapping session requires a separately validated deserialize workflow.')
finally:
    node.destroy_node()
    rclpy.try_shutdown()
