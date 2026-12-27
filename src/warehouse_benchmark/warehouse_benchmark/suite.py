"""Serial trials in isolated transport domains with complete process restarts."""
import argparse
import hashlib
import json
import os
import platform
import signal
import subprocess
import time
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory as share
from warehouse_benchmark.assets import make_world, instrument_robot


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stop_group(process):
    if process is None:
        return
    # Signal descendants even if the group's leader has already exited.
    for sig, timeout in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        # ROS launch normally waits for descendants; kill remaining group on next pass.
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            break


def main():
    own = Path(share('warehouse_benchmark'))
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', required=True, type=Path)
    parser.add_argument('--mission', type=Path, default=own / 'config/mission.json')
    parser.add_argument('--experiments', type=Path, default=own / 'config/experiments.json')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--baseline-only', action='store_true')
    parser.add_argument('--domain', type=int, default=86)
    args = parser.parse_args()
    if platform.system() != 'Linux' or os.environ.get('ROS_DISTRO') != 'jazzy':
        parser.error('Run in Ubuntu 24.04 with ROS_DISTRO=jazzy')
    os_release = Path('/etc/os-release').read_text()
    if 'VERSION_ID="24.04"' not in os_release or 'ID=ubuntu' not in os_release:
        parser.error('This benchmark pins Ubuntu 24.04')
    if not 0 <= args.domain <= 101:
        parser.error('Use a ROS domain in 0..101')
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    config = json.loads(args.experiments.read_text())
    mission = json.loads(args.mission.read_text())
    seeds = config['seeds']
    if len(set(seeds)) != len(seeds) or len(seeds) < 3:
        parser.error('Use at least three distinct trial seeds')
    conditions = config['conditions']
    if conditions[0] != dict(name='baseline', lidar_stddev=0.01, obstacles=0):
        parser.error('First condition must be the nominal baseline')
    names = [c['name'] for c in conditions]
    if len(set(names)) != len(names) or any(not n.replace('_', '').isalnum() for n in names):
        parser.error('Condition names must be unique alphanumeric identifiers')
    # Map registration records a manually checked fixed alignment, never a fitted trajectory.
    args.map = args.map.resolve()
    registration = json.loads(Path(str(args.map) + '.metadata.json').read_text())
    map_yaml = yaml.safe_load(args.map.read_text())
    image = (args.map.parent / map_yaml['image']).resolve()
    if (registration['map_origin_world'] != mission['map_origin_world'] or
            not registration['alignment_verified'] or
            registration['yaml_sha256'] != digest(args.map) or
            registration['image_sha256'] != digest(image)):
        parser.error('Map registration does not match map bytes or mission alignment')
    archive = args.output / 'reference_map'
    archive.mkdir()
    make_world(own / 'worlds/layout.json', archive / 'reference_world.sdf', 0,
               registration['mapping_config']['seed'])
    instrument_robot(Path(share('nav2_minimal_tb3_sim')) / 'urdf/gz_waffle.sdf.xacro',
                     archive / 'reference_robot.sdf', 0.01)
    if (digest(archive / 'reference_world.sdf') != registration['world_sha256'] or
            digest(archive / 'reference_robot.sdf') != registration['robot_sha256']):
        parser.error('Nominal world/robot changed since mapping. Revalidate and rebuild the reference map.')
    (archive / image.name).write_bytes(image.read_bytes())
    map_yaml['image'] = image.name
    saved_map = archive / 'warehouse.yaml'
    saved_map.write_text(yaml.safe_dump(map_yaml))
    (archive / 'registration.json').write_text(json.dumps(registration, indent=2))
    (args.output / 'mission.json').write_text(json.dumps(mission, indent=2))
    (args.output / 'experiments.json').write_text(json.dumps(config, indent=2))
    versions = subprocess.check_output(['dpkg-query', '-W', '-f=${Package}\t${Version}\n'], text=True)
    (args.output / 'packages.lock.tsv').write_text(versions)
    inputs = {}
    for pkg in ('warehouse_benchmark', 'nav2_bringup', 'nav2_minimal_tb3_sim', 'slam_toolbox'):
        directory = Path(share(pkg))
        for path in directory.rglob('*'):
            if path.is_file() and path.suffix in ('.py', '.yaml', '.json', '.xacro', '.urdf', '.xml'):
                inputs[f'{pkg}/{path.relative_to(directory)}'] = digest(path)
    # Include installed Python implementation, not just package share files.
    for path in Path(__file__).parent.glob('*.py'):
        inputs['implementation/' + path.name] = digest(path)
    manifest = dict(platform=platform.platform(), os_release=os_release,
                    machine=platform.machine(), cpu=platform.processor(), cpu_count=os.cpu_count(),
                    memory=Path('/proc/meminfo').read_text().splitlines()[0],
                    python=platform.python_version(), inputs_sha256=inputs,
                    original_map_sha256=digest(args.map), original_image_sha256=digest(image),
                    mission_sha256=digest(args.mission), config_sha256=digest(args.experiments),
                    environment={k: os.environ.get(k) for k in ('ROS_DISTRO', 'RMW_IMPLEMENTATION',
                                 'GALLIUM_DRIVER', 'LIBGL_ALWAYS_SOFTWARE', 'MESA_GL_VERSION_OVERRIDE')},
                    gazebo_version=subprocess.check_output(['gz', 'sim', '--versions'], text=True))
    (args.output / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    for condition in conditions:
        if args.baseline_only and condition['name'] != 'baseline':
            break
        reports = []
        for seed in seeds:
            trial = args.output / f"{condition['name']}_seed{seed}"
            trial.mkdir()
            env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
                       GZ_PARTITION=f'warehouse_{args.output.name}_{condition["name"]}_{seed}')
            spec = dict(condition=condition, seed=seed, ros_domain_id=args.domain,
                        gz_partition=env['GZ_PARTITION'])
            (trial / 'trial.json').write_text(json.dumps(spec, indent=2))
            launch = bag = runner = None
            with (trial / 'launch.log').open('w') as launch_log, (trial / 'bag.log').open('w') as bag_log, (trial / 'mission.log').open('w') as run_log:
                try:
                    launch = subprocess.Popen([
                        'ros2', 'launch', 'warehouse_benchmark', 'warehouse.launch.py',
                        'mode:=navigation', f'map:={saved_map}', 'gui:=false', 'rviz:=false',
                        f'seed:={seed}', f'lidar_stddev:={condition["lidar_stddev"]}',
                        f'wheel_friction:={condition.get("wheel_friction", "nominal")}',
                        f'obstacles:={condition["obstacles"]}', f'artifact_dir:={trial / "generated"}'],
                        env=env, stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
                    bag = subprocess.Popen(['ros2', 'bag', 'record', '--use-sim-time', '--include-hidden-topics',
                                            '--qos-profile-overrides-path', str(own / 'config/bag_qos.yaml'),
                                            '-o', str(trial / 'bag'),
                                            '/clock', '/tf', '/tf_static', '/scan', '/odom', '/cmd_vel',
                                            '/amcl_pose', '/map', '/initialpose', '/benchmark/ground_truth',
                                            '/benchmark/contacts', '/navigate_to_pose/_action/status'],
                                           env=env, stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True)
                    runner = subprocess.Popen(['ros2', 'run', 'warehouse_benchmark', 'mission',
                                               '--mission', str(args.output / 'mission.json'), '--output', str(trial)],
                                              env=env, stdout=run_log, stderr=subprocess.STDOUT, start_new_session=True)
                    runner.wait(timeout=3000)
                    if not (trial / 'result.json').exists():
                        raise RuntimeError('Mission process exited without a result')
                    report = json.loads((trial / 'result.json').read_text())
                    if bag.poll() is not None:
                        report.update(valid=False, error='rosbag recorder exited during trial')
                    if launch.poll() is not None:
                        report.update(valid=False, error='launch process exited during trial')
                    (trial / 'result.json').write_text(json.dumps(report, indent=2))
                    reports.append(report)
                except Exception as exc:
                    (trial / 'infrastructure_error.json').write_text(json.dumps({'error': str(exc)}))
                    raise
                finally:
                    stop_group(runner)
                    stop_group(bag)
                    stop_group(launch)
            print(f'{condition["name"]} seed {seed}: valid={report["valid"]} success={report["success"]}', flush=True)
        if condition['name'] == 'baseline' and not all(r['valid'] and r['success'] and r.get('localization_valid') and r.get('path_valid') for r in reports):
            raise SystemExit('Baseline gate failed. Inspect logs and stabilize it before degraded trials.')


if __name__ == '__main__':
    main()
