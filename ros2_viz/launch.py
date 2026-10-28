#!/usr/bin/env python3
"""Supervise visualization processes only; never starts/stops Gazebo."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--world', default='tractor_world')
    p.add_argument('--no-rviz', action='store_true')
    p.add_argument('--rgb-topic')
    p.add_argument('--depth-topic')
    args = p.parse_args()
    import rclpy
    from ament_index_python.packages import get_package_prefix
    bridge = Path(get_package_prefix('ros_gz_bridge'))/'lib/ros_gz_bridge/parameter_bridge'
    rviz = Path(get_package_prefix('rviz2'))/'lib/rviz2/rviz2'
    # Avoid two sidecars, clocks or TF authorities on the same ROS domain.
    lock_path = ROOT/'runs'/f'ros2_viz_domain_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock'
    lock_path.parent.mkdir(exist_ok=True)
    lock = lock_path.open('w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Visualization already running in this ROS_DOMAIN_ID.')
    output = Path(tempfile.mkdtemp(prefix='ros2_viz_', dir=ROOT/'runs'))
    template = (ROOT/'ros2_viz/config/bridge.yaml').read_text()
    config = output/'bridge.yaml'
    config.write_text(template.replace('@WORLD@', args.world))
    processes, logs = [], []
    stopping = False
    def stop(*_):
        nonlocal stopping
        stopping = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    def start(name, command):
        log = (output/(name+'.log')).open('w')
        logs.append(log)
        processes.append((name, subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                                  start_new_session=True)))
    try:
        observer_cmd=['/usr/bin/python3', 'ros2_viz/gazebo_observer.py', '--world', args.world, '--output', str(output)]
        for kind in ('rgb','depth'):
            topic=getattr(args,kind+'_topic')
            if topic:
                observer_cmd.extend(['--'+kind+'-topic',topic])
        start('observer', observer_cmd)
        deadline = time.monotonic()+25
        while not (output/'manifest.json').exists():
            if stopping or processes[0][1].poll() is not None or time.monotonic()>deadline:
                raise RuntimeError(f'Gazebo discovery failed. Read {output}/observer.log')
            time.sleep(.1)
        start('bridge', [str(bridge), '--ros-args', '-p', f'config_file:={config}', '-p', 'use_sim_time:=true'])
        start('semantic', ['/usr/bin/python3', 'ros2_viz/semantic_node.py', '--ros-args', '-p', 'use_sim_time:=true'])
        if not args.no_rviz:
            start('rviz', [str(rviz), '-d', str(ROOT/'ros2_viz/config/bale_ground_truth.rviz'),
                           '--ros-args', '-p', 'use_sim_time:=true'])
        print(f'Ground-truth visualization: GZ_PARTITION={os.environ.get("GZ_PARTITION")} '
              f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}\nLogs: {output}\nCtrl-C stops visualization only.', flush=True)
        while not stopping:
            for name, process in processes:
                if process.poll() is not None:
                    if name == 'rviz' and process.returncode == 0:
                        stopping = True
                        break
                    raise RuntimeError(f'{name} exited ({process.returncode}). Read {output}/{name}.log')
            time.sleep(.2)
    finally:
        for _, process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for _, process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for log in logs:
            log.close()


if __name__ == '__main__':
    main()
