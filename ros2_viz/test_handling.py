#!/usr/bin/env python3
"""Isolated end-to-end visualization check using the existing pickup validator.

The test uses the validator's camera-enabled GUI mode with an X11 render context;
physics, material parameters and the validator's controller remain unchanged.
The established level-entry comparison is selected explicitly. Never sends
commands to the user's manual scene. Uses a separate ROS domain and GZ partition.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]


def worker(discovery):
    sys.path.insert(0, str(ROOT/'spear_handling'))
    import validate
    original_popen = subprocess.Popen
    def observed_popen(command, *args, **kwargs):
        if command[:2] == ['gz','sim']:
            command = list(command)
            discovery.write_text(json.dumps(dict(partition=os.environ['GZ_PARTITION'],world=command[-1])))
        return original_popen(command, *args, **kwargs)
    validate.subprocess.Popen = observed_popen
    sys.argv = ['validate.py','--case','A','--entry-angle','0','--no-insertion-preload','--gui','--start-delay','25']
    validate.main()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--worker', type=Path)
    p.add_argument('--duration', type=float, default=180)
    p.add_argument('--domain', type=int, default=43)
    args = p.parse_args()
    if args.worker:
        worker(args.worker)
        return
    # Fail before starting Gazebo if this domain is already in use by our
    # visualization. Keep the existing manual session untouched.
    preflight=(ROOT/'runs'/f'ros2_viz_domain_{args.domain}.lock').open('a')
    try:
        fcntl.flock(preflight,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit(f'ROS domain {args.domain} is in use. Choose --domain with a free ID.')
    preflight.close()
    out = Path(tempfile.mkdtemp(prefix='ros2_viz_handling_', dir=ROOT/'runs'))
    discovery = out/'discovery.json'
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), LIBGL_ALWAYS_SOFTWARE='1',
               __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/50_mesa.json')
    processes, logs = [], []
    def start(name,cmd,environment):
        log=(out/(name+'.log')).open('w')
        logs.append(log)
        process=subprocess.Popen(cmd,cwd=ROOT,env=environment,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append(process)
        return process
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    try:
        validator=start('handling',['/usr/bin/python3',__file__,'--worker',str(discovery)],env)
        deadline=time.monotonic()+30
        while not discovery.exists():
            if validator.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError(f'Validator discovery failed: {out}/handling.log')
            time.sleep(.1)
        data=json.loads(discovery.read_text())
        env['GZ_PARTITION']=data['partition']
        visualization=start('visualization',['bash','ros2_viz/run.sh','--no-rviz'],env)
        time.sleep(5)
        verifier=start('verification',['bash','ros2_viz/verify.sh','--duration',str(args.duration),
            '--require-motion','--require-bale-lift','--output',str(out/'verification.json')],env)
        print(f'Isolated physical pickup + ROS verification. Results: {out}',flush=True)
        while verifier.poll() is None:
            if visualization.poll() is not None:
                raise RuntimeError(f'Visualization stopped; inspect {out}/visualization.log')
            if validator.poll() is not None and validator.returncode != 0:
                raise RuntimeError(f'Pickup validator failed; inspect {out}/handling.log')
            time.sleep(.5)
        report_path=Path(data['world']).parent/'report.json'
        report=json.loads(report_path.read_text()) if report_path.exists() else {}
        checks=json.loads((out/'verification.json').read_text())
        passed=checks['passed'] and report.get('passed',False)
        (out/'result.json').write_text(json.dumps(dict(passed=passed,verification=str(out/'verification.json'),
            physics_report=str(report_path),physics_passed=report.get('passed'),shutdown=report.get('server_exit')),indent=2)+'\n')
        print(f'Passed: {passed}. See {out}/result.json',flush=True)
        if not passed:
            raise SystemExit(1)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
        for process in reversed(processes):
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM)
                process.wait(timeout=5)
        for log in logs:
            log.close()


if __name__=='__main__':
    main()
