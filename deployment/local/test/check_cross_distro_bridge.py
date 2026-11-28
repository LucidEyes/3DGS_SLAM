"""Local Jazzy/Humble Zenoh test in isolated DDS domains 85/86.

Run: python3 deployment/local/test/check_cross_distro_bridge.py
Requires native Jazzy with CycloneDDS and the project Humble Conda environment.
"""
import os, json, subprocess, time, socket
from pathlib import Path
root = Path(__file__).resolve().parents[3]
work = root / '.deployment/cross-distro-bridge-test'
work.mkdir(parents=True, exist_ok=True)
env = dict(os.environ, RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI=f'file://{root}/deployment/shared/config/cyclonedds.xml', RUST_LOG='info', TOKIO_WORKER_THREADS='2', ROS_LOG_DIR=str(work / 'ros-logs'))
for key in ['ROS_DISCOVERY_SERVER', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS', 'PYTHONPATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'LD_LIBRARY_PATH', 'COLCON_PREFIX_PATH']:
    env.pop(key, None)
procs = []
handles = []
try:
    for domain, mode in [(85, 'router'), (86, 'client')]:
        config = {'mode': mode, 'scouting': {'multicast': {'enabled': False}}, 'plugins': {'ros2dds': {'domain': domain, 'ros_localhost_only': False}}}
        config['listen' if mode == 'router' else 'connect'] = {'endpoints': ['tcp/127.0.0.1:17548']}
        path = work / f'{domain}.json'
        path.write_text(json.dumps(config))
        log = (work / f'bridge-{domain}.log').open('w')
        handles.append(log)
        procs.append(subprocess.Popen([str(root / '.deployment/bin/zenoh-bridge-ros2dds'), '-c', str(path)], env=dict(env, ROS_DOMAIN_ID=str(domain), ROS_DISTRO='jazzy' if domain == 85 else 'humble'), stdout=log, stderr=subprocess.STDOUT))
        if mode == 'router':
            for _ in range(40):
                try:
                    with socket.create_connection(('127.0.0.1', 17548), timeout=0.1):
                        break
                except OSError:
                    time.sleep(0.1)
    time.sleep(1)
    jobs = []
    for domain, remote, setup, python in [(85, 86, '/opt/ros/jazzy/setup.bash', '/usr/bin/python3'), (86, 85, str(root / 'deployment/server/env/activate.sh'), 'python')]:
        cmd = ['/bin/bash', '-c', 'source "$1" && exec "$2" "$3" --worker "$4" "$5"', 'cross-distro-probe', setup, python, str(root / 'deployment/shared/test/check_bridge.py'), str(domain), str(remote)]
        p = subprocess.Popen(cmd, env=dict(env, ROS_DOMAIN_ID=str(domain), ROS_DISTRO='jazzy' if domain == 85 else 'humble'), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        procs.append(p)
        jobs.append((domain, p))
    failed = False
    for domain, p in jobs:
        out, _ = p.communicate(timeout=45)
        failed |= p.returncode != 0
        print(f'Domain {domain}, exit={p.returncode}\n{out}', flush=True)
finally:
    for p in reversed(procs):
        if p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
    for h in handles:
        h.close()
print('Jazzy <-> Humble bridge check', 'FAILED' if failed else 'PASSED')
print('Logs:', work)
raise SystemExit(1 if failed else 0)
