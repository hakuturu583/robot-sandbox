# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Helpers for the container end-to-end tests (host side, needs docker + images).

Stack brings the example robot sandbox up with `openshell-robot up` using a copy of
config/runtime.yaml with test hooks (results directory, go/stream flags), and offers
trusted-side probes executed inside the robot-control container.
"""

import json
import os
import pathlib
import shutil
import subprocess
import time

import yaml

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parent.parent
REPO = PKG.parent.parent.parent
CLI = os.environ.get('RSB_CLI', str(REPO / 'openshell-robot/target/debug/openshell-robot'))
CONFIG = PKG / 'config' / 'runtime.yaml'
REGISTRY = 'ghcr.io/hakuturu583/robot-sandbox'


def image(name):
    """Full name of an example image (published on GHCR, or built locally with that name)."""
    return f'{REGISTRY}/{name}'


QUERY = r'''
import json, sys, rclpy
from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray
rclpy.init(); n = rclpy.create_node("rsb_e2e_query"); out = {}
c = n.create_client(ListControllers, "/controller_manager/list_controllers")
if c.wait_for_service(timeout_sec=5.0):
    f = c.call_async(ListControllers.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=5.0)
    if f.done(): out["controllers"] = {x.name: x.state for x in f.result().controller}
got = []
n.create_subscription(DiagnosticArray, "/safety_controller/status",
    lambda m: got.append({v.key: v.value for v in m.status[0].values}), 10)
import time; end = time.time() + 3.0
while not got and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
out["safety"] = got[-1] if got else None
print(json.dumps(out))
'''


def sh(cmd, check=True, timeout=120, **kw):
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, **kw)
    if check and r.returncode != 0:
        raise RuntimeError(f'{cmd}: {r.returncode}\n{r.stdout}\n{r.stderr}')
    return r


class Stack:

    def __init__(self, workdir, name='openarm-e2e', network='none', env=None, config=CONFIG,
                 tweak=None):
        self.work = pathlib.Path(workdir)
        self.results = self.work / 'results'
        self.results.mkdir(parents=True, exist_ok=True)
        os.chmod(self.results, 0o777)
        cfg = yaml.safe_load(pathlib.Path(config).read_text())
        cfg['name'] = name
        cfg['application']['network'] = network
        cfg['application']['volumes'] = [f'{self.results}:/results']
        cfg['application']['environment'].update(
            {'RSB_RESULTS': '/results/agent.jsonl', 'RSB_CONTROL_DIR': '/results', **(env or {})})
        if tweak:
            tweak(cfg, self)
        self.config = self.work / 'runtime.yaml'
        self.config.write_text(yaml.safe_dump(cfg, sort_keys=False))
        self.state = self.work / 'state'
        self.project = f'rsb-{name}'

    # ------------------------------------------------------------------ lifecycle
    def up(self, timeout=300):
        t0 = time.monotonic()
        sh([CLI, 'up', str(self.config), '--state-dir', str(self.state), '--timeout',
            str(timeout)], timeout=timeout + 60)
        return time.monotonic() - t0

    def down(self):
        # Keep the containers' logs with the results (diagnosis of failed runs).
        logs = self.results / 'logs'
        for service in ('robot-control', 'robot-bridge', 'application'):
            r = sh(['docker', 'logs', self.container(service)], check=False)
            if r.returncode == 0:
                logs.mkdir(exist_ok=True)
                (logs / f'{service}.log').write_text(r.stdout + r.stderr)
        sh([CLI, 'down', str(self.config), '--state-dir', str(self.state)], check=False,
           timeout=120)

    def status(self):
        r = sh([CLI, 'status', str(self.config), '--state-dir', str(self.state)])
        return {ln.split()[0]: ln.split()[1:] for ln in r.stdout.splitlines() if ln.strip()}

    def compose(self, *args, check=True):
        return sh(['docker', 'compose', '-p', self.project, '-f',
                   str(self.state / self.config_name() / 'compose.yaml'), *args], check=check)

    def config_name(self):
        return yaml.safe_load(self.config.read_text())['name']

    def container(self, service):
        return f'{self.project}-{service}-1'

    # ------------------------------------------------------------------ probes
    def exec(self, service, *cmd, check=True, input=None, timeout=60):
        return sh(['docker', 'exec', '-i', self.container(service), *cmd], check=check,
                  input=input, timeout=timeout)

    def ros(self, *cmd, check=True, input=None, timeout=60):
        """Run a command in the trusted control container with ROS sourced."""
        return self.exec('robot-control', '/opt/rsb/entrypoint.sh', *cmd, check=check,
                         input=input, timeout=timeout)

    def query(self):
        r = self.ros('python3', '-', input=QUERY, timeout=60)
        return json.loads(r.stdout.strip().splitlines()[-1])

    def reset_safe_stop(self):
        return self.ros('ros2', 'service', 'call', '/safety_controller/reset_safe_stop',
                        'std_srvs/srv/Trigger', timeout=60)

    def start_recorder(self, seconds):
        script = (HERE / 'recorder.py').read_text()
        return subprocess.Popen(
            ['docker', 'exec', '-i', self.container('robot-control'), '/opt/rsb/entrypoint.sh',
             'python3', '-', '/tmp/rec.jsonl', str(seconds)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
        ), script

    def recording(self):
        r = self.exec('robot-control', 'cat', '/tmp/rec.jsonl')
        return [json.loads(ln) for ln in r.stdout.splitlines() if ln.strip()]

    def flag(self, name):
        (self.results / name).write_text('1')

    def agent_events(self):
        p = self.results / 'agent.jsonl'
        if not p.exists():
            return []
        return [json.loads(ln) for ln in p.read_text().splitlines() if ln.strip()]

    def wait_event(self, event, timeout=60):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for e in self.agent_events():
                if e['event'] == event:
                    return e
            time.sleep(0.2)
        raise TimeoutError(f'agent event {event} not seen; got '
                           f'{[e["event"] for e in self.agent_events()]}')

    def logs(self, service):
        return sh(['docker', 'logs', self.container(service)], check=False).stdout + \
            sh(['docker', 'logs', self.container(service)], check=False).stderr

    def pid(self, service):
        return int(sh(['docker', 'inspect', '-f', '{{.State.Pid}}', self.container(service)])
                   .stdout.strip())

    def ip(self, service):
        return sh(['docker', 'inspect', '-f',
                   '{{range .NetworkSettings.Networks}}{{.IPAddress}} {{end}}',
                   self.container(service)]).stdout.split()


def require_docker():
    import pytest
    if shutil.which('docker') is None or sh(['docker', 'info'], check=False).returncode != 0:
        pytest.skip('docker not available')
    for img in (image('openarm-robotics:jazzy'), image('openarm-application:latest')):
        if sh(['docker', 'image', 'inspect', img], check=False).returncode != 0:
            pytest.skip(f'image {img} not built (see README)')
    if not os.path.exists(CLI):
        pytest.skip(f'{CLI} not built (cargo build in openshell-robot)')
