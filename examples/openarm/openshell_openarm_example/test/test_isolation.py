# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Isolation tests (containers): what the untrusted Application Sandbox can NOT do.

Run with tests/run_e2e.sh. Probes are executed *inside* the application container.
"""

import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'e2e'))
from support import require_docker, sh, Stack  # noqa: E402

PROBE_NET = r'''
import socket, sys, os
target = sys.argv[1]
print("ifaces", sorted(os.listdir("/sys/class/net")))
res = {}
for port in (7400, 7410, 7411, 6013, 53290):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM); s.settimeout(1.0)
    try:
        s.connect((target, port)); res[port] = "open"
    except OSError as e:
        res[port] = type(e).__name__ + ":" + str(e.errno)
    s.close()
u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    u.sendto(b"RTPS\x02\x03", (target, 7400)); res["udp"] = "sent"
except OSError as e:
    res["udp"] = "error:" + str(e.errno)
print("tcp", res)
# Listen for DDS discovery (SPDP) multicast announcements of the robot's participants.
m = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
m.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
got = 0
try:
    m.bind(("", 7400))
    import struct
    m.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                 struct.pack("4sl", socket.inet_aton("239.255.0.1"), socket.INADDR_ANY))
    m.settimeout(0.5)
    import time; end = time.time() + 4
    while time.time() < end:
        try:
            m.recv(65535); got += 1
        except socket.timeout:
            pass
    print("spdp_packets", got)
except OSError as e:
    print("spdp_join_failed", e.errno)
'''

PROBE_LINK = r'''
import json, socket, struct, time
from rsb_dora import link, schemas
import pyarrow as pa
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM); s.connect("/run/rsb-link/link.sock")
# 1) not allow-listed ids (controller manager / arbitrary topic names)
for mid in ("controller_manager", "switch_controller", "_arm_controller_joint_trajectory"):
    s.sendall(link.encode(mid, pa.array([1])))
# 2) allow-listed id, oversized payload (max_bytes 65536)
s.sendall(link.encode("right_arm_trajectory", pa.array([list(range(100000))])))
# 3) flood: rate limit (max_rate_hz 100, burst 20)
f = link.encode("right_arm_trajectory", pa.array([0]))
for _ in range(300):
    s.sendall(f)
# link-level rejections are acknowledged back to the sender
s.settimeout(0.5)
acks = []
try:
    while len(acks) < 50:
        mid, payload = link.read_frame(s, 1 << 22)
        if mid == "command_ack":
            acks.append(link.decode_payload(payload).to_pylist()[0])
except (OSError, ValueError, ConnectionError):
    pass
print("ACKS", json.dumps(sorted({(a["stage"], a["reason"].split(":")[0]) for a in acks})))
'''


@pytest.fixture(scope='module')
def stack(tmp_path_factory):
    require_docker()
    s = Stack(tmp_path_factory.mktemp('iso'), name='openarm-iso', network='egress')
    s.down()
    s.up()
    yield s
    s.down()


def app(stack, *cmd, **kw):
    return stack.exec('application', *cmd, **kw)


def test_no_route_to_ros2_network(stack):
    target = stack.ip('robot-control')[0]
    out = app(stack, 'python3', '-', target, input=PROBE_NET, timeout=60).stdout
    print(out)
    tcp = [ln for ln in out.splitlines() if ln.startswith('tcp')][0]
    assert 'open' not in tcp, f'application reached the ROS 2 sandbox: {tcp}'
    spdp = [ln for ln in out.splitlines() if ln.startswith('spdp')][0]
    assert spdp == 'spdp_packets 0' or spdp.startswith('spdp_join_failed'), spdp
    # the application is not attached to the internal ROS network at all
    nets = sh(['docker', 'inspect', '-f', '{{range $k, $v := .NetworkSettings.Networks}}{{$k}} {{end}}',
               stack.container('application')]).stdout.split()
    assert not any(n.endswith('_ros') for n in nets), nets


def test_no_devices_no_capabilities(stack):
    out = app(stack, 'sh', '-c', 'ls /dev; grep -E "CapEff|CapPrm|NoNewPrivs" /proc/self/status').stdout
    devs = set(out.split())
    for bad in ('agnocast', 'ttyACM0', 'ttyUSB0', 'can0', 'nvidia0', 'mem', 'kmem'):
        assert bad not in devs
    assert 'CapEff:\t0000000000000000' in out
    assert 'NoNewPrivs:\t1' in out


def test_no_docker_socket(stack):
    r = app(stack, 'sh', '-c', 'ls -la /var/run/docker.sock /run/docker.sock 2>&1; '
            'python3 -c "import socket; s=socket.socket(socket.AF_UNIX); '
            's.connect(\'/var/run/docker.sock\')"', check=False)
    assert r.returncode != 0
    assert 'No such file' in r.stdout + r.stderr


def test_read_only_rootfs(stack):
    r = app(stack, 'sh', '-c', 'touch /opt/rsb/x', check=False)
    assert r.returncode != 0


def test_ipc_namespace_separate_from_ros_sandbox(stack):
    ns = {}
    for svc in ('application', 'robot-control', 'robot-bridge'):
        ns[svc] = os.readlink(f'/proc/{stack.pid(svc)}/ns/ipc')
    assert ns['application'] != ns['robot-control']
    assert ns['robot-bridge'] == ns['robot-control'], 'ROS 2 sandbox shares one IPC namespace'
    netns = {svc: os.readlink(f'/proc/{stack.pid(svc)}/ns/net')
             for svc in ('application', 'robot-control', 'robot-bridge')}
    assert netns['application'] != netns['robot-control']
    assert netns['robot-bridge'] == netns['robot-control']


def test_link_drops_unexposed_ids_oversize_and_floods(stack):
    def stats():
        r = stack.exec('robot-bridge', 'cat', '/tmp/rsb-link-server-stats.json', check=False)
        import json
        return json.loads(r.stdout) if r.returncode == 0 and r.stdout else {}
    time.sleep(2.0)
    before = stats()
    out = app(stack, 'python3', '-', input=PROBE_LINK, timeout=60).stdout
    acks = [ln for ln in out.splitlines() if ln.startswith('ACKS')][0]
    assert '"unknown_id"' in acks, acks          # the sender learns why it was dropped
    assert '"link"' in acks
    time.sleep(2.0)
    after = stats()
    d = {k: after.get(k, 0) - before.get(k, 0) for k in after}
    print(d)
    assert d.get('dropped_unknown_id', 0) >= 3
    assert d.get('dropped_size', 0) >= 1
    assert d.get('dropped_rate', 0) >= 100
    # nothing reached ROS 2 from the probe: decode/cast failures are counted by the
    # command node ('rejected') and the hardware never receives them.
    assert stack.query()['controllers']['safety_controller'] == 'active'


def test_controller_manager_not_reachable_from_application(stack):
    # The controller manager lives in the ROS 2 graph; with no route and no shared
    # namespace the application cannot discover it. Check explicitly that no ROS 2 /
    # DDS installation is even present in the application image.
    r = app(stack, 'sh', '-c', 'which ros2; ls /opt/ros 2>&1; python3 -c "import rclpy"',
            check=False)
    assert r.returncode != 0
