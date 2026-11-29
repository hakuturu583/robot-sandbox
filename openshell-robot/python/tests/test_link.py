# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for the Dora link framing/validation and the ROS message schemas."""

import queue
import socket
import struct
import time

import pyarrow as pa
import pytest

from rsb_dora import link, schemas


def test_roundtrip():
    arr = schemas.joint_trajectory(['a', 'b'], [0.1, 0.2], 1.5)
    frame = link.encode('joint_trajectory', arr)
    a, b = socket.socketpair()
    a.sendall(frame)
    msg_id, payload = link.read_frame(b, 1 << 20)
    assert msg_id == 'joint_trajectory'
    out = link.decode_payload(payload)
    assert out.to_pylist() == arr.to_pylist()


def test_oversized_frame_rejected():
    a, b = socket.socketpair()
    a.sendall(struct.pack('>IH', 10_000_000, 4) + b'abcd')
    with pytest.raises(ValueError):
        link.read_frame(b, 1 << 20)


def test_token_bucket():
    tb = link.TokenBucket(10, burst=2)
    assert tb.take() and tb.take()
    assert not tb.take()
    time.sleep(0.15)
    assert tb.take()


def _peer(limits=None, accept=('joint_trajectory',)):
    stats = link.Stats(None)
    q = queue.Queue()
    p = link._Peer(stats, 1 << 20, set(accept), limits or {}, q)
    return p, stats, q


def test_peer_filters_ids_size_rate_and_garbage():
    p, stats, q = _peer({'joint_trajectory': (16384, link.TokenBucket(1000, burst=3))})
    a, b = socket.socketpair()
    p.attach(b)
    good = link.encode('joint_trajectory', schemas.joint_trajectory(['j'], [0.0], 1.0))
    a.sendall(link.encode('controller_manager', pa.array([1])))   # not allow-listed
    a.sendall(good)
    big = link.encode('joint_trajectory', pa.array([list(range(50000))]))  # > 16 KiB
    a.sendall(big)
    mid = b'joint_trajectory'
    a.sendall(struct.pack('>IH', 2 + len(mid) + 5, len(mid)) + mid + b'xxxxx')  # garbage
    for _ in range(10):
        a.sendall(good)
    time.sleep(0.3)
    c = stats.c
    assert c.get('dropped_unknown_id') == 1
    assert c.get('dropped_size') == 1
    assert c.get('dropped_decode') == 1
    assert c.get('dropped_rate', 0) >= 1
    assert q.qsize() == c.get('received')
    assert q.get_nowait()[0] == 'joint_trajectory'


def test_invalid_frame_drops_connection():
    p, stats, _ = _peer()
    a, b = socket.socketpair()
    p.attach(b)
    a.sendall(struct.pack('>IH', 3, 0) + b'x')
    time.sleep(0.2)
    assert not p.connected()
    assert stats.c.get('dropped_invalid_frame') == 1


def test_send_is_nonblocking_when_peer_stalls():
    p, stats, _ = _peer()
    a, b = socket.socketpair()
    p.attach(b)
    frame = b'x' * 65536
    t0 = time.monotonic()
    for _ in range(500):
        p.send(frame)
    assert time.monotonic() - t0 < 1.0
    assert stats.c.get('dropped_send_queue_full', 0) > 0


def test_conform_casts_and_validates():
    raw = pa.array([{'header': {'stamp': {'sec': 5, 'nanosec': 7}, 'frame_id': ''},
                     'joint_names': ['j'], 'points': [{'positions': [1.0],
                                                       'time_from_start': {'sec': 1, 'nanosec': 0}}]}])
    assert raw.type.field('header').type.field('stamp').type.field('sec').type == pa.int64()
    out = schemas.conform(raw, 'trajectory_msgs/msg/JointTrajectory')
    assert out.type == schemas.SCHEMAS['trajectory_msgs/msg/JointTrajectory']
    bad = pa.array([{'joint_names': ['j'], 'evil': 1}])
    with pytest.raises(ValueError):
        schemas.conform(bad, 'trajectory_msgs/msg/JointTrajectory')
    overflow = pa.array([{'header': {'stamp': {'sec': 2**40, 'nanosec': 0}, 'frame_id': ''}}])
    with pytest.raises(Exception):
        schemas.conform(overflow, 'trajectory_msgs/msg/JointTrajectory')
    with pytest.raises(ValueError):
        schemas.conform(pa.array([1, 2]), 'trajectory_msgs/msg/JointTrajectory')
    with pytest.raises(ValueError):
        schemas.conform(raw, 'std_msgs/msg/String')


def test_bridge_type_name():
    assert schemas.bridge_type_name('sensor_msgs/msg/JointState') == 'sensor_msgs/JointState'
    with pytest.raises(ValueError):
        schemas.bridge_type_name('nope')


# ---------------------------------------------------------------- acks / validation
from rsb_dora import ack as ackmod  # noqa: E402
from rsb_dora.validate import validate_joint_trajectory  # noqa: E402


def _traj(**over):
    m = {'header': {'stamp': {'sec': 0, 'nanosec': 0}, 'frame_id': ''},
         'joint_names': ['a', 'b'],
         'points': [{'positions': [0.0, 0.1], 'time_from_start': {'sec': 1, 'nanosec': 0}}]}
    m.update(over)
    return m


def test_validate_joint_trajectory():
    assert validate_joint_trajectory(_traj(), ('a', 'b')) == ''
    assert 'unknown joint' in validate_joint_trajectory(_traj(joint_names=['a', 'x']), ('a', 'b'))
    assert 'missing joint' in validate_joint_trajectory(
        _traj(joint_names=['a'], points=[{'positions': [0.0],
                                          'time_from_start': {'sec': 1, 'nanosec': 0}}]), ('a', 'b'))
    assert 'non-finite' in validate_joint_trajectory(
        _traj(points=[{'positions': [float('nan'), 0.0], 'time_from_start': {'sec': 1}}]))
    assert 'values for 2 joints' in validate_joint_trajectory(
        _traj(points=[{'positions': [0.0], 'time_from_start': {'sec': 1}}]))
    assert 'strictly increasing' in validate_joint_trajectory(
        _traj(points=[{'positions': [0, 0], 'time_from_start': {'sec': 1}},
                      {'positions': [0, 0], 'time_from_start': {'sec': 1}}]))
    assert 'no trajectory points' in validate_joint_trajectory(_traj(points=[]))
    assert 'in the past' in validate_joint_trajectory(
        _traj(header={'stamp': {'sec': 1000, 'nanosec': 0}}), now=2000.0)


def test_link_rejections_are_acked_to_the_peer():
    stats = link.Stats(None)
    q = queue.Queue()
    p = link._Peer(stats, 1 << 20, {'cmd'}, {'cmd': (16384, link.TokenBucket(1000, burst=3))}, q,
                   ack=True)
    a, b = socket.socketpair()
    p.attach(b)
    stamped = schemas.joint_trajectory(['j'], [0.0], 1.0, stamp={'sec': 42, 'nanosec': 7})
    a.sendall(link.encode('controller_manager', stamped))
    a.settimeout(2.0)
    msg_id, payload = link.read_frame(a, 1 << 20)
    assert msg_id == 'command_ack'
    ack = link.decode_payload(payload).to_pylist()[0]
    assert ack['stage'] == 'link' and ack['result'] == 'rejected'
    assert ack['reason'].startswith('unknown_id')
    assert ack['id'] == 'controller_manager'
    assert (ack['stamp_sec'], ack['stamp_nanosec']) == (42, 7)   # correlation with the command
    assert stats.c['dropped_unknown_id'] == 1


def test_header_of_and_make_ack():
    arr = schemas.joint_trajectory(['j'], [0.0], 1.0, stamp={'sec': 5, 'nanosec': 6})
    assert ackmod.header_of(arr) == (5, 6, '')
    assert ackmod.header_of(pa.array([1])) == (0, 0, '')
    a = ackmod.make_ack('x', 'adapter', 'accepted', '', (5, 6, 'cmd-1')).to_pylist()[0]
    assert a['frame_id'] == 'cmd-1' and a['result'] == 'accepted'


def test_robot_clock_follows_observation_stamps():
    import time
    from rsb_dora.clock import RobotClock
    c = RobotClock()
    t0 = time.time_ns()
    assert abs(c.now_ns() - t0) < 50_000_000          # wall time until synced
    c.observe({'sec': 60, 'nanosec': 0})               # simulation time 60 s
    assert c.synced() and abs(c.now() - 60.0) < 0.05
    c.observe_message({'header': {'stamp': {'sec': 60, 'nanosec': 100_000_000}}})
    assert 60.0 < c.now() < 60.2
    c.observe({'sec': 5, 'nanosec': 0})                # reset (jump) re-anchors immediately
    assert abs(c.now() - 5.0) < 0.05


def test_robot_clock_ignores_latency_jitter():
    import time
    from rsb_dora.clock import RobotClock
    c = RobotClock()
    t = time.time_ns()
    # three observations of the same instant: 2 ms, 150 ms and 40 ms late
    for late_ns in (2_000_000, 150_000_000, 40_000_000):
        c.observe({'sec': (t - late_ns) // 1_000_000_000, 'nanosec': (t - late_ns) % 1_000_000_000})
    assert abs(c.now_ns() - time.time_ns()) < 20_000_000   # follows the least late sample
