# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Arrow schemas for the ROS 2 message types exposed through Dora.

The Dora ROS 2 bridge serializes pyarrow StructArrays and requires exact primitive types
(e.g. builtin_interfaces/Time.sec must be int32). Commands coming from the untrusted
application are cast to these schemas on the trusted side; a failing cast (unknown
field, wrong type, overflow) rejects the message.
"""


import pyarrow as pa

TIME = pa.struct([('sec', pa.int32()), ('nanosec', pa.uint32())])
DURATION = TIME
HEADER = pa.struct([('stamp', TIME), ('frame_id', pa.string())])
VECTOR3 = pa.struct([('x', pa.float64()), ('y', pa.float64()), ('z', pa.float64())])
POINT = VECTOR3
QUATERNION = pa.struct([('x', pa.float64()), ('y', pa.float64()), ('z', pa.float64()),
                        ('w', pa.float64())])
POSE = pa.struct([('position', POINT), ('orientation', QUATERNION)])

JOINT_TRAJECTORY_POINT = pa.struct([
    ('positions', pa.list_(pa.float64())),
    ('velocities', pa.list_(pa.float64())),
    ('accelerations', pa.list_(pa.float64())),
    ('effort', pa.list_(pa.float64())),
    ('time_from_start', DURATION),
])

SCHEMAS = {
    'trajectory_msgs/msg/JointTrajectory': pa.struct([
        ('header', HEADER),
        ('joint_names', pa.list_(pa.string())),
        ('points', pa.list_(JOINT_TRAJECTORY_POINT)),
    ]),
    'geometry_msgs/msg/PoseStamped': pa.struct([('header', HEADER), ('pose', POSE)]),
    'geometry_msgs/msg/Twist': pa.struct([('linear', VECTOR3), ('angular', VECTOR3)]),
    'sensor_msgs/msg/JointState': pa.struct([
        ('header', HEADER),
        ('name', pa.list_(pa.string())),
        ('position', pa.list_(pa.float64())),
        ('velocity', pa.list_(pa.float64())),
        ('effort', pa.list_(pa.float64())),
    ]),
}


def bridge_type_name(ros_type: str) -> str:
    """'trajectory_msgs/msg/JointTrajectory' -> 'trajectory_msgs/JointTrajectory' (Dora)."""
    parts = ros_type.split('/')
    if len(parts) == 3 and parts[1] == 'msg':
        return f'{parts[0]}/{parts[2]}'
    if len(parts) == 2:
        return ros_type
    raise ValueError(f'invalid ROS message type: {ros_type}')


def _fill_missing(value, target: pa.DataType):
    """Recursively add missing struct fields (as null -> bridge default) so cast works."""
    if pa.types.is_struct(target) and isinstance(value, dict):
        unknown = set(value) - {f.name for f in target}
        if unknown:
            raise ValueError(f'unknown field(s) {sorted(unknown)}')
        return {f.name: _fill_missing(value.get(f.name), f.type) for f in target}
    if pa.types.is_list(target) and isinstance(value, list):
        return [_fill_missing(v, target.value_type) for v in value]
    return value


def conform(array: pa.Array, ros_type: str) -> pa.Array:
    """Cast an incoming single-message array to the exact schema of `ros_type`."""
    target = SCHEMAS.get(ros_type)
    if target is None:
        raise ValueError(f'no schema for {ros_type}')
    if len(array) != 1:
        raise ValueError(f'expected exactly one message, got {len(array)}')
    rows = array.to_pylist()
    if not isinstance(rows[0], dict):
        raise ValueError('message must be a struct')
    return pa.array([_fill_missing(rows[0], target)], type=target)


def now_stamp():
    """Current time on the robot's clock (rsb_dora.clock), wall time until synced."""
    from .clock import ROBOT_CLOCK
    return ROBOT_CLOCK.stamp()


def joint_trajectory(joint_names, positions, seconds, stamp=None):
    """Build a one-point trajectory message (helper for applications and tests)."""
    sec = int(seconds)
    return pa.array([{
        'header': {'stamp': stamp or now_stamp(), 'frame_id': ''},
        'joint_names': list(joint_names),
        'points': [{'positions': [float(p) for p in positions],
                    'time_from_start': {'sec': sec, 'nanosec': int((seconds - sec) * 1e9)}}],
    }], type=SCHEMAS['trajectory_msgs/msg/JointTrajectory'])
