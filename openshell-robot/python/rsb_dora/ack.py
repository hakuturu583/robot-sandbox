# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Command admission acknowledgements (`command_ack` observation).

Every command message sent by the application gets exactly one ack from the trusted side:

* stage ``link``    - rejected by the link server (id not allow-listed, too large, rate
                      limit, undecodable). Accepted messages are not acked here.
* stage ``adapter`` - accepted (published to ROS 2) or rejected (schema / validation) by
                      the trusted command adapter.

Correlation with what was sent: ``stamp_sec``/``stamp_nanosec`` (header.stamp) and
``frame_id`` of the command, when they could be read. What happens *during execution*
(limits, rejects, safe stop) is reported separately by the SafetyController status
(observation ``safety_status``), which references the command by the same stamp.
"""

import time

import pyarrow as pa

ACK = pa.struct([
    ('id', pa.string()),
    ('stage', pa.string()),
    ('result', pa.string()),
    ('reason', pa.string()),
    ('stamp_sec', pa.int32()),
    ('stamp_nanosec', pa.uint32()),
    ('frame_id', pa.string()),
    ('received', pa.float64()),
])

ACCEPTED, REJECTED = 'accepted', 'rejected'


def header_of(array):
    """(sec, nanosec, frame_id) of a single-message struct array, or (0, 0, '')."""
    try:
        row = array.to_pylist()[0]
        h = row.get('header') or {}
        st = h.get('stamp') or {}
        return int(st.get('sec') or 0), int(st.get('nanosec') or 0), str(h.get('frame_id') or '')
    except Exception:  # noqa: BLE001 - untrusted input
        return 0, 0, ''


def make_ack(msg_id, stage, result, reason='', header=(0, 0, '')):
    sec, nsec, frame = header
    return pa.array([{
        'id': msg_id, 'stage': stage, 'result': result, 'reason': reason,
        'stamp_sec': max(min(sec, 2**31 - 1), -2**31), 'stamp_nanosec': max(min(nsec, 2**32 - 1), 0),
        'frame_id': frame[:128], 'received': time.time(),
    }], type=ACK)
