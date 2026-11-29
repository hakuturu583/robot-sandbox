# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Estimate of the robot's ROS clock on the application side.

ROS stamps are on the robot's clock: wall time for real or mock hardware, simulation time
(/clock) when the trusted side runs a simulator. The trajectory controller interprets a
command's header.stamp as its start time and the safety controller checks its age, so
commands must be stamped on the robot's clock. The application has no ROS access; it
estimates that clock from the header stamps of the observations it receives:

    robot_now ~= wall_now + (observation_stamp - wall_time_at_receipt)

Each sample underestimates the robot time by its observation latency. The estimate uses
the sample with the smallest latency (largest offset) of the last WINDOW_S seconds, so
latency jitter does not make it lag; the window is short so that a simulation running
slower or faster than real time is followed. Without observations it is wall time.
"""

import collections
import threading
import time

_RESET_S = 0.5    # re-anchor immediately when the offset jumps (e.g. simulation reset)
WINDOW_S = 0.3    # samples considered for the least-latency offset


class RobotClock:
    def __init__(self):
        self._lock = threading.Lock()
        self._offset_ns = None
        self._samples = collections.deque()   # (wall receipt ns, offset ns)

    def observe(self, stamp):
        """Feed a header.stamp ({'sec', 'nanosec'}) of a just received observation."""
        if not stamp:
            return
        ns = int(stamp.get('sec') or 0) * 1_000_000_000 + int(stamp.get('nanosec') or 0)
        if ns <= 0:
            return
        now = time.time_ns()
        off = ns - now
        with self._lock:
            if self._offset_ns is not None and abs(off - self._offset_ns) > _RESET_S * 1e9:
                self._samples.clear()
            self._samples.append((now, off))
            while self._samples and now - self._samples[0][0] > WINDOW_S * 1e9:
                self._samples.popleft()
            self._offset_ns = max(o for _, o in self._samples)

    def observe_message(self, msg):
        """Feed a decoded observation (dict) if it has a std_msgs/Header."""
        header = msg.get('header') if isinstance(msg, dict) else None
        if isinstance(header, dict):
            self.observe(header.get('stamp'))

    def synced(self):
        with self._lock:
            return self._offset_ns is not None

    def now_ns(self):
        with self._lock:
            off = self._offset_ns or 0
        return time.time_ns() + off

    def now(self):
        return self.now_ns() * 1e-9

    def stamp(self):
        ns = self.now_ns()
        return {'sec': ns // 1_000_000_000, 'nanosec': ns % 1_000_000_000}


# Process-wide clock used by rsb_dora.schemas.now_stamp().
ROBOT_CLOCK = RobotClock()
