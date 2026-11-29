#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Container health check for the trusted control process.

Healthy only when the controller_manager reports every required controller as active
(by default: the safety controller). Used by Docker Compose `depends_on:
condition: service_healthy` so that nothing is started before the safety path exists.
"""

import os
import sys

import rclpy
from controller_manager_msgs.srv import ListControllers


def main():
    required = os.environ.get('RSB_REQUIRED_CONTROLLERS', 'safety_controller').split(',')
    rclpy.init()
    node = rclpy.create_node('rsb_healthcheck')
    cli = node.create_client(ListControllers, '/controller_manager/list_controllers')
    ok = False
    if cli.wait_for_service(timeout_sec=3.0):
        fut = cli.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if fut.done() and fut.result() is not None:
            states = {c.name: c.state for c in fut.result().controller}
            missing = [c for c in required if states.get(c) != 'active']
            ok = not missing
            if missing:
                print(f'not active: {missing} (states: {states})')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
