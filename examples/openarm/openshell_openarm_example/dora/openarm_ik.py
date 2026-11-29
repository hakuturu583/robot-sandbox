# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Inverse kinematics for the OpenArm v2.0 grippers (application side, untrusted).

Uses the official OpenArm MuJoCo model (enactic/openarm_mujoco, v2/pedestal/pedestal.xml)
only as a kinematic model: damped least squares on position + orientation of the tool
centre point (TCP, between the fingertips). The IK result is just a request; joint and
speed limits are enforced by the trusted safety controller regardless.

Grasp orientation: the gripper points along the approach direction (yaw around world z,
pitched down by `pitch`), with the fingers closing horizontally.
"""

import os

import mujoco
import numpy as np

# TCP in openarm_<side>_ee_base_link: between the fingertips (the gripper points along -z).
TCP_OFFSET = np.array([0.0, 0.0, -0.125])
DEFAULT_MODEL = os.path.join(
    os.environ.get('OPENARM_MUJOCO_DIR', '/opt/rsb/openarm_mujoco'), 'v2', 'pedestal',
    'pedestal.xml')


def load_model(path=DEFAULT_MODEL):
    return mujoco.MjModel.from_xml_path(path)


def grasp_rotation(yaw, pitch):
    """World orientation of ee_base_link for a gripper pointing along (yaw, pitch down)."""
    d = np.array([np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), -np.sin(pitch)])
    y = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
    z = -d
    return np.column_stack([np.cross(y, z), y, z])


class ArmIK:
    def __init__(self, model, side):
        self.m = model
        self.d = mujoco.MjData(model)
        self.side = side
        self.joints = [f'openarm_{side}_joint{i}' for i in range(1, 8)]
        self.qadr = np.array([model.joint(j).qposadr[0] for j in self.joints])
        self.dadr = np.array([model.joint(j).dofadr[0] for j in self.joints])
        self.lo = np.array([model.joint(j).range[0] for j in self.joints])
        self.hi = np.array([model.joint(j).range[1] for j in self.joints])
        self.body = model.body(f'openarm_{side}_ee_base_link').id
        self._jp = np.zeros((3, model.nv))
        self._jr = np.zeros((3, model.nv))

    def fk(self, q):
        """TCP position and ee_base_link rotation for arm joint positions q."""
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        rot = self.d.xmat[self.body].reshape(3, 3).copy()
        return self.d.xpos[self.body] + rot @ TCP_OFFSET, rot

    def solve(self, pos, yaw, pitch, q0, iters=300):
        """Returns (q, position error [m], orientation error)."""
        target = grasp_rotation(yaw, pitch)
        pos = np.asarray(pos, float)
        q = np.clip(np.asarray(q0, float), self.lo, self.hi)
        for _ in range(iters):
            p, rot = self.fk(q)
            ep = pos - p
            er = 0.5 * sum(np.cross(rot[:, i], target[:, i]) for i in range(3))
            if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er) < 2e-3:
                break
            mujoco.mj_jac(self.m, self.d, self._jp, self._jr, p, self.body)
            jac = np.vstack([self._jp[:, self.dadr], 0.5 * self._jr[:, self.dadr]])
            e = np.concatenate([ep, 0.5 * er])
            dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-3 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), self.lo, self.hi)
        p, rot = self.fk(q)
        er = 0.5 * sum(np.cross(rot[:, i], target[:, i]) for i in range(3))
        return q, float(np.linalg.norm(pos - p)), float(np.linalg.norm(er))

    def solve_grasp(self, pos, q0, yaw=0.0, pitches=(0.35, 0.2, 0.0, 0.5)):
        """Tries a few downward pitches (steeper is better for grasping from a table).

        Returns (q, position error, orientation error, pitch) of the first exact solution
        or of the best one.
        """
        best = None
        for pitch in pitches:
            q, ep, er = self.solve(pos, yaw, pitch, q0)
            if ep < 1e-3 and er < 1e-2:
                return q, ep, er, pitch
            if best is None or ep < best[1]:
                best = (q, ep, er, pitch)
        return best
