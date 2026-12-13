"""Compute the simulation start pose from the exported MJCF geometry."""

import mujoco
import numpy as np
from scipy.optimize import least_squares

from .kinematics import (ACTIVE_JOINTS, PASSIVE_JOINTS, neutral_joint_positions,
                         offset_joint_positions)


def set_linkage_positions(model, data, positions):
    """Close the exported linkages from the model's zero pose to the given targets."""
    active = [model.joint(name).qposadr[0] for name in ACTIVE_JOINTS]
    passive = [model.joint(name).qposadr[0] for name in PASSIVE_JOINTS]
    pairs = [(model.site(f"closing_linkage_{side}_1{suffix}").id,
              model.site(f"closing_linkage_{side}_2{suffix}").id)
             for side in ("left", "right") for suffix in ("", "_z")]
    first, second = np.asarray(pairs).T

    def closure_error(angles):
        data.qpos[passive] = angles
        mujoco.mj_kinematics(model, data)
        return (data.site_xpos[first] - data.site_xpos[second]).ravel()

    # Follow the assembled branch from the exported zero pose. Solving only at
    # the final motor angles can pick the other intersection of the four-bar.
    angles = data.qpos[passive].copy()
    start = data.qpos[active].copy()
    target = np.array([positions[name] for name in ACTIVE_JOINTS])
    for fraction in np.linspace(0.0, 1.0, 9)[1:]:
        data.qpos[active] = start + fraction * (target - start)
        angles = least_squares(closure_error, angles).x
        if np.max(np.abs(closure_error(angles))) > 1e-5:
            raise ValueError("Exported four-bars cannot close at the requested joint angles")


def calculate_initial_pose(scene_path, *, offset_m=0.0):
    """Return initial positions and actuator targets in MuJoCo model order."""
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    positions = offset_joint_positions(offset_m) if offset_m else neutral_joint_positions()
    set_linkage_positions(model, data, positions)
    mujoco.mj_forward(model, data)

    ground = model.geom("ground").id
    tire = model.mesh("wheel_tire").id
    wheels = np.flatnonzero((model.geom_type == mujoco.mjtGeom.mjGEOM_MESH)
                            & (model.geom_dataid == tire) & (model.geom_contype != 0))
    if len(wheels) != 2:
        raise ValueError("Expected two colliding wheel_tire geoms")
    base = model.joint("base_freejoint").id
    if model.jnt_type[base] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("Expected a free base_freejoint")
    qpos = data.qpos.copy()
    qpos[model.jnt_qposadr[base] + 2] += 0.0001 - min(
        mujoco.mj_geomDistance(model, data, int(wheel), ground, 10.0, None) for wheel in wheels)
    ctrl = np.zeros(model.nu)
    for name in ACTIVE_JOINTS:
        ctrl[model.actuator(name).id] = qpos[model.joint(name).qposadr[0]]

    return qpos.tolist(), ctrl.tolist()
