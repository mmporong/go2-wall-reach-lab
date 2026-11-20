"""RBQ-10 + RB1 operating an ideal pin-gripped quarter-turn valve on a ship stair.

The site-site equality represents an ideal grip and transfers reaction forces between
the arm tip and handle. Hinge friction and travel stops provide the valve resistance.
"""

from collections.abc import Sequence

import mujoco
import numpy as np

from .robot import build_robot
from .stairs import add_ship_stair

TREADS = 10
FLOOR_MU = 0.6
VALVE_HINGE = "valve_hinge"
VALVE_HANDLE = "valve_handle"
VALVE_PIN = "valve_pin"
FRICTION_SOLREF = (0.0, -2000.0)
FRICTION_SOLIMP = (0.999, 0.999, 0.001, 0.5, 2.0)
LIMIT_SOLREF = (0.01, 1.0)
LIMIT_SOLIMP = (0.99, 0.999, 0.0015, 0.5, 2.0)
OBSERVATION_FIELDS = (
    "valve_angle_rad",
    "valve_angular_velocity_rad_s",
    "valve_friction_torque_nm",
    "pin_site_distance_m",
    "pin_hinge_torque_nm",
)


def build_scene(
    slope_deg: float,
    rise_m: float,
    centre_m: Sequence[float],
    start_deg: float,
    sense: int,
    handle_length_m: float,
    resistance_nm: float,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Build the 10-tread stair, RBQ-10 + RB1, and a passive quarter-turn valve.

    Positive hinge position advances the handle from ``start_deg`` in ``sense``. The
    ``valve_pin`` connect equality represents an ideal ball-and-socket grip between
    ``arm_tip`` and ``valve_handle``. The replay starts with the two sites joined.
    """
    centre = np.asarray(centre_m, dtype=float)
    if centre.shape != (3,):
        raise ValueError("centre_m must contain exactly three coordinates")
    if sense not in (-1, 1):
        raise ValueError("sense must be -1 or 1")
    if handle_length_m <= 0:
        raise ValueError("handle_length_m must be positive")
    if resistance_nm < 0:
        raise ValueError("resistance_nm must be non-negative")

    spec = build_robot(case="scaled", wall_x=None, floor_mu=FLOOR_MU, arm="rb1")
    add_ship_stair(spec.worldbody, slope_deg, rise_m, TREADS, FLOOR_MU)

    angle = np.radians(start_deg)
    tip = handle_length_m * np.array([np.cos(angle), 0.0, np.sin(angle)])
    valve = spec.worldbody.add_body(name="valve", pos=centre.tolist())
    # The counterbalanced handle isolates the specified valve resistance from handle weight.
    valve.gravcomp = 1.0
    hinge = valve.add_joint(name=VALVE_HINGE, type=mujoco.mjtJoint.mjJNT_HINGE)
    hinge.axis = [0.0, float(-sense), 0.0]
    hinge.range = [0.0, np.pi / 2]
    hinge.limited = True
    hinge.frictionloss = resistance_nm
    hinge.solref_friction = list(FRICTION_SOLREF)
    hinge.solimp_friction = list(FRICTION_SOLIMP)
    hinge.solref_limit = list(LIMIT_SOLREF)
    hinge.solimp_limit = list(LIMIT_SOLIMP)
    hinge.armature = 0.001

    handle = valve.add_geom(
        name="valve_lever",
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.0, 0.0, 0.0, *tip.tolist()],
        size=[0.01, 0.0, 0.0],
        rgba=[0.85, 0.2, 0.15, 1.0],
    )
    handle.mass = 0.1
    handle.contype = 0
    handle.conaffinity = 0
    valve.add_site(name=VALVE_HANDLE, pos=tip.tolist(), size=[0.012, 0.012, 0.012])

    spec.add_equality(
        name=VALVE_PIN,
        type=mujoco.mjtEq.mjEQ_CONNECT,
        name1="arm_tip",
        name2=VALVE_HANDLE,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
    )
    model = spec.compile()
    return model, mujoco.MjData(model)


def _constraint_torque(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    constraint_type: mujoco.mjtConstraint,
    constraint_id: int,
    dof: int,
) -> float:
    """Return one DOF's generalized force from selected scalar constraint rows."""
    if data.nefc == 0:
        return 0.0
    selected = (data.efc_type[: data.nefc] == constraint_type) & (
        data.efc_id[: data.nefc] == constraint_id
    )
    if not np.any(selected):
        return 0.0
    constraint_force = np.zeros(data.nefc)
    constraint_force[selected] = data.efc_force[: data.nefc][selected]
    generalized_force = np.zeros(model.nv)
    mujoco.mj_mulJacTVec(model, data, generalized_force, constraint_force)
    return float(generalized_force[dof])


def observe(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    """Return angle, speed, friction torque, pin gap, and pin hinge torque."""
    hinge = model.joint(VALVE_HINGE)
    dof = int(hinge.dofadr[0])
    qpos = int(hinge.qposadr[0])
    friction_torque = _constraint_torque(
        model,
        data,
        mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF,
        dof,
        dof,
    )
    pin_torque = _constraint_torque(
        model,
        data,
        mujoco.mjtConstraint.mjCNSTR_EQUALITY,
        model.equality(VALVE_PIN).id,
        dof,
    )
    separation = data.site(VALVE_HANDLE).xpos - data.site("arm_tip").xpos
    return np.array(
        [
            data.qpos[qpos],
            data.qvel[dof],
            friction_torque,
            np.linalg.norm(separation),
            pin_torque,
        ],
        dtype=float,
    )
