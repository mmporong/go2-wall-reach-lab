"""Quasi-static contact and joint-load solver for a floating-base robot."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.optimize import linprog

from .robot import ARM_JOINTS, LEG_LIMITS, LEG_PARTS, LEGS, load_parameters

FLOOR_NORMAL = np.array([0.0, 0.0, 1.0])
WALL_NORMAL = np.array([-1.0, 0.0, 0.0])


def joint_names() -> list[str]:
    return [f"{leg}_{part}_joint" for leg in LEGS for part in LEG_PARTS] + ARM_JOINTS


def torque_limits(arm: str = "derived") -> np.ndarray:
    """Return leg limits from the Go2 model joined with one of the graded arm limit sets."""
    parameters = load_parameters()
    sets = {
        "derived": parameters["arm_torque_lower_bound_nm"]["value"],
        "urdf": parameters["joint_torque_limit_public_nm"]["urdf"],
        "osu": parameters["joint_torque_limit_public_nm"]["osu"],
    }
    return np.r_[LEG_LIMITS, np.array(sets[arm])]


@dataclass
class Contact:
    leg: str
    normal: np.ndarray
    mu: float


@dataclass
class StaticSolution:
    ratio: float
    torque: np.ndarray
    forces: dict[str, np.ndarray]
    residual: float


def contact_point(model: mujoco.MjModel, data: mujoco.MjData, contact: Contact) -> np.ndarray:
    geom = model.geom(contact.leg).id
    return data.geom_xpos[geom] - model.geom_size[geom][0] * contact.normal


def _point_jacobian(model, data, point: np.ndarray, body: int) -> np.ndarray:
    jacobian = np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, jacobian, None, point, body)
    return jacobian


def solve_static(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    contacts: list[Contact],
    limits: np.ndarray,
    tip_force: np.ndarray | None = None,
) -> StaticSolution | None:
    """Find contact forces that balance the robot and minimise the largest joint-limit ratio.

    Friction uses the inscribed pyramid |f1| + |f2| <= mu * fn, which is stricter than the cone.
    Static balance is qfrc_bias = S'tau + J_c'f + J_tip'f_tip. tip_force acts on the robot.
    """
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)
    bias = data.qfrc_bias.copy()
    if tip_force is not None:
        site = model.site("arm_tip").id
        tip = _point_jacobian(model, data, data.site_xpos[site], model.site_bodyid[site])
        bias = bias - tip.T @ tip_force
    blocks = []
    for contact in contacts:
        body = model.geom_bodyid[model.geom(contact.leg).id]
        blocks.append(_point_jacobian(model, data, contact_point(model, data, contact), body))
    jacobian = np.vstack(blocks).T
    count = jacobian.shape[1]
    dofs = [model.joint(name).dofadr[0] for name in joint_names()]
    actuated, load = jacobian[dofs], bias[dofs]
    upper, lower = [], []
    for row, value, limit in zip(actuated, load, limits):
        upper.append(np.r_[-row, -limit])
        lower.append(-value)
        upper.append(np.r_[row, -limit])
        lower.append(value)
    for index, contact in enumerate(contacts):
        normal = contact.normal
        first = np.cross(normal, [0.0, 1.0, 0.0])
        if np.linalg.norm(first) < 1e-6:
            first = np.cross(normal, [1.0, 0.0, 0.0])
        first = first / np.linalg.norm(first)
        second = np.cross(normal, first)
        span = slice(3 * index, 3 * index + 3)
        for a in (1, -1):
            for b in (1, -1):
                row = np.zeros(count + 1)
                row[span] = a * first + b * second - contact.mu * normal
                upper.append(row)
                lower.append(0.0)
        row = np.zeros(count + 1)
        row[span] = -normal
        upper.append(row)
        lower.append(0.0)
    cost = np.r_[np.zeros(count), 1.0]
    balance = np.c_[jacobian[:6], np.zeros(6)]
    result = linprog(
        cost,
        A_ub=np.array(upper),
        b_ub=np.array(lower),
        A_eq=balance,
        b_eq=bias[:6],
        bounds=[(None, None)] * count + [(0, None)],
        method="highs",
    )
    if result.status != 0:
        return None
    forces = result.x[:count]
    torque = load - actuated @ forces
    residual = float(np.abs(jacobian[:6] @ forces - bias[:6]).max())
    return StaticSolution(
        float(result.x[-1]),
        torque,
        {c.leg: forces[3 * i : 3 * i + 3] for i, c in enumerate(contacts)},
        residual,
    )
