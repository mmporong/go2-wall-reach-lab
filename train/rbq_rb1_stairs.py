"""mjlab task: Rainbow Robotics RBQ-10 with the RB1 arm stowed, walking up and down stairs.

The robot comes from Rainbow's own MuJoCo model (RBQ repo, resources/model/rbq10_with_rb1.xml,
fetched by tools/fetch_assets.py). For training:

- the RB1 arm and gripper joints are removed and their bodies fixed in the stair stow used by
  the static analysis (src/go2_wall/stairs.py STOW_RB1), so the arm keeps its real mass,
  inertia and collision cylinders;
- legs get the Unitree-style names the velocity task expects (FL_hip_joint, ...), feet get
  "<leg>_foot_collision" geoms and "<leg>" sites, and the IMU sensors are added at the
  vendor's "imu" site;
- visual meshes are dropped; collision uses the vendor's primitives only.

Leg PD gains, default joint angles and armature follow Rainbow's published rbq10_trot policy
(resources/policy/rbq10_trot/info.json) and the vendor model. The terrain mixes closed and
open stairs; open stairs go from 0.10 m rise on 0.35 m run (16 deg) to 0.20 m on 0.12 m
(59 deg), closed stairs keep a 0.25 m run (22 to 39 deg).

A second task, RBQ10RB1-Flat, uses the same robot on flat ground only.

Run from the unitree_rl_mjlab checkout:
  python <this file> train [stairs|flat] --env.scene.num-envs 2048 --agent.logger tensorboard
"""

import runpy
import sys
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))  # the unitree_rl_mjlab checkout provides `src`

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from mjlab.actuator import BuiltinPositionActuatorCfg  # noqa: E402
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg  # noqa: E402
from mjlab.tasks.registry import register_mjlab_task  # noqa: E402
from mjlab.terrains import primitive_terrains as prim  # noqa: E402
from mjlab.utils.spec_config import CollisionCfg  # noqa: E402
from src.tasks.velocity.config.go2.env_cfgs import (  # noqa: E402
    unitree_go2_flat_env_cfg,
    unitree_go2_rough_env_cfg,
)
from src.tasks.velocity.config.go2.rl_cfg import unitree_go2_ppo_runner_cfg  # noqa: E402
from src.tasks.velocity.rl import VelocityOnPolicyRunner  # noqa: E402

RBQ_XML = Path(__file__).resolve().parents[1] / ".assets/rbq/resources/model/rbq10_with_rb1.xml"
LEGS = {"HR": "RR", "HL": "RL", "FR": "FR", "FL": "FL"}
PARTS = {"R": "hip", "P": "thigh", "K": "calf"}
STOW = {"RB1_Shoulder_Pitch_joint": -1.6, "RB1_Wrist_Pitch_joint": -2.967}
"""Same stow as STOW_RB1 in src/go2_wall/stairs.py (arm_joint2, arm_joint5)."""

# rbq10_trot/info.json: stiffness R, P 123.39138, K 127.77215; damping R 2.5, P 2.3, K 2.3.
# Effort limits and armature from the vendor model (100, 100, 150 N m).
ACTUATORS = (
    BuiltinPositionActuatorCfg(
        target_names_expr=(".*_hip_joint",),
        stiffness=123.39138,
        damping=2.5,
        effort_limit=100.0,
        armature=0.014058265,
    ),
    BuiltinPositionActuatorCfg(
        target_names_expr=(".*_thigh_joint",),
        stiffness=123.39138,
        damping=2.3,
        effort_limit=100.0,
        armature=0.014058265,
    ),
    BuiltinPositionActuatorCfg(
        target_names_expr=(".*_calf_joint",),
        stiffness=127.77215,
        damping=2.3,
        effort_limit=150.0,
        armature=0.0214816,
    ),
)
INIT_STATE = EntityCfg.InitialStateCfg(
    pos=(0.0, 0.0, 0.56),
    joint_pos={
        ".*_hip_joint": 0.0,
        "F._thigh_joint": 0.7941246495,
        "F._calf_joint": -1.431169698,
        "R._thigh_joint": 0.8115779385,
        "R._calf_joint": -1.39626312,
    },
    joint_vel={".*": 0.0},
)
FOOT = "^[FR][LR]_foot_collision$"
COLLISION = CollisionCfg(
    geom_names_expr=(".*_collision\\d*",),
    condim={FOOT: 3, ".*_collision\\d*": 1},
    priority={FOOT: 1},
    friction={FOOT: (0.6,)},
    solimp={FOOT: (0.9, 0.95, 0.023)},
    contype=1,
    conaffinity=0,
)
STEP_HEIGHT_RANGE = (0.10, 0.20)
STEP_WIDTH_RANGE = (0.12, 0.35)
CLOSED_STEP_WIDTH = 0.25
"""Closed stairs keep one run: 0.10 m rise is 22 deg, 0.20 m is 39 deg."""


def _freeze(spec: mujoco.MjSpec, joint: mujoco.MjsJoint, angle: float) -> None:
    """Remove a hinge or slide joint, fixing its body at `angle` (hinges at the body origin)."""
    body = spec.body(joint.parent.name)
    if joint.type == mujoco.mjtJoint.mjJNT_HINGE and angle:
        turn = np.zeros(4)
        mujoco.mju_axisAngle2Quat(turn, np.asarray(joint.axis, float), angle)
        quat = np.zeros(4)
        mujoco.mju_mulQuat(quat, np.asarray(body.quat, float), turn)
        body.quat = quat.tolist()
    spec.delete(joint)


def get_spec() -> mujoco.MjSpec:
    spec = mujoco.MjSpec.from_file(str(RBQ_XML))
    for item in [*spec.actuators, *spec.sensors, *spec.pairs, *spec.keys, *spec.cameras]:
        spec.delete(item)
    for item in list(spec.equalities):
        spec.delete(item)
    spec.delete(spec.body("target_cube_green_body"))
    for geom in list(spec.geoms):
        if geom.type == mujoco.mjtGeom.mjGEOM_MESH:
            spec.delete(geom)
    for mesh in list(spec.meshes):
        spec.delete(mesh)
    for joint in list(spec.joints):
        name = joint.name
        if name.startswith(("RB1_", "LIMS")):
            _freeze(spec, joint, STOW.get(name, 0.0))
        elif name.startswith("joint") and "_" in name:
            code = name.split("_")[1]
            joint.name = f"{LEGS[code[:2]]}_{PARTS[code[2]]}_joint"
    for leg in LEGS.values():
        geom = spec.geom(leg)
        geom.name = f"{leg}_foot_collision"
        spec.body(f"{leg}_foot").add_site(name=leg, pos=list(geom.pos), size=[0.03, 0, 0])
    count = {}
    for geom in spec.geoms:
        if not geom.name:
            owner = geom.parent.name
            count[owner] = count.get(owner, 0) + 1
            geom.name = f"{owner}_collision{count[owner]}"
    spec.add_sensor(
        name="imu_ang_vel", type=mujoco.mjtSensor.mjSENS_GYRO,
        objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu",
    )  # fmt: skip
    spec.add_sensor(
        name="imu_lin_vel", type=mujoco.mjtSensor.mjSENS_VELOCIMETER,
        objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu",
    )  # fmt: skip
    spec.add_sensor(
        name="imu_lin_acc", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
        objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu",
    )  # fmt: skip
    spec.add_sensor(
        name="root_angmom", type=mujoco.mjtSensor.mjSENS_SUBTREEANGMOM,
        objtype=mujoco.mjtObj.mjOBJ_BODY, objname="base_link",
    )  # fmt: skip
    return spec


def robot_cfg() -> EntityCfg:
    return EntityCfg(
        init_state=INIT_STATE,
        collisions=(COLLISION,),
        spec_fn=get_spec,
        articulation=EntityArticulationInfoCfg(
            actuators=ACTUATORS, soft_joint_pos_limit_factor=0.9
        ),
    )


def _use_rbq(cfg):
    """Swap the robot and set the command ranges and foot clearance shared by both tasks."""
    cfg.scene.entities = {"robot": robot_cfg()}
    twist = cfg.commands["twist"]
    twist.ranges.lin_vel_x = (-0.5, 0.8)
    twist.ranges.lin_vel_y = (-0.3, 0.3)
    twist.ranges.ang_vel_z = (-0.8, 0.8)
    cfg.curriculum.pop("command_vel", None)
    cfg.rewards["foot_clearance"].params["target_height"] = 0.15
    cfg.viewer.distance = 2.5
    return cfg


def flat_env_cfg(play: bool = False):
    """Flat ground only: checks that the robot learns to walk at all."""
    return _use_rbq(unitree_go2_flat_env_cfg(play=play))


def stairs_env_cfg(play: bool = False):
    cfg = _use_rbq(unitree_go2_rough_env_cfg(play=play))
    generator = cfg.scene.terrain.terrain_generator
    common = dict(step_height_range=STEP_HEIGHT_RANGE, platform_width=2.0, border_width=0.5)
    closed = dict(step_width=CLOSED_STEP_WIDTH, **common)
    open_ = dict(step_width_range=STEP_WIDTH_RANGE, step_thickness=0.03, **common)
    generator.sub_terrains = {
        "flat": prim.BoxFlatTerrainCfg(proportion=0.1),
        "stairs_up": prim.BoxPyramidStairsTerrainCfg(proportion=0.2, **closed),
        "stairs_down": prim.BoxInvertedPyramidStairsTerrainCfg(proportion=0.2, **closed),
        "open_stairs_up": prim.BoxOpenStairsTerrainCfg(proportion=0.25, inverted=False, **open_),
        "open_stairs_down": prim.BoxOpenStairsTerrainCfg(proportion=0.25, inverted=True, **open_),
    }
    return cfg


def runner_cfg(experiment: str, iterations: int):
    cfg = unitree_go2_ppo_runner_cfg()
    cfg.experiment_name = experiment
    cfg.max_iterations = iterations
    return cfg


TASK_ID = "RBQ10RB1-Stairs"
FLAT_TASK_ID = "RBQ10RB1-Flat"
TASKS = {
    "stairs": (TASK_ID, stairs_env_cfg, "rbq10_rb1_stairs", 4000),
    "flat": (FLAT_TASK_ID, flat_env_cfg, "rbq10_rb1_flat", 1000),
}
for task_id, env_fn, experiment, iterations in TASKS.values():
    register_mjlab_task(
        task_id=task_id,
        env_cfg=env_fn(),
        play_env_cfg=env_fn(play=True),
        rl_cfg=runner_cfg(experiment, iterations),
        runner_cls=VelocityOnPolicyRunner,
    )


if __name__ == "__main__":
    mode, rest = sys.argv[1], sys.argv[2:]
    task = TASKS[rest.pop(0)][0] if rest and rest[0] in TASKS else TASK_ID
    script = Path.cwd() / "scripts" / f"{mode}.py"
    sys.argv = [str(script), task, *rest]
    runpy.run_path(str(script), run_name="__main__")
