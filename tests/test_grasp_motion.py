import mujoco
import numpy as np

from go2_wall import grasp_motion, stair_valve

SAVED = {
    "centre_m": [0.9, 0.0, 1.58],
    "start_deg": 270.0,
    "sense": -1,
    "handle_length_m": 0.12,
}


def test_grasp_frame_centres_jaws_and_tracks_valve_tangent():
    point, tangent, radial = grasp_motion.handle_frame(SAVED, 20.0)
    tip, rotation = grasp_motion.grasp_site_target(SAVED, 20.0)

    assert np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
    assert np.isclose(np.linalg.det(rotation), 1.0, atol=1e-12)
    assert np.allclose(rotation[:, 0], tangent)
    assert np.allclose(
        tip
        - grasp_motion.PAD_CENTRE_BEHIND_TIP_M * rotation[:, 2]
        - grasp_motion.JAW_LOAD_BIAS_M * tangent,
        point,
    )
    assert np.isclose(np.linalg.norm(point - SAVED["centre_m"]), SAVED["handle_length_m"])
    assert np.isclose(tangent @ radial, 0.0)


def test_finger_profile_closes_during_contact_and_releases_smoothly():
    durations = grasp_motion.DEFAULT_DURATIONS_S
    boundaries = grasp_motion._boundaries(20.0, 4.0, durations)

    before_grip = grasp_motion.finger_command(
        boundaries["grip_start"] - 0.1,
        grasp_motion.OPEN_FINGER_M,
        0.0,
        boundaries=boundaries,
        force_limit_n=100.0,
    )
    after_grip = grasp_motion.finger_command(
        boundaries["contact"],
        grasp_motion.OPEN_FINGER_M,
        0.0,
        boundaries=boundaries,
        force_limit_n=100.0,
    )
    release_start = grasp_motion.finger_command(
        boundaries["hold"],
        grasp_motion.CLOSED_FINGER_M,
        0.0,
        boundaries=boundaries,
        force_limit_n=100.0,
    )
    release_end = grasp_motion.finger_command(
        0.5 * (boundaries["release_clear_end"] + boundaries["release"]),
        grasp_motion.CLOSED_FINGER_M,
        0.0,
        boundaries=boundaries,
        force_limit_n=100.0,
    )

    assert before_grip == 0.0
    assert -100.0 < after_grip < 0.0
    assert release_start == -98.0
    assert 0.0 < release_end < 100.0


def test_arm_feedback_is_read_only_and_slew_limited():
    model, data = stair_valve.build_grasp_scene(
        50.0, 0.19, SAVED["centre_m"], SAVED["start_deg"], SAVED["sense"], 0.12, 1.0
    )
    mujoco.mj_forward(model, data)
    boundaries = grasp_motion._boundaries(
        20.0, 4.0, grasp_motion.DEFAULT_DURATIONS_S
    )
    command = grasp_motion.make_arm_target_command(SAVED, boundaries, 20.0, 4.0)
    nominal = np.zeros(6)
    qpos = data.qpos.copy()
    qvel = data.qvel.copy()
    ctrl = data.ctrl.copy()

    applied = command(boundaries["approach"] + 0.1, model, data, nominal)

    assert applied.shape == (6,)
    assert np.max(np.abs(applied - nominal)) <= grasp_motion.ARM_TARGET_STEP_LIMIT_RAD
    assert np.array_equal(data.qpos, qpos)
    assert np.array_equal(data.qvel, qvel)
    assert np.array_equal(data.ctrl, ctrl)
    assert command.details()["samples"] == 1


def test_open_hand_control_never_requests_force_outside_actuator_limit():
    for position in np.linspace(0.0, grasp_motion.OPEN_FINGER_M, 21):
        requested = grasp_motion.open_finger_command(
            position, 0.0, force_limit_n=80.0
        )
        assert 0.0 <= requested < 80.0
