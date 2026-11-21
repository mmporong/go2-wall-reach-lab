import mujoco
import numpy as np
import pytest

from go2_wall.gripper_control import FingerDrive, measured_arm_target


@pytest.fixture
def finger():
    model = mujoco.MjModel.from_xml_string("""
        <mujoco><worldbody><body><joint name="slide" type="slide"/>
        <geom type="sphere" size=".01"/></body></worldbody>
        <actuator><motor name="hand" joint="slide" ctrllimited="true" ctrlrange="-10 10"/>
        </actuator></mujoco>""")
    return model, mujoco.MjData(model)


def test_records_finger_force_clipping_before_integration(finger):
    model, data = finger
    drive = FingerDrive(model, data, "hand", lambda time_s, pos, vel: 15.0)
    assert drive.apply(data, 0.0, model.opt.timestep) == 15.0
    assert data.ctrl[0] == 10.0
    assert drive.audit()["finger_clipped_steps"] == 1
    with pytest.raises(ValueError, match="clock discontinuity"):
        drive.apply(data, 0.0, model.opt.timestep)


def test_observer_cannot_set_live_slide_position(finger):
    model, data = finger
    drive = FingerDrive(model, data, "hand", lambda time_s, pos, vel: 0.0)
    before = drive.snapshot(data)
    data.qpos[0] = 0.02
    with pytest.raises(ValueError, match="live physics field qpos"):
        drive.compare(data, before)
    assert drive.audit()["qpos_write_count_after_start"] == 1


def test_external_force_is_visible_to_mission_verdict(finger):
    model, data = finger
    drive = FingerDrive(model, data, "hand", lambda time_s, pos, vel: 1.0)
    data.qfrc_applied[:] = -4
    drive.apply(data, 0.0, model.opt.timestep)
    mujoco.mj_step(model, data)
    drive.apply(data, model.opt.timestep, model.opt.timestep)
    assert np.isclose(drive.audit()["max_qfrc_applied_n"], 4.0)
    assert drive.audit()["physics_steps"] == 2


def test_arm_feedback_returns_motor_targets_without_setting_live_joints(finger):
    model, data = finger
    drive = FingerDrive(model, data, "hand", lambda *args: 0.0)
    nominal = np.zeros(6)
    target = measured_arm_target(lambda t, m, d, q: q + 0.1, 0.0, model, data, nominal, drive)
    np.testing.assert_array_equal(nominal, np.zeros(6))
    np.testing.assert_allclose(target, np.full(6, 0.1))
    with pytest.raises(ValueError, match="six finite joint targets"):
        measured_arm_target(lambda *args: [np.nan] * 6, 0.0, model, data, nominal, drive)

    def mutating_command(t, m, d, q):
        d.qpos[0] = 0.01
        return q

    with pytest.raises(ValueError, match="live physics field qpos"):
        measured_arm_target(mutating_command, 0.0, model, data, nominal, drive)
