from pathlib import Path

import mujoco
import numpy as np
import pytest

from go2_wall import stairs, transition
from go2_wall.pose_search import set_base


@pytest.mark.parametrize("ascending", [True, False])
def test_swing_clears_the_second_tread_nose(ascending):
    slope, rise, radius = 50.0, 0.19, 0.03
    depth = stairs.stair_parameters()["tread_depth_m"]
    lower = (stairs.tread_centre(1, slope, rise, depth) + [0, 0, radius], "floor")
    upper = (stairs.tread_centre(2, slope, rise, depth) + [0, 0, radius], "floor")
    start, end = (lower, upper) if ascending else (upper, lower)
    nose_x = stairs.going_of(slope, rise)
    second_tread_z = 2 * rise

    def bottom_near_nose(curve):
        points = np.array([curve(start, end, u) for u in np.linspace(0, 1, 101)])
        np.testing.assert_array_equal(points[[0, -1]], [start[0], end[0]])
        near = np.abs(points[:, 0] - nose_x) <= radius
        assert np.any(near)
        return points[near, 2] - radius

    assert np.any(bottom_near_nose(transition.swing_point) < second_tread_z)
    assert np.all(bottom_near_nose(stairs.swing_over_tread) >= second_tread_z + 0.049)


def test_base_shift_preserves_pitch_while_turning_the_heading():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body><freejoint/><geom size=".1"/></body></worldbody></mujoco>'
    )
    data = mujoco.MjData(model)
    start = (2.0, 0.0, 2.6, np.pi / 6)
    midpoint = transition.interpolate_base(start, (*start, np.pi), 0.5)
    set_base(model, data, midpoint[3], np.array(midpoint[:3]), yaw=midpoint[4])
    rot = np.empty(9)
    mujoco.mju_quat2Mat(rot, data.qpos[3:7])
    np.testing.assert_allclose(rot.reshape(3, 3)[:, 0], [0, np.sqrt(3) / 2, 0.5], atol=1e-12)


@pytest.fixture
def route_evaluator(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "train"))
    import eval_target_stairs

    return eval_target_stairs


def test_route_keeps_footprints_on_stair_and_landing(route_evaluator):
    landing = np.array([2.2, 0.0])
    half_size = np.array([0.6, 0.6])
    width = 0.305
    points = np.array([[-0.2, 0.2], [0.3, -0.2], [1.8, 0.5]])
    check = route_evaluator.inside_route
    assert check(points, width, landing, half_size)
    points[1, 1] = -0.31
    assert not check(points, width, landing, half_size)

    feet_on_top = np.array([[2.1, -0.3], [2.1, 0.3], [2.3, -0.3], [2.3, 0.3]])
    assert check(feet_on_top, width, landing, half_size, turning=True)
    feet_on_top[2, 0] = 1.5
    assert not check(feet_on_top, width, landing, half_size, turning=True)


def test_return_requires_four_loaded_feet_and_low_speed(route_evaluator):
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body name="base" pos="-1.1 0 .5">'
        '<freejoint/><geom type="sphere" size=".01"/></body></worldbody></mujoco>'
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    base = model.body("base").id
    feet = {1, 2, 3, 4}
    stable = route_evaluator.stable_return
    assert stable(data, base, feet, feet)
    assert not stable(data, base, {1, 3}, feet)
    data.qvel[0] = 0.08
    assert not stable(data, base, feet, feet)
    data.qvel[0] = 0.0
    data.qvel[5] = 0.2
    assert not stable(data, base, feet, feet)
