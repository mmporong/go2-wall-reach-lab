from pathlib import Path

import mujoco
import numpy as np
import pytest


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
