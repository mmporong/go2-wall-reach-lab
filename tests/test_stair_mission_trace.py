from types import SimpleNamespace

import numpy as np

from go2_wall.robot import LEGS


def test_walk_uses_first_failed_expected_support_with_physical_time(monkeypatch):
    monkeypatch.syspath_prepend("tools")
    from stair_mission_trace import measured_walk

    time = np.arange(1, 121) * 0.005
    n = len(time)
    geometry = {
        "rise_m": 0.19,
        "foot_radius_m": 0.03,
        "stair_geometry": {"clear_width_m": 0.61, "tread_depth_m": 0.127},
    }
    model = SimpleNamespace(
        geom=lambda name: SimpleNamespace(
            pos=np.array([2.0, 0.0, 1.0]), size=np.array([0.5, 0.5, 0.01])
        )
    )
    qpos = np.zeros((n, 27))
    qpos[:, 3] = 1.0
    log = {
        "time": time - 0.005,
        "qpos": qpos,
        "qvel": np.zeros((n, 26)),
        "feet": np.zeros((n, 4, 3)),
        "base": qpos[:, :7].copy(),
    }
    loads = np.zeros((n, 4, 12))
    loads[:, :, 0] = 20
    trace = {
        "time_s": time,
        "stage": np.repeat("prewalk", n),
        "fell": np.zeros(n),
        "robot_torque_requested_nm": np.zeros((n, 18)),
        "qp_attempt": np.zeros(n),
        "base_track_m": np.zeros(n),
        "stance_slip_m": np.zeros(n),
        "pad_normal_force_n": np.zeros((n, 2)),
        "unexpected_contact_force_n": np.zeros(n),
    }
    stance = {leg: (np.array([0.0, 0.0, 0.03]), "floor") for leg in LEGS}
    args = (geometry, model, [(0.6, stance, "FL")], log, loads, trace, np.ones(18))
    clean = measured_walk(*args)
    assert clean["verified"] and clean["landings_evaluated"] == 1
    loads[95, 1, 0] = 0.4
    loads[100, 1, 0] = 0.0
    fault = measured_walk(*args)["first_failure"]
    assert fault["time_s"] == time[95] and fault["measured"] == 0.4
    assert fault["metric"] == "landing_support_n" and fault["landing"] == 1
    full = measured_walk(*args, full=True)
    assert {f["metric"] for f in full["failures"]} >= {
        "platform_turn_error_deg",
        "landing_count",
        "return_floor_support_n",
    }
    for key, values in (
        ("qpos", qpos),
        ("qvel", log["qvel"]),
        ("robot_torque_requested_nm", trace["robot_torque_requested_nm"]),
    ):
        saved = values[4, 3]
        values[4, 3] = np.nan
        bad = measured_walk(*args, full=True)
        assert not bad["verified"] and bad["first_failure"]["metric"] == "nonfinite_" + key
        assert bad["first_failure"]["time_s"] == time[4]
        values[4, 3] = saved
