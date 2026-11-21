import numpy as np
import pytest


def test_scheduled_landings_use_forward_plan_and_verify_archive(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend("tools")
    from stair_mission_reference import (
        CORRIDOR_PROFILE,
        describe_reference,
        scheduled_landings,
        verified_landings,
    )
    from stair_mission_route import route

    _, _, _, _, ends, anchor = route(50.0, 0.19)
    nominal = np.arange(round(ends[-1][0] / 0.02) + 1) * 0.02
    work = ends[anchor][0]
    clock = nominal + np.maximum(nominal - work, 0)
    cache = dict(
        slope_deg=50.0,
        rise_m=0.19,
        footprint_profile=CORRIDOR_PROFILE,
        reference_time=nominal,
        time=clock,
    )
    path = tmp_path / "walking.npz"
    np.savez(path, **cache)
    info = describe_reference(path, CORRIDOR_PROFILE)
    mapped = verified_landings(info, path, ends, anchor, 50.0, 0.19)
    assert len(mapped) == len(ends)
    assert mapped[anchor][1] is ends[anchor][1]
    assert mapped[-1][0] == pytest.approx(2 * ends[-1][0] - work)
    # During upper-platform rotation the target centre moves laterally by one common translation.
    platform = next(
        i for i, (_, stance, _) in enumerate(ends) if min(p[0][0] for p in stance.values()) > 1.65
    )
    for leg in mapped[platform][1]:
        delta = mapped[platform][1][leg][0] - ends[platform][1][leg][0]
        np.testing.assert_allclose(delta, [0.0, 0.072, 0.0], atol=1e-12)
    np.savez(path, **{**cache, "time": nominal})
    with pytest.raises(ValueError, match="fingerprint"):
        verified_landings(info, path, ends, anchor, 50.0, 0.19)
    with pytest.raises(ValueError, match="before the fixed"):
        scheduled_landings({**cache, "time": nominal * 2}, ends, anchor, 50.0, 0.19)
    assert scheduled_landings({"time": nominal}, ends, anchor, 50.0, 0.19)[0] is ends
