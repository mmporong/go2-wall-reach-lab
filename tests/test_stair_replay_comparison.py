import json

import numpy as np


def test_rejudge_uses_the_recorded_track_end_for_off_grid_durations(monkeypatch):
    monkeypatch.syspath_prepend("tools")
    from verify_stair_replay import recorded_task_duration

    motion = {"boundaries_s": {"duration": 29.25}}
    assert recorded_task_duration(motion) == 1462 * 0.02
    assert recorded_task_duration({**motion, "track_duration_s": 29.25}) == 29.25
    assert recorded_task_duration({"boundaries_s": {"duration": 26.0}}) == 26.0


def test_compare_preserves_signed_zero_and_effective_servo_period(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend("tools")
    from compare_stair_replays import compare

    first, second = tmp_path / "first", tmp_path / "second"
    scene = {"timestep_s": 0.005, "source_sha256": {}}
    for folder in (first, second):
        folder.mkdir()
        (folder / "scene.json").write_text(json.dumps(scene), encoding="utf-8")
        np.savez_compressed(folder / "mission.npz", time_s=[0.005], force=[0.0])
    assert compare(first, second)["exact_raw_file_match"]

    scene["actuation_period_s"] = 0.010
    (second / "scene.json").write_text(json.dumps(scene), encoding="utf-8")
    np.savez_compressed(second / "mission.npz", time_s=[0.005], force=[-0.0])
    result = compare(first, second)
    assert result["raw_differences"] == {"force": {"first_sample": 0}}
    assert result["scene_field_differences"] == ["actuation_period_s"]
    assert not result["same_scene_and_common_samples"]

    scene.update(
        jaw_load_bias_m=0.0005,
        stance_spring_gain_n_per_m=2500,
        stance_spring_active_s=[5.0, 21.25],
        extra_settle_s=2.0,
    )
    (second / "scene.json").write_text(json.dumps(scene), encoding="utf-8")
    assert set(compare(first, second)["scene_field_differences"]) == {
        "actuation_period_s",
        "jaw_load_bias_m",
        "stance_spring_gain_n_per_m",
        "stance_spring_active_s",
        "extra_settle_s",
    }
