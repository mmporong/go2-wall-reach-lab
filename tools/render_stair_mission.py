"""Render and summarize one RBQ stair-valve mission.

Usage:
  python tools/render_stair_mission.py RUN_DIR [OUT.mp4] [--start S] [--end S]

RUN_DIR contains ``scene.json`` and ``mission.npz``. The default video is
``RUN_DIR/mission.mp4``; the default companion files are ``heatmap.html`` and ``peaks.json``.
The same command and metrics render a full mission or a short failure/stage window.
"""

import argparse
import csv
import html
import json
import shutil
import subprocess
from pathlib import Path

import mujoco
import numpy as np
from stair_mission_limits import apply_motor_torque_ranges

from go2_wall import stair_valve
from go2_wall.stair_loads import FOOT_NAMES, JOINT_NAMES, MOUNT_WRENCH_FIELDS, SURFACE_NAMES
from go2_wall.statics import torque_limits

WIDTH, HEIGHT, FPS = 1280, 720, 25
BIN_S = 0.5
STAGES_KO = {
    "prewalk": "작업 자세까지 보행",
    "lower": "몸통 낮춤",
    "position": "밸브 작업 자세로 몸통 이동",
    "approach": "손 접근",
    "contact": "파지 시도",
    "operate": "회전",
    "settle": "정착",
    "hold": "유지",
    "release": "손 놓기",
    "retract": "팔 접기",
    "return": "조작 후 보행",
    "station": "작업 발판 정지 구간",
}
REQUIRED = (
    "time_s",
    "stage",
    "qpos",
    "qvel",
    "ctrl",
    "torque_nm",
    "foot_force_world_n",
    "tread_load_n",
    "joint_force_world_n",
    "joint_moment_world_nm",
    "joint_off_axis_bending_nm",
    "joint_reaction_n",
    "rb1_mount_wrench_world",
    "foot_surface_force_world_n",
    "valve_angle_deg",
    "valve_speed_rad_s",
    "hinge_friction_torque_nm",
    "pad_closing_torque_nm",
    "pad_normal_force_n",
)
RAMP = ("#dbeafe", "#93c5fd", "#3b82f6", "#1d4ed8", "#172554")


def load_run(folder: Path) -> tuple[dict, dict[str, np.ndarray]]:
    manifest = json.loads((folder / "scene.json").read_text(encoding="utf-8"))
    with np.load(folder / "mission.npz", allow_pickle=False) as saved:
        mission = {name: saved[name] for name in saved.files}
    missing = [name for name in REQUIRED if name not in mission]
    if missing:
        raise ValueError(f"mission.npz is missing: {', '.join(missing)}")
    count = len(mission["time_s"])
    if count == 0 or any(len(mission[name]) != count for name in REQUIRED):
        raise ValueError("all mission arrays must share a non-empty time axis")
    if np.any(np.diff(mission["time_s"]) <= 0):
        raise ValueError("time_s must be strictly increasing")
    return manifest, mission


def build_model(manifest: dict) -> tuple[mujoco.MjModel, mujoco.MjData]:
    settings = manifest["settings"]
    model, data = stair_valve.build_grasp_scene(
        settings["slope_deg"],
        settings["rise_m"],
        manifest["centre_m"],
        manifest["start_deg"],
        manifest["sense"],
        settings["handle_length_m"],
        settings["resistance_nm"],
        floor_mu=settings["floor_mu"],
        pad_mu=settings["pad_mu"],
        finger_force_n=settings["finger_force_n"],
        slide_loss_n=settings["slide_loss_n"],
    )
    model.opt.timestep = manifest["timestep_s"]
    model.opt.impratio = manifest["impratio"]
    if "joint_limits_nm" in manifest:
        apply_motor_torque_ranges(model, manifest["joint_limits_nm"])
    return model, data


def stage_labels(stage: np.ndarray, manifest: dict) -> np.ndarray:
    if np.issubdtype(stage.dtype, np.integer):
        names = manifest.get("stage_names")
        if not names or np.any((stage < 0) | (stage >= len(names))):
            raise ValueError("numeric stage values require matching scene.json stage_names")
        return np.asarray(names)[stage]
    return stage.astype(str)


def mission_window(
    mission: dict[str, np.ndarray], start: float, end: float
) -> dict[str, np.ndarray]:
    """Return the inclusive time-window view used by every companion artifact."""
    count = len(mission["time_s"])
    mask = (mission["time_s"] >= start) & (mission["time_s"] <= end)
    if not mask.any():
        raise ValueError("mission window contains no samples")
    if mask.all():
        return mission
    return {
        name: value[mask] if value.ndim and len(value) == count else value
        for name, value in mission.items()
    }


def _peak(times, stages, values, labels=None) -> dict:
    flat = int(np.nanargmax(values))
    index = np.unravel_index(flat, values.shape)
    sample = index[0]
    result = {
        "value": float(values[index]),
        "time_s": float(times[sample]),
        "stage": str(stages[sample]),
        "sample_index": int(sample),
    }
    if labels is not None and len(index) > 1:
        result["item"] = str(labels[index[1]])
    return result


def torque_ratios(manifest, mission):
    limits = np.asarray(manifest.get("joint_limits_nm", torque_limits("rb1")))
    if limits.shape != (18,) or not np.isfinite(limits).all() or np.any(limits <= 0):
        raise ValueError("The run must specify positive torque limits for all 18 joints")
    return np.abs(mission["torque_nm"]) / limits


def peak_summary(manifest: dict, mission: dict[str, np.ndarray]) -> dict:
    times = mission["time_s"]
    stages = stage_labels(mission["stage"], manifest)
    ratio = torque_ratios(manifest, mission)
    foot = np.linalg.norm(mission["foot_surface_force_world_n"], axis=-1)
    foot_labels = [
        f"{foot_name}/{surface}" for foot_name in FOOT_NAMES for surface in SURFACE_NAMES
    ]
    mount = mission["rb1_mount_wrench_world"]
    metrics = {
        "joint_torque_nm": _peak(times, stages, np.abs(mission["torque_nm"]), JOINT_NAMES),
        "joint_torque_ratio": _peak(times, stages, ratio, JOINT_NAMES),
        "joint_off_axis_bending_nm": _peak(
            times, stages, mission["joint_off_axis_bending_nm"], JOINT_NAMES
        ),
        "joint_reaction_n": _peak(times, stages, mission["joint_reaction_n"], JOINT_NAMES),
        "rb1_mount_force_n": _peak(times, stages, np.linalg.norm(mount[:, :3], axis=1)),
        "rb1_mount_moment_nm": _peak(times, stages, np.linalg.norm(mount[:, 3:], axis=1)),
        "foot_surface_force_n": _peak(times, stages, foot.reshape(len(times), -1), foot_labels),
        "hinge_friction_torque_nm": _peak(
            times, stages, np.abs(mission["hinge_friction_torque_nm"])
        ),
        "pad_closing_torque_nm": _peak(times, stages, np.abs(mission["pad_closing_torque_nm"])),
        "pad_normal_force_n": _peak(
            times, stages, mission["pad_normal_force_n"], ("upper", "lower")
        ),
    }
    if "pad_closing_tangent_force_n" in mission:
        metrics["pad_closing_tangent_force_n"] = _peak(
            times, stages, mission["pad_closing_tangent_force_n"]
        )
    return {
        "time_range_s": [float(times[0]), float(times[-1])],
        "mission_seconds": float(times[-1] - times[0] + manifest["timestep_s"]),
        "mount_reference": "RB1_Base origin; force XYZ then moment XYZ in world axes",
        "metrics": metrics,
    }


def load_rows(manifest, mission):
    times = mission["time_s"]
    stages = stage_labels(mission["stage"], manifest)
    feet = [f"{foot}/{surface}" for foot in FOOT_NAMES for surface in SURFACE_NAMES]
    mount = mission["rb1_mount_wrench_world"]
    groups = [
        ("joint_torque", "N m", JOINT_NAMES, mission["torque_nm"]),
        ("joint_torque_ratio", "1", JOINT_NAMES, torque_ratios(manifest, mission)),
        ("joint_reaction", "N", JOINT_NAMES, mission["joint_reaction_n"]),
        ("off_axis_bending", "N m", JOINT_NAMES, mission["joint_off_axis_bending_nm"]),
        (
            "foot_surface_reaction",
            "N",
            feet,
            np.linalg.norm(mission["foot_surface_force_world_n"], axis=-1).reshape(len(times), -1),
        ),
        ("foot_surface_vertical", "N", feet, mission["tread_load_n"].reshape(len(times), -1)),
        ("mount_force", "N", MOUNT_WRENCH_FIELDS[:3], mount[:, :3]),
        ("mount_moment", "N m", MOUNT_WRENCH_FIELDS[3:], mount[:, 3:]),
        ("hinge_resistance", "N m", ("hinge",), mission["hinge_friction_torque_nm"][:, None]),
        ("pad_closing_torque", "N m", ("pads",), mission["pad_closing_torque_nm"][:, None]),
        ("pad_normal_force", "N", ("upper", "lower"), mission["pad_normal_force_n"]),
    ]
    if "pad_closing_tangent_force_n" in mission:
        groups.append(
            (
                "pad_closing_tangent_force",
                "N",
                ("pads",),
                mission["pad_closing_tangent_force_n"][:, None],
            )
        )
    for metric, unit, names, values in groups:
        for column, name in enumerate(names):
            series = values[:, column]
            index = int(np.argmax(np.abs(series)))
            yield (
                metric,
                name,
                unit,
                float(series[index]),
                float(times[index]),
                str(stages[index]),
            )


def _binned(times: np.ndarray, values: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    edges = times[0] + np.arange(int((times[-1] - times[0]) / BIN_S) + 2) * BIN_S
    boundaries = np.searchsorted(times, edges)
    boundaries[-1] = len(times)
    rows = np.zeros((values.shape[1], len(edges) - 1))
    for index, (start, end) in enumerate(zip(boundaries[:-1], boundaries[1:], strict=True)):
        if start < end:
            rows[:, index] = values[start:end].max(axis=0)
    return edges, rows


def _colour(value: float, top: float) -> str:
    share = min(max(value / top, 0.0), 1.0) if top else 0.0
    return RAMP[min(int(share * len(RAMP)), len(RAMP) - 1)]


def _heat_table(title: str, times: np.ndarray, values: np.ndarray, labels, unit: str) -> str:
    edges, rows = _binned(times, values)
    top = float(rows.max())
    body = []
    stride = max(1, (len(edges) - 1) // 8)
    ticks = "".join(
        f'<th colspan="{min(stride, len(edges) - 1 - i)}">{edges[i]:.1f} s</th>'
        for i in range(0, len(edges) - 1, stride)
    )
    for label, row in zip(labels, rows):
        cells = "".join(
            f'<td style="background:{_colour(float(value), top)}" '
            f'title="{edges[index]:.1f}s · {value:.3g}{unit}"></td>'
            for index, value in enumerate(row)
        )
        body.append(f"<tr><th>{html.escape(str(label))}</th>{cells}</tr>")
    return (
        f"<section><h2>{html.escape(title)}</h2><div class=scroll><table>"
        f"<thead><tr><th>물리 시각</th>{ticks}</tr></thead>{''.join(body)}</table></div></section>"
    )


def heatmap_page(manifest: dict, mission: dict[str, np.ndarray]) -> str:
    times = mission["time_s"]
    ratio = torque_ratios(manifest, mission)
    foot = np.linalg.norm(mission["foot_surface_force_world_n"], axis=-1).max(axis=2)
    tread = mission["tread_load_n"].max(axis=1)
    mount = np.abs(mission["rb1_mount_wrench_world"])
    pad_forces = mission["pad_normal_force_n"]
    pad_labels = ["위 패드 법선", "아래 패드 법선"]
    if "pad_closing_tangent_force_n" in mission:
        pad_forces = np.column_stack((pad_forces, np.abs(mission["pad_closing_tangent_force_n"])))
        pad_labels.append("접선 합력 절댓값")
    stages = stage_labels(mission["stage"], manifest)
    sections = [
        _heat_table("관절 토크 절댓값", times, np.abs(mission["torque_nm"]), JOINT_NAMES, " N·m"),
        _heat_table("관절 토크 비율", times, ratio, JOINT_NAMES, ""),
        _heat_table("관절 반력", times, mission["joint_reaction_n"], JOINT_NAMES, " N"),
        _heat_table(
            "관절 비축 굽힘 모멘트",
            times,
            mission["joint_off_axis_bending_nm"],
            JOINT_NAMES,
            "N·m",
        ),
        _heat_table("발별 최대 지지면 반력", times, foot, FOOT_NAMES, "N"),
        _heat_table("지지면별 최대 수직 반력", times, tread, SURFACE_NAMES, "N"),
        _heat_table("장착부 힘의 축별 절댓값", times, mount[:, :3], ("X", "Y", "Z"), " N"),
        _heat_table("장착부 모멘트의 축별 절댓값", times, mount[:, 3:], ("X", "Y", "Z"), " N·m"),
        _heat_table("패드 접촉력", times, pad_forces, pad_labels, " N"),
        _heat_table(
            "밸브와 파지 토크",
            times,
            np.column_stack(
                (
                    np.abs(mission["hinge_friction_torque_nm"]),
                    np.abs(mission["pad_closing_torque_nm"]),
                )
            ),
            (
                "힌지 저항",
                "패드 열림 토크" if manifest.get("valve_operation") == "open" else "패드 닫힘 토크",
            ),
            " N·m",
        ),
    ]
    stage_text = " → ".join(STAGES_KO.get(stage, stage) for stage in dict.fromkeys(stages.tolist()))
    return (
        "<!doctype html><html lang=ko><meta charset=utf-8><style>"
        "body{margin:0;background:#f7f8fa;font:13px Malgun Gothic,sans-serif;color:#172033}"
        "main{max-width:1200px;margin:auto;padding:28px;background:white}h1{font-size:22px}"
        ".scroll{overflow:auto}table{border-collapse:collapse}th{text-align:right;white-space:nowrap}"
        "th,td{height:15px;padding:0 4px}td{min-width:5px;border-right:1px solid white}"
        "</style><main><h1>RBQ 계단 밸브 임무 하중</h1>"
        f"<p>{html.escape(stage_text)}</p><p>각 칸은 0.5초 안의 최댓값입니다. "
        "장착부 6축은 RB1_Base 원점 기준이며 방향은 세계 좌표계를 따릅니다.</p>"
        f"{''.join(sections)}</main></html>"
    )


def _rgba(hex_colour: str) -> list[float]:
    return [int(hex_colour[index : index + 2], 16) / 255 for index in (1, 3, 5)] + [1.0]


def _heat_targets(model: mujoco.MjModel) -> list[list[int]]:
    targets = []
    for name in JOINT_NAMES:
        body = model.jnt_bodyid[model.joint(name).id]
        geoms = [index for index in range(model.ngeom) if model.geom_bodyid[index] == body]
        model.geom_matid[geoms] = -1
        targets.append(geoms)
    return targets


def _encoder(output: Path, subtitle: Path):
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        subtitle_arg, output_arg = subtitle.as_posix(), output.as_posix()
        command = [ffmpeg]
    else:
        drive, tail = subtitle.resolve().as_posix().split(":", 1)
        subtitle_arg = f"/mnt/{drive.lower()}{tail}"
        drive, tail = output.resolve().as_posix().split(":", 1)
        output_arg = f"/mnt/{drive.lower()}{tail}"
        command = ["wsl.exe", "-e", "ffmpeg"]
    command += [
        "-y",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{WIDTH}x{HEIGHT}",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-vf",
        f"subtitles={subtitle_arg}:fontsdir=/mnt/c/Windows/Fonts",
        "-c:v",
        "libx264",
        "-crf",
        "24",
        "-pix_fmt",
        "yuv420p",
        output_arg,
    ]
    return subprocess.Popen(command, stdin=subprocess.PIPE)


def _clock(seconds: float) -> str:
    total = round(seconds * 100)
    hours, rest = divmod(total, 360000)
    minutes, rest = divmod(rest, 6000)
    return f"{hours}:{minutes:02d}:{rest // 100:02d}.{rest % 100:02d}"


def video_samples(times, start, end, speed):
    stamps = np.arange(start, end, speed / FPS)
    return np.minimum(np.searchsorted(times, stamps), len(times) - 1)


def _subtitles(
    path: Path,
    manifest: dict,
    mission: dict,
    start: float,
    end: float,
    speed: float,
    walking_metrics: bool = False,
    mount_stress=None,
    body_stress=None,
) -> None:
    times = mission["time_s"]
    stages = stage_labels(mission["stage"], manifest)
    ratio = torque_ratios(manifest, mission)
    foot = np.linalg.norm(mission["foot_surface_force_world_n"], axis=-1).max(axis=(1, 2))
    lines = [
        "[Script Info]",
        "ScriptType: v4.00+",
        f"PlayResX: {WIDTH}",
        f"PlayResY: {HEIGHT}",
        "",
        "[V4+ Styles]",
        (
            "Format: Name, Fontname, Fontsize, PrimaryColour, OutlineColour, BackColour, "
            "Bold, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV"
        ),
        ("Style: Box,Malgun Gothic,25,&H00FFFFFF,&H00000000,&H60000000,0,3,2,0,7,24,24,20"),
        ("Style: LegendName,Malgun Gothic,16,&H00FFFFFF,&H00000000,&H60000000,0,3,1,0,9,0,0,0"),
        ("Style: LegendTick,Malgun Gothic,15,&H00FFFFFF,&H00000000,&H60000000,0,3,1,0,8,0,0,0"),
        "",
        "[Events]",
        "Format: Layer, Start, End, Style, Text",
    ]
    extent = {
        "approach": "접근 구간",
        "through-task": "조작 구간 포함",
        "full": "전체 재생",
        "open-at-station": "밸브 개방 후 발판 정지",
    }
    title = extent.get(manifest.get("extent"), "물리 재생")
    if start > times[0] or end < times[-1]:
        title = "구간 발췌"
    for frame, index in enumerate(video_samples(times, start, end, speed)):
        stage = STAGES_KO.get(stages[index], stages[index])
        if body_stress is not None:
            values, _, _ = body_stress
            link = int(np.argmax(values[index]))
            text = (
                f"{title} · {stage} · 원시각 {times[index]:.3f}s · {speed:g}×\\N"
                f"사지 가정 단면 최대 {JOINT_NAMES[link]} {values[index, link]:.2f}MPa"
                f" · 발판 {foot[index]:.1f}N · 밸브 {mission['valve_angle_deg'][index]:.2f}°\\N"
                "차체 실제 메시 픽셀 · 4고관절+별도 장착판 가정의 5점 공간보간 추정"
            )
        else:
            torque = np.abs(mission["torque_nm"][index]).max()
            bending = mission["joint_off_axis_bending_nm"][index].max()
            hinge = mission["hinge_friction_torque_nm"][index]
            pad = mission["pad_closing_torque_nm"][index]
            upper, lower = mission["pad_normal_force_n"][index]
            text = (
                f"{title} {end - start:.1f}초 · {speed:g}× 재생 · {stage} "
                f"· 원시각 {times[index]:.3f}s\\N"
                f"최대 축 토크 {torque:.1f}N·m  "
                f"최대 한계 사용률 {ratio[index].max() * 100:.1f}%\\N"
                f"최대 비축 굽힘 {bending:.1f}N·m\\N"
                f"발판 반력 {foot[index]:.1f}N  "
                f"밸브 {mission['valve_angle_deg'][index]:.2f}°\\N"
                f"힌지 {hinge:.2f}N·m  패드 {pad:.2f}N·m\\N"
                f"패드 법선력  위 {upper:.1f}N  아래 {lower:.1f}N"
            )
            if walking_metrics and "stance_slip_m" in mission:
                text += (
                    f"\\N지금까지 최대 지지발 미끄러짐 "
                    f"{mission['stance_slip_m'][index] * 1000:.3f}mm"
                )
            if walking_metrics and "unexpected_contact_force_n" in mission:
                text += f"\\N비허용 접촉력 {mission['unexpected_contact_force_n'][index]:.2f}N"
            if mount_stress is not None:
                values, scale = mount_stress
                text += (
                    f"\\N가정 장착판 등가응력 {values[index]:.2f}MPa "
                    f"· 장착점 색 0~{scale:g}MPa"
                )
        subtitle_start = _clock(frame / FPS)
        subtitle_end = _clock((frame + 1) / FPS)
        lines.append(f"Dialogue: 0,{subtitle_start},{subtitle_end},Box,{text}")
    if body_stress is not None:
        finish = _clock((end - start) / speed)
        prefix = f"Dialogue: 1,0:00:00.00,{finish}"
        lines.append(f"{prefix},LegendName,{{\\pos(920,661)}}차체 MPa")
        lines.append(f"{prefix},LegendName,{{\\pos(920,691)}}사지 MPa")
        for x, chassis, limb in zip(
            (930, 1010, 1091, 1171, 1251),
            (0, 20, 40, 60, 80),
            (0, 5, 10, 15, 20),
            strict=True,
        ):
            lines.append(f"{prefix},LegendTick,{{\\pos({x},641)}}{chassis}")
            lines.append(f"{prefix},LegendTick,{{\\pos({x},671)}}{limb}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def render_video(
    manifest: dict,
    mission: dict,
    output: Path,
    start: float,
    end: float,
    speed: float = 1.0,
    valve_view: bool = False,
    follow_base: bool = False,
    body_stress: bool = False,
) -> None:
    model, data = build_model(manifest)
    if mission["qpos"].shape[1] != model.nq:
        raise ValueError("qpos width does not match scene model")
    model.vis.global_.offwidth, model.vis.global_.offheight = WIDTH, HEIGHT
    model.vis.headlight.ambient[:] = [0.5, 0.5, 0.5]
    renderer = mujoco.Renderer(model, HEIGHT, WIDTH)
    mount_stress = None
    body_values = None
    chassis_values = None
    body_helpers = None
    targets = []
    base_geoms = []
    finger_geoms = []
    if body_stress:
        from stair_body_stress import (
            CHASSIS_MPA_SCALE,
            MPA_SCALE,
            chassis_source_series,
            colour_chassis_pixels,
            link_geom_targets,
            link_stress_series,
            paint_fixed_legend,
            rainbow_rgb,
        )

        values = link_stress_series(mission)
        body_values = values["equivalent_mpa"]
        chassis_values = chassis_source_series(mission, body_values)
        body_helpers = (
            MPA_SCALE,
            CHASSIS_MPA_SCALE,
            colour_chassis_pixels,
            paint_fixed_legend,
            rainbow_rgb,
        )
        targets = link_geom_targets(model)
        for geoms in targets:
            model.geom_matid[geoms] = -1
        base_body = model.body("base").id
        base_geoms = [
            index for index in range(model.ngeom) if model.geom_bodyid[index] == base_body
        ]
        for name in ("RB1_finger_upper", "RB1_finger_lower"):
            body = model.body(name).id
            finger_geoms.extend(
                index for index in range(model.ngeom) if model.geom_bodyid[index] == body
            )
        model.geom_matid[finger_geoms] = -1
        for name in ("stringerL", "stringerR"):
            model.geom(name).rgba[3] = 0.16
    elif manifest.get("valve_operation") == "open":
        from stair_stress_heatmap import add_mount_marker, stress_series

        from go2_wall.robot import load_parameters

        scale = float(load_parameters()["aluminum_6061_t6_yield_mpa"]["value"])
        mount_stress = (stress_series(mission)["von_mises_mpa"], scale)
        for name in ("stringerL", "stringerR"):
            model.geom(name).rgba[3] = 0.16
    else:
        targets = _heat_targets(model)
    subtitle = output.with_suffix(".ass")
    _subtitles(
        subtitle,
        manifest,
        mission,
        start,
        end,
        speed,
        walking_metrics=follow_base,
        mount_stress=mount_stress,
        body_stress=(body_values, body_helpers[0], body_helpers[1]) if body_stress else None,
    )
    encoder = _encoder(output, subtitle)
    camera = mujoco.MjvCamera()
    settings = manifest["settings"]
    run = settings["rise_m"] / np.tan(np.radians(settings["slope_deg"])) * 10
    camera.lookat[:] = [run / 2, 0.0, settings["rise_m"] * 5]
    camera.distance, camera.azimuth, camera.elevation = max(3.0, run * 1.5), 50, -15
    if valve_view:
        camera.lookat[:] = np.asarray(manifest["centre_m"]) + [-0.04, 0.0, -0.05]
        camera.distance, camera.azimuth, camera.elevation = 0.64, 75, -14
    elif follow_base:
        camera.distance, camera.azimuth, camera.elevation = 2.45, 65, -20
    times = mission["time_s"]
    ratio = torque_ratios(manifest, mission)
    samples = video_samples(times, start, end, speed)
    surface_checks = []
    check_frames = set()
    if body_stress and follow_base:
        check_frames = {
            int(np.argmin(np.abs(times[samples] - target)))
            for target in (35.205, 66.242)
            if times[samples[0]] <= target <= times[samples[-1]]
        }
    for frame_number, index in enumerate(samples):
        data.qpos[:] = mission["qpos"][index]
        data.qvel[:] = mission["qvel"][index]
        if follow_base:
            camera.lookat[:] = data.qpos[:3]
        for joint, geoms in enumerate(targets):
            if body_stress:
                model.geom_rgba[geoms, :3] = body_helpers[4](body_values[index, joint])
                model.geom_rgba[geoms, 3] = 1.0
            else:
                model.geom_rgba[geoms] = _rgba(_colour(float(ratio[index, joint]), 1.0))
        if body_stress:
            model.geom_rgba[finger_geoms, :3] = body_helpers[4](body_values[index, -1])
            model.geom_rgba[finger_geoms, 3] = 1.0
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera)
        if mount_stress is not None:
            add_mount_marker(
                renderer.scene, data.body("RB1_Base").xpos, mount_stress[0][index], mount_stress[1]
            )
        frame = renderer.render().copy()
        if body_stress:
            renderer.enable_segmentation_rendering()
            segmentation = renderer.render().copy()
            renderer.disable_segmentation_rendering()
            renderer.enable_depth_rendering()
            depth = renderer.render().copy()
            renderer.disable_depth_rendering()
            metrics = body_helpers[2](
                frame,
                segmentation,
                depth,
                renderer.scene.camera[0],
                data.body("base"),
                tuple(base_geoms),
                chassis_values[index],
            )
            if frame_number in check_frames:
                surface_checks.append({"time_s": float(times[index]), **metrics})
            body_helpers[3](frame)
        encoder.stdin.write(frame.tobytes())
    encoder.stdin.close()
    code = encoder.wait()
    renderer.close()
    if code:
        raise RuntimeError(f"ffmpeg exited with {code}")
    if body_stress:
        surface = {
            "method": "MuJoCo geom segmentation plus depth reprojected to base-local coordinates",
            "base_geom_ids": base_geoms,
            "added_overlay_geoms": 0,
            "samples": surface_checks,
        }
        if len(surface_checks) == 2:
            surface["visible_mean_change_mpa"] = abs(
                surface_checks[1]["visible_mean_mpa"]
                - surface_checks[0]["visible_mean_mpa"]
            )
        output.with_suffix(".surface.json").write_text(
            json.dumps(surface, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="directory with scene.json and mission.npz")
    parser.add_argument("output", type=Path, nargs="?", help="default: RUN_DIR/mission.mp4")
    parser.add_argument(
        "--start", type=float, help="first physical timestamp; default: first sample"
    )
    parser.add_argument("--end", type=float, help="last physical timestamp; default: last sample")
    parser.add_argument(
        "--no-video", action="store_true", help="write the heatmap, peaks and load table"
    )
    camera = parser.add_mutually_exclusive_group()
    camera.add_argument(
        "--valve-view", action="store_true", help="show the valve and both pads up close"
    )
    camera.add_argument(
        "--follow-base", action="store_true", help="keep the robot in frame from floor to platform"
    )
    parser.add_argument("--speed", type=float, default=1.0, help="video speed; default: 1")
    parser.add_argument(
        "--body-stress",
        action="store_true",
        help="colour chassis, leg and arm surfaces by conditional six-axis link stress",
    )
    args = parser.parse_args()
    manifest, mission = load_run(args.run_dir)
    start = float(mission["time_s"][0] if args.start is None else args.start)
    end = float(mission["time_s"][-1] if args.end is None else args.end)
    if not mission["time_s"][0] <= start < end <= mission["time_s"][-1]:
        parser.error("window must lie inside time_s and have start < end")
    if args.speed <= 0:
        parser.error("speed must be positive")
    output = args.output or args.run_dir / "mission.mp4"
    custom_window = args.start is not None or args.end is not None or args.output is not None
    peaks = output.with_suffix(".peaks.json") if custom_window else args.run_dir / "peaks.json"
    heatmap = (
        output.with_suffix(".heatmap.html") if custom_window else args.run_dir / "heatmap.html"
    )
    view = mission_window(mission, start, end)
    peaks.write_text(
        json.dumps(peak_summary(manifest, view), indent=2, ensure_ascii=False), encoding="utf-8"
    )
    heatmap.write_text(heatmap_page(manifest, view), encoding="utf-8")
    loads = output.with_suffix(".loads.csv") if custom_window else args.run_dir / "loads.csv"
    with loads.open("w", encoding="utf-8", newline="") as stream:
        table = csv.writer(stream)
        table.writerow(
            ("quantity", "component", "unit", "value_at_absolute_peak", "time_s", "stage")
        )
        table.writerows(load_rows(manifest, view))
    if not args.no_video:
        render_video(
            manifest,
            mission,
            output,
            start,
            end,
            args.speed,
            args.valve_view,
            args.follow_base,
            args.body_stress,
        )


if __name__ == "__main__":
    main()
