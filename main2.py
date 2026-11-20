# -*- coding: utf-8 -*-
"""
Joint X/Y-section exhaust pipe route planner.

Outputs:
- outputs/route_bidirectional.json
- outputs/route_bidirectional.html
- outputs/route_bidirectional_distance.png
"""

from __future__ import annotations

import json
import heapq
import itertools
import math
import time
from bisect import bisect_left, bisect_right
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np
from shapely.geometry import box

import settings
from clamp_geometry import clamp_records
from common_space import html_aspect_ratio, html_x_range, load_json, load_step_meshes_for_html, save_json
from hanger_utils import hard_waypoint_report, hanger_distance_report, settings_hanger_points


def import_shapely():
    try:
        from shapely.geometry import Point, Polygon
        from shapely.ops import nearest_points
        return Point, Polygon, nearest_points
    except Exception as exc:
        raise ImportError("缺少 shapely，请安装：python -m pip install shapely") from exc


Point, Polygon, nearest_points = import_shapely()


OUTPUT_DIR = Path(getattr(settings, "OUTPUT_DIR", settings.PROJECT_DIR / "outputs"))
BIDIR_RESULT_JSON = Path(getattr(settings, "BIDIR_RESULT_JSON", OUTPUT_DIR / "route_bidirectional.json"))
BIDIR_HTML = Path(getattr(settings, "BIDIR_HTML", OUTPUT_DIR / "route_bidirectional.html"))
BIDIR_DISTANCE_PNG = Path(getattr(settings, "BIDIR_DISTANCE_PNG", OUTPUT_DIR / "route_bidirectional_distance.png"))

STATE_KEEP = int(getattr(settings, "BIDIR_STATE_KEEP", 12))
SEGMENT_SAMPLE_STEP = float(getattr(settings, "ROUTE_SEGMENT_SAMPLE_STEP", 8.0))
LOOKAHEAD_SECTIONS = int(getattr(settings, "BIDIR_LOOKAHEAD_SECTIONS", 4))

SOFT_BAD_WEIGHT = float(getattr(settings, "SOFT_BAD_WEIGHT", 18000.0))
ENGINEER_SOFT_BAD_WEIGHT = float(getattr(settings, "ENGINEER_SOFT_BAD_WEIGHT", 1800.0))
HARD_BAD_WEIGHT = float(getattr(settings, "HARD_BAD_WEIGHT", 260000.0))
BEND_ANGLE_RECOMMENDED_DEG = float(getattr(settings, "BEND_ANGLE_RECOMMENDED_DEG", 10.0))
BEND_ANGLE_MINIMUM_DEG = float(getattr(settings, "BEND_ANGLE_MINIMUM_DEG", 5.0))

SMALL_STEP = float(getattr(settings, "BIDIR_SMALL_STEP", 42.0))
MEDIUM_STEP = float(getattr(settings, "BIDIR_MEDIUM_STEP", 78.0))
LARGE_Y_STEP = float(getattr(settings, "BIDIR_LARGE_Y_STEP", 125.0))

TRUNK_STEP_DY_LIMIT = float(getattr(settings, "BIDIR_TRUNK_STEP_DY_LIMIT", 45.0))
TRUNK_STEP_DZ_LIMIT = float(getattr(settings, "BIDIR_TRUNK_STEP_DZ_LIMIT", 28.0))
TRUNK_CLEAR_STRAIGHT_BONUS = float(getattr(settings, "BIDIR_TRUNK_CLEAR_STRAIGHT_BONUS", 520.0))

MIN_BRANCH_PROGRESS = float(getattr(settings, "BIDIR_MIN_BRANCH_PROGRESS", 0.58))
BRANCH_FORCE_AFTER_PROGRESS = float(getattr(settings, "BIDIR_BRANCH_FORCE_AFTER_PROGRESS", 0.86))
BRANCH_BLEND_DISTANCE = float(getattr(settings, "BIDIR_BRANCH_BLEND_DISTANCE", 520.0))
BRANCH_TRIGGER_AREA_RATIO = float(getattr(settings, "BIDIR_BRANCH_TRIGGER_AREA_RATIO", 0.30))

Z_OVERSHOOT_ALLOW = float(getattr(settings, "BIDIR_Z_OVERSHOOT_ALLOW", 28.0))
Z_UP_PENALTY = float(getattr(settings, "BIDIR_Z_UP_PENALTY", 18.0))
Z_ABOVE_GOAL_PENALTY = float(getattr(settings, "BIDIR_Z_ABOVE_GOAL_PENALTY", 120.0))
END_DIRECTION_WEIGHT = float(getattr(settings, "BIDIR_END_DIRECTION_WEIGHT", 1800.0))
DYNAMIC_CONNECT_DISTANCE = float(getattr(settings, "BIDIR_DYNAMIC_CONNECT_DISTANCE", 80.0))
DYNAMIC_MAX_STEPS = int(getattr(settings, "BIDIR_DYNAMIC_MAX_STEPS", 1000))


def dist(a, b) -> float:
    return float(np.linalg.norm(np.asarray(a, dtype=float) - np.asarray(b, dtype=float)))


def norm(v):
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    return v if n < 1e-9 else v / n


def angle_degrees(a, b) -> float:
    a = norm(a)
    b = norm(b)
    if np.linalg.norm(a) < 1e-9 or np.linalg.norm(b) < 1e-9:
        return 0.0
    c = max(-1.0, min(1.0, float(np.dot(a, b))))
    return float(math.degrees(math.acos(c)))


def path_length(path) -> float:
    pts = np.asarray(path, dtype=float)
    return float(sum(dist(a, b) for a, b in zip(pts[:-1], pts[1:])))


def remove_duplicate_points(path: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    path = np.asarray(path, dtype=float)
    if len(path) <= 1:
        return path
    out = [path[0]]
    for p in path[1:]:
        if dist(out[-1], p) > eps:
            out.append(p)
    return np.asarray(out, dtype=float)


def sample_segment(a, b, step: float) -> list[np.ndarray]:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    length = dist(a, b)
    count = max(1, int(math.ceil(length / max(float(step), 1e-6))))
    return [a + (b - a) * (i / count) for i in range(count + 1)]


def interpolate_point_at_x(a, b, x: float) -> np.ndarray:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    dx = b[0] - a[0]
    if abs(dx) < 1e-9:
        return a.copy()
    t = (float(x) - a[0]) / dx
    return a + t * (b - a)


def point_segment_distance_2d(p, a, b) -> float:
    p = np.asarray(p, dtype=float)
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / denom)))
    q = a + t * ab
    return float(np.linalg.norm(p - q))


def smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, float(t)))
    return t * t * (3.0 - 2.0 * t)


def half_progress(source: np.ndarray, target: np.ndarray, x: float) -> float:
    dx = float(target[0] - source[0])
    if abs(dx) < 1e-9:
        return 1.0
    return max(0.0, min(1.0, (float(x) - float(source[0])) / dx))


def get_start_dir() -> np.ndarray:
    start = np.asarray(settings.START, dtype=float)
    p = np.asarray(getattr(settings, "START_DIR_POINT", [start[0] + 10.0, start[1], start[2]]), dtype=float)
    return norm(p - start)


def get_goal_dir() -> np.ndarray:
    goal = np.asarray(settings.GOAL, dtype=float)
    p = np.asarray(getattr(settings, "GOAL_DIR_POINT", [goal[0] + 10.0, goal[1], goal[2]]), dtype=float)
    # Direction helper points consistently mean "from endpoint toward helper".
    # Therefore GOAL_DIR_POINT.y < GOAL.y requests a Y-negative arrival tangent.
    return norm(p - goal)


def load_space():
    if settings.SPACE_JSON.exists():
        return load_json(settings.SPACE_JSON)
    if settings.SPACE_CHECKPOINT_JSON.exists():
        return load_json(settings.SPACE_CHECKPOINT_JSON)
    raise FileNotFoundError("没有找到 outputs/planning_space.json 或 outputs/planning_space_checkpoint.json")


def section_polygons(space: dict, axis: str = "x", extra_clearance: float = 0.0) -> list[dict]:
    axis = str(axis).lower()
    records = space.get(f"{axis}_sections")
    if records is None and axis == "x":
        records = space.get("sections", [])
    records = records or []
    sections = []
    for sec in records:
        polys = []
        for reg in sec.get("free_regions", []):
            poly = Polygon(reg["polygon"], reg.get("holes", []))
            if not poly.is_valid:
                poly = poly.buffer(0)
            if extra_clearance > 0.0 and not poly.is_empty:
                poly = poly.buffer(-float(extra_clearance))
            if not poly.is_empty:
                polys.append(poly)
        area = sum(float(p.area) for p in polys)
        value = float(sec.get(axis, sec.get("value", 0.0)))
        item = {"axis": axis, "value": value, "polys": polys, "free_area": area, "raw": sec}
        item[axis] = value
        sections.append(item)
    return sections


def point_inside(section: dict, yz) -> bool:
    p = Point(float(yz[0]), float(yz[1]))
    return any(poly.contains(p) or poly.touches(p) for poly in section["polys"])


def nearest_free_point(section: dict, yz) -> Optional[np.ndarray]:
    p = Point(float(yz[0]), float(yz[1]))
    best = None
    best_d = 1e18
    for poly in section["polys"]:
        if poly.contains(p) or poly.touches(p):
            return np.array([float(p.x), float(p.y)], dtype=float)
        _a, b = nearest_points(p, poly)
        d = float(p.distance(b))
        if d < best_d:
            best_d = d
            best = np.array([float(b.x), float(b.y)], dtype=float)
    return best


def nearest_section_index(sections: list[dict], x: float) -> int:
    xs = np.array([s["x"] for s in sections], dtype=float)
    return int(np.argmin(np.abs(xs - float(x))))


def section_indices_between(sections: list[dict], x0: float, x1: float) -> list[int]:
    lo, hi = sorted([float(x0), float(x1)])
    return [i for i, s in enumerate(sections) if lo - 1e-6 <= s["x"] <= hi + 1e-6]


def hard_boundary_lines(section: dict) -> list[dict]:
    return section["raw"].get("hard_obstacle_section_lines", section["raw"].get("obstacle_section_lines", []))


def soft_boundary_lines(section: dict) -> list[dict]:
    return section["raw"].get("soft_obstacle_section_lines", [])


def point_hits_soft_boundary(section: dict, yz) -> tuple[bool, str | None]:
    if not bool(getattr(settings, "SOFT_OBSTACLE_ENABLED", True)):
        return False, None
    p = np.asarray(yz, dtype=float)
    best_name = None
    best_margin = 1e18
    for comp in soft_boundary_lines(section):
        buffer_radius = float(comp.get("buffer_radius", settings.PIPE_RADIUS + comp.get("clearance", 0.0)))
        for line in comp.get("lines", []):
            if len(line) < 2:
                continue
            for a, b in zip(line[:-1], line[1:]):
                d = point_segment_distance_2d(p, np.asarray(a, dtype=float), np.asarray(b, dtype=float))
                margin = d - buffer_radius
                if margin < best_margin:
                    best_margin = margin
                    best_name = comp.get("name", "soft")
                if d <= buffer_radius:
                    return True, comp.get("name", "soft")
    return False, best_name


def segment_check(sections: list[dict], a, b, sample_step: float = SEGMENT_SAMPLE_STEP) -> dict:
    hard_bad = 0
    soft_bad = 0
    total = 0
    names = []

    points = sample_segment(a, b, sample_step)
    for si in section_indices_between(sections, float(a[0]), float(b[0])):
        x = sections[si]["x"]
        points.append(interpolate_point_at_x(a, b, x))

    for p in points:
        si = nearest_section_index(sections, p[0])
        sec = sections[si]
        yz = [float(p[1]), float(p[2])]
        total += 1

        if not point_inside(sec, yz):
            hard_bad += 1
            names.append("hard_boundary")

        hit_soft, soft_name = point_hits_soft_boundary(sec, yz)
        if hit_soft:
            soft_bad += 1
            names.append(soft_name or "soft_boundary")

    return {
        "valid": hard_bad == 0 and soft_bad == 0,
        "engineering_valid": hard_bad == 0,
        "hard_bad": int(hard_bad),
        "soft_bad": int(soft_bad),
        "total": int(total),
        "names": names[:8],
    }


def local_area_ratio(sections: list[dict], idx: int, window: int = 6) -> float:
    lo = max(0, idx - window)
    hi = min(len(sections), idx + window + 1)
    areas = [float(s.get("free_area", 0.0)) for s in sections[lo:hi]]
    if not areas:
        return 1.0
    return float(sections[idx].get("free_area", 0.0)) / max(max(areas), 1.0)


@dataclass
class RouteProfile:
    name: str
    description: str
    allow_soft: bool
    meet_ratio: float
    meet_y_offset: float = 0.0
    meet_z_offset: float = 0.0
    y_bias: float = 0.0
    z_bias: float = 0.0
    goal_pull_w: float = 7.0
    length_w: float = 0.14
    turn_w: float = 7.0
    second_w: float = 12.0
    reverse_w: float = 850.0
    y_move_w: float = 3.6
    z_move_w: float = 3.8
    big_y_w: float = 55.0
    hard_w: float = HARD_BAD_WEIGHT
    soft_w: float = SOFT_BAD_WEIGHT
    joint_length_w: float = 1.0
    joint_turn_w: float = 0.0
    joint_diagonal_xy_w: float = 0.0


@dataclass
class State:
    cost: float
    point: np.ndarray
    prev: np.ndarray
    path: list[list[float]]
    logs: list[dict]
    branched: bool = False
    branch_x: Optional[float] = None


def make_profiles() -> list[RouteProfile]:
    return [
        RouteProfile(
            "01_bidir_balanced",
            "综合策略：硬约束优先，兼顾长度、转折数量和X/Y分布。",
            False,
            0.54,
            goal_pull_w=8.0,
            joint_length_w=1.0,
            joint_turn_w=18.0,
            joint_diagonal_xy_w=8.0,
        ),
        RouteProfile(
            "02_bidir_min_turn",
            "少转折策略：强惩罚方向变化，优先生成更少主转折点的路线。",
            False,
            0.54,
            goal_pull_w=7.2,
            joint_length_w=1.08,
            joint_turn_w=65.0,
            joint_diagonal_xy_w=10.0,
        ),
        RouteProfile(
            "03_bidir_shortest",
            "短距离策略：更重视总长度，允许为缩短距离接受更多局部调整。",
            False,
            0.52,
            goal_pull_w=9.0,
            joint_length_w=0.82,
            joint_turn_w=6.0,
            joint_diagonal_xy_w=3.0,
        ),
        RouteProfile(
            "04_bidir_axis_xy",
            "X/Y分布策略：抑制XY平面斜向步，倾向用X向和Y向分段完成绕行。",
            False,
            0.55,
            goal_pull_w=7.0,
            joint_length_w=1.02,
            joint_turn_w=14.0,
            joint_diagonal_xy_w=42.0,
        ),
        RouteProfile(
            "05_bidir_engineer_soft",
            "工程软边界策略：允许软边界惩罚通过，用于保留可工程评估的备选路线。",
            True,
            0.52,
            meet_z_offset=20.0,
            z_bias=12.0,
            goal_pull_w=9.5,
            length_w=0.12,
            turn_w=6.0,
            second_w=9.0,
            y_move_w=3.0,
            z_move_w=3.0,
            soft_w=ENGINEER_SOFT_BAD_WEIGHT,
        ),
    ]


def baseline_point(start: np.ndarray, goal: np.ndarray, ratio: float) -> np.ndarray:
    return start + float(ratio) * (goal - start)


def choose_meeting_point(profile: RouteProfile, sections: list[dict], start: np.ndarray, goal: np.ndarray) -> np.ndarray:
    base = baseline_point(start, goal, profile.meet_ratio)
    base[1] += profile.meet_y_offset
    base[2] += profile.meet_z_offset
    si = nearest_section_index(sections, base[0])
    sec = sections[si]
    yz = nearest_free_point(sec, [base[1], base[2]])
    if yz is None:
        yz = np.array([base[1], base[2]], dtype=float)
    return np.array([sec["x"], float(yz[0]), float(yz[1])], dtype=float)


def trunk_projection_point(source: np.ndarray, direction: np.ndarray, x: float) -> np.ndarray:
    d = norm(direction)
    if abs(float(d[0])) < 1e-9:
        return np.array([float(x), float(source[1]), float(source[2])], dtype=float)
    t = (float(x) - float(source[0])) / float(d[0])
    p = source + t * d
    return np.array([float(x), float(p[1]), float(p[2])], dtype=float)


def branch_blend_factor(state: State, x: float) -> float:
    if not state.branched or state.branch_x is None:
        return 0.0
    return smoothstep(abs(float(x) - float(state.branch_x)) / max(BRANCH_BLEND_DISTANCE, 1e-6))


def target_yz_for_state(profile: RouteProfile, state: State, source: np.ndarray, target: np.ndarray, direction: np.ndarray, x: float) -> np.ndarray:
    trunk = trunk_projection_point(source, direction, x)
    trunk_yz = np.array([trunk[1], trunk[2]], dtype=float)
    meet_yz = np.array([target[1] + profile.y_bias, target[2] + profile.z_bias], dtype=float)
    f = branch_blend_factor(state, x)
    return (1.0 - f) * trunk_yz + f * meet_yz


def projected_target_yz(current_yz: np.ndarray, target_yz: np.ndarray, max_dy: float, max_dz: float, scale: float = 1.0) -> np.ndarray:
    delta = target_yz - current_yz
    return current_yz + scale * np.array([
        float(np.clip(delta[0], -max_dy, max_dy)),
        float(np.clip(delta[1], -max_dz, max_dz)),
    ])


def straight_candidate_from_direction(source: np.ndarray, direction: np.ndarray, section_x: float) -> np.ndarray:
    p = trunk_projection_point(source, direction, section_x)
    return np.array([p[1], p[2]], dtype=float)


def straight_line_clear_ahead(sections: list[dict], section_index: int, current: np.ndarray, source: np.ndarray, direction: np.ndarray) -> tuple[bool, str]:
    max_i = min(len(sections) - 1, section_index + LOOKAHEAD_SECTIONS)
    for j in range(section_index, max_i + 1):
        sec = sections[j]
        yz = straight_candidate_from_direction(source, direction, sec["x"])
        p_free = nearest_free_point(sec, yz)
        if p_free is None:
            return False, "no_free_point"
        q = np.array([sec["x"], p_free[0], p_free[1]], dtype=float)
        chk = segment_check(sections, current, q)
        if chk["hard_bad"] > 0 or chk.get("inter_pipe_bad", 0) > 0:
            return False, f"straight_hard={chk['hard_bad']}"
    return True, "straight_clear"


def should_trigger_branch(profile, sections, section_index, state, source, target, direction) -> tuple[bool, str]:
    if state.branched:
        return True, "already"

    section = sections[section_index]
    progress = half_progress(source, target, section["x"])

    clear, reason = straight_line_clear_ahead(sections, section_index, state.point, source, direction)

    # 关键：只要方向直行是安全的，就不允许分流，除非半程已经非常靠后。
    if clear and progress < BRANCH_FORCE_AFTER_PROGRESS:
        return False, "straight_clear_hold"

    if progress >= BRANCH_FORCE_AFTER_PROGRESS:
        return True, "force_progress"

    if not point_inside(section, [state.point[1], state.point[2]]):
        return True, "current_outside"

    area_ratio = local_area_ratio(sections, section_index)
    if (not clear) and progress >= MIN_BRANCH_PROGRESS:
        return True, reason

    if (not clear) and area_ratio < BRANCH_TRIGGER_AREA_RATIO:
        return True, f"{reason}|area={area_ratio:.2f}"

    return False, "hold"


def append_candidate(cands, section, kind: str, yz) -> None:
    p = nearest_free_point(section, yz)
    if p is None:
        return
    key = (kind, round(float(p[0]), 1), round(float(p[1]), 1))
    for old_key, _kind, _p in cands:
        if old_key == key:
            return
    cands.append((key, kind, p))


def generate_candidates(profile, sections, section_index, state, source, target, direction):
    section = sections[section_index]
    cur_yz = np.array([state.point[1], state.point[2]], dtype=float)

    trigger, reason = should_trigger_branch(profile, sections, section_index, state, source, target, direction)
    branched = state.branched or trigger
    branch_x = state.branch_x if state.branch_x is not None else (section["x"] if trigger else None)

    temp_state = State(state.cost, state.point, state.prev, state.path, state.logs, branched, branch_x)
    tgt_yz = target_yz_for_state(profile, temp_state, source, target, direction, section["x"])
    f = branch_blend_factor(temp_state, section["x"])

    cands = []

    trunk_yz = straight_candidate_from_direction(source, direction, section["x"])
    append_candidate(cands, section, "dir_trunk", trunk_yz)

    if point_inside(section, cur_yz):
        append_candidate(cands, section, "local_straight", cur_yz)

    # 分流前只允许很小的DZ，避免提前爬高
    for scale in (0.45, 0.75, 1.00):
        raw = projected_target_yz(
            cur_yz,
            tgt_yz,
            max_dy=TRUNK_STEP_DY_LIMIT + 45.0 * f,
            max_dz=TRUNK_STEP_DZ_LIMIT + 30.0 * f,
            scale=scale,
        )
        append_candidate(cands, section, f"target_projection_{scale:.2f}", raw)

    if branched:
        td = norm(tgt_yz - cur_yz)
        if np.linalg.norm(td) < 1e-9:
            td = np.array([0.0, 0.0])

        for length in (SMALL_STEP, SMALL_STEP * 1.25):
            append_candidate(cands, section, f"small_target_diag_{length:.0f}", cur_yz + td * length)

        # 斜向优先，减少纯Z/纯Y
        dirs = [
            norm(td + np.array([+0.55, +0.35])),
            norm(td + np.array([+0.55, -0.35])),
            norm(td + np.array([-0.35, +0.35])),
            norm(td + np.array([-0.35, -0.35])),
        ]
        if profile.z_bias < 0:
            dirs.append(norm(td + np.array([0.30, -0.80])))
        if profile.z_bias > 0 and f > 0.55:
            dirs.append(norm(td + np.array([0.30, +0.60])))
        if abs(profile.y_bias) > 1e-6:
            dirs.append(norm(td + np.array([math.copysign(0.75, profile.y_bias), 0.15])))

        for d in dirs:
            if np.linalg.norm(d) < 1e-9:
                continue
            for length in (MEDIUM_STEP,):
                append_candidate(cands, section, f"branch_diag_{length:.0f}", cur_yz + d * length)

        # Z兜底延后，且上升比下降更克制
        if f > 0.60:
            for dz in (-40.0, +30.0, -70.0):
                append_candidate(cands, section, f"z_fallback_{dz:+.0f}", cur_yz + np.array([0.0, dz]))

        if f > 0.70:
            for dy in (+LARGE_Y_STEP, -LARGE_Y_STEP):
                append_candidate(cands, section, f"large_y_{dy:+.0f}", cur_yz + np.array([dy, 0.0]))

    if len(cands) < 3:
        for poly in section["polys"]:
            rp = poly.representative_point()
            append_candidate(cands, section, "inside", np.array([float(rp.x), float(rp.y)]))

    return [(kind, p, branched, branch_x, reason) for _key, kind, p in cands]


def score_candidate(profile, sections, state, candidate, kind, source, target, direction, branched, branch_x, trigger_reason, end_direction=None):
    current = state.point
    prev = state.prev

    temp_state = State(state.cost, state.point, state.prev, state.path, state.logs, branched, branch_x)
    f = branch_blend_factor(temp_state, candidate[0])
    tgt_yz = target_yz_for_state(profile, temp_state, source, target, direction, candidate[0])
    trunk_yz = straight_candidate_from_direction(source, direction, candidate[0])

    step_len = dist(current, candidate)
    turn = angle_degrees(current - prev, candidate - current)
    second = float(np.linalg.norm((candidate - 2 * current + prev)[1:3]))

    dy = abs(float(candidate[1] - current[1]))
    dz = abs(float(candidate[2] - current[2]))

    reverse = 0
    for axis in (1, 2):
        a = current[axis] - prev[axis]
        b = candidate[axis] - current[axis]
        if abs(a) > 1e-6 and abs(b) > 1e-6 and a * b < 0:
            reverse += 1

    chk = segment_check(sections, current, candidate)

    if profile.allow_soft:
        bad_cost = chk["hard_bad"] * profile.hard_w + chk["soft_bad"] * profile.soft_w
    else:
        bad_cost = (chk["hard_bad"] + chk["soft_bad"]) * profile.hard_w

    target_dist = float(np.linalg.norm(candidate[1:3] - tgt_yz))
    target_cost = (0.25 + f) * profile.goal_pull_w * target_dist

    trunk_dist = float(np.linalg.norm(candidate[1:3] - trunk_yz))
    trunk_cost = (1.0 - f) * 13.0 * trunk_dist

    # Z 抑制：向上比向下更贵；高于目标高度太多更贵
    z_up = max(0.0, float(candidate[2] - current[2]))
    z_up_cost = Z_UP_PENALTY * z_up

    z_ref = max(float(source[2]), float(target[2])) + Z_OVERSHOOT_ALLOW
    z_above = max(0.0, float(candidate[2]) - z_ref)
    z_above_cost = Z_ABOVE_GOAL_PENALTY * z_above * z_above

    z_lower = min(float(source[2]), float(target[2])) - 120.0
    z_too_low = max(0.0, z_lower - float(candidate[2]))
    z_low_cost = 35.0 * z_too_low * z_too_low

    big_y_cost = profile.big_y_w * max(0.0, dy - 55.0) ** 2
    yz_move_cost = profile.y_move_w * dy + profile.z_move_w * dz

    axis_cost = 0.0
    if dy > 15.0 and dz < 8.0:
        axis_cost += 70.0 * (dy - dz)
    if dz > 15.0 and dy < 8.0:
        axis_cost += 100.0 * (dz - dy)

    diagonal_bonus = -70.0 * min(dy, dz) / max(dy, dz, 1e-6) if dy > 12.0 and dz > 12.0 else 0.0

    dir_cost = 0.0
    if end_direction is not None:
        seg_dir = candidate - current
        dir_angle = angle_degrees(seg_dir, end_direction)
        dir_cost = END_DIRECTION_WEIGHT * (dir_angle / 90.0) ** 2

    kind_bonus = 0.0
    if kind == "dir_trunk":
        kind_bonus = -TRUNK_CLEAR_STRAIGHT_BONUS * (1.0 - f) + 100.0 * f
    elif kind == "local_straight":
        kind_bonus = -180.0 * (1.0 - f) + 120.0 * f
    elif kind.startswith("target_projection"):
        kind_bonus = -100.0 * (0.2 + f)
    elif kind.startswith("small_target"):
        kind_bonus = -85.0 * f
    elif kind.startswith("branch"):
        kind_bonus = -70.0 * f
    elif kind.startswith("z_fallback"):
        kind_bonus = 80.0
    elif kind.startswith("large_y"):
        kind_bonus = 240.0
    elif kind == "connect_target":
        kind_bonus = -80.0

    small_angle_cost = 0.0
    if BEND_ANGLE_MINIMUM_DEG <= turn < BEND_ANGLE_RECOMMENDED_DEG:
        small_angle_cost = float(getattr(settings, "SMALL_BEND_PENALTY", 120.0))

    score = (
        profile.length_w * step_len
        + profile.turn_w * turn
        + profile.second_w * second
        + profile.reverse_w * reverse
        + yz_move_cost
        + big_y_cost
        + axis_cost
        + diagonal_bonus
        + target_cost
        + trunk_cost
        + z_up_cost
        + z_above_cost
        + z_low_cost
        + dir_cost
        + small_angle_cost
        + bad_cost
        + kind_bonus
    )

    log = {
        "x": float(candidate[0]),
        "kind": kind,
        "branched": bool(branched),
        "branch_x": None if branch_x is None else float(branch_x),
        "branch_factor": float(f),
        "trigger_reason": trigger_reason,
        "dy": float(dy),
        "dz": float(dz),
        "hard_bad": int(chk["hard_bad"]),
        "soft_bad": int(chk["soft_bad"]),
        "target_dist": float(target_dist),
        "trunk_dist": float(trunk_dist),
        "z_up_cost": float(z_up_cost),
        "z_above_cost": float(z_above_cost),
        "dir_cost": float(dir_cost),
        "turn": float(turn),
        "small_angle_cost": float(small_angle_cost),
        "second": float(second),
        "point": candidate.tolist(),
        "increment_cost": float(score),
    }
    return float(score), log


def plan_half(profile, all_sections, source, target, direction, label, terminal_direction=None):
    forward = target[0] >= source[0]
    xmin, xmax = sorted([float(source[0]), float(target[0])])
    sections = [s for s in all_sections if xmin - 1e-6 <= s["x"] <= xmax + 1e-6]
    sections.sort(key=lambda s: s["x"], reverse=not forward)

    pseudo_prev = source - norm(direction) * max(float(getattr(settings, "SECTION_DX", 20.0)), 1.0)
    states = [State(0.0, source.copy(), pseudo_prev.copy(), [source.tolist()], [], False, None)]

    print(f"[BIDIR:{profile.name}:{label}] start sections={len(sections)} state_keep={STATE_KEEP}")

    for si, section in enumerate(sections):
        if (forward and section["x"] <= source[0] + 1e-6) or ((not forward) and section["x"] >= source[0] - 1e-6):
            continue

        next_states = []
        for st in states:
            candidates = generate_candidates(profile, sections, si, st, source, target, direction)
            for kind, yz, branched, branch_x, trigger_reason in candidates:
                p = np.array([section["x"], yz[0], yz[1]], dtype=float)
                inc, log = score_candidate(profile, sections, st, p, kind, source, target, direction, branched, branch_x, trigger_reason)
                log["half"] = label
                next_states.append(State(st.cost + inc, p, st.point, st.path + [p.tolist()], st.logs + [log], branched, branch_x))

        if not next_states:
            print(f"[BIDIR:{profile.name}:{label}] section {si+1}/{len(sections)} no candidates")
            continue

        next_states.sort(key=lambda s: s.cost)

        kept = []
        seen = set()
        for st in next_states:
            key = (round(float(st.point[1]) / 25.0), round(float(st.point[2]) / 25.0), bool(st.branched))
            if key in seen:
                continue
            seen.add(key)
            kept.append(st)
            if len(kept) >= STATE_KEEP:
                break

        states = kept
        best = states[0]
        last = best.logs[-1]
        print(
            f"[BIDIR:{profile.name}:{label}] section {si+1:>3}/{len(sections)} "
            f"states={len(states):>2} cand={len(next_states):>4} "
            f"kind={last['kind']} branched={last['branched']} reason={last['trigger_reason']} "
            f"factor={last['branch_factor']:.2f} hard={last['hard_bad']} soft={last['soft_bad']} "
            f"zup={last['z_up_cost']:.0f} cost={best.cost:.1f}"
        )

    final_states = []
    for st in states:
        inc, log = score_candidate(
            profile, sections, st, target, "connect_target", source, target, direction,
            True, st.branch_x or target[0], "connect", end_direction=terminal_direction
        )
        log["half"] = label
        final_states.append(State(st.cost + inc, target.copy(), st.point, st.path + [target.tolist()], st.logs + [log], True, st.branch_x))

    final_states.sort(key=lambda s: s.cost)
    best = final_states[0]
    return {
        "path": remove_duplicate_points(np.asarray(best.path, dtype=float)).tolist(),
        "logs": best.logs,
        "cost": float(best.cost),
        "sections": len(sections),
        "branch_x": best.branch_x,
    }


def validate_path(sections: list[dict], path: np.ndarray) -> dict:
    hard_bad_segments = soft_bad_segments = hard_bad_samples = soft_bad_samples = total_samples = 0
    for a, b in zip(path[:-1], path[1:]):
        chk = segment_check(sections, a, b)
        total_samples += chk["total"]
        if chk["hard_bad"] > 0:
            hard_bad_segments += 1
        if chk["soft_bad"] > 0:
            soft_bad_segments += 1
        hard_bad_samples += chk["hard_bad"]
        soft_bad_samples += chk["soft_bad"]
    return {
        "valid": hard_bad_segments == 0 and soft_bad_segments == 0,
        "engineering_valid": hard_bad_segments == 0,
        "hard_bad_segments": int(hard_bad_segments),
        "soft_bad_segments": int(soft_bad_segments),
        "hard_bad_samples": int(hard_bad_samples),
        "soft_bad_samples": int(soft_bad_samples),
        "total_samples": int(total_samples),
    }


def movement_sections_between(sections: list[dict], x0: float, x1: float, forward: bool) -> list[dict]:
    lo, hi = sorted([float(x0), float(x1)])
    selected = [s for s in sections if lo - 1e-6 <= float(s["x"]) <= hi + 1e-6]
    selected.sort(key=lambda s: float(s["x"]), reverse=not forward)
    return selected


def next_section_index(movement_sections: list[dict], current_x: float, target_x: float, forward: bool) -> Optional[int]:
    eps = 1e-6
    for idx, sec in enumerate(movement_sections):
        x = float(sec["x"])
        if forward and current_x + eps < x < target_x - eps:
            return idx
        if (not forward) and target_x + eps < x < current_x - eps:
            return idx
    return None


def dedupe_states(states: list[State]) -> list[State]:
    states.sort(key=lambda s: s.cost)
    kept = []
    seen = set()
    dx = max(float(getattr(settings, "SECTION_DX", 20.0)), 1.0)
    for st in states:
        key = (
            round(float(st.point[0]) / dx),
            round(float(st.point[1]) / 25.0),
            round(float(st.point[2]) / 25.0),
            bool(st.branched),
        )
        if key in seen:
            continue
        seen.add(key)
        kept.append(st)
        if len(kept) >= STATE_KEEP:
            break
    return kept


def expand_dynamic_side(
    profile: RouteProfile,
    all_sections: list[dict],
    states: list[State],
    source: np.ndarray,
    target_state: State,
    direction: np.ndarray,
    label: str,
    forward: bool,
) -> tuple[list[State], bool]:
    best = states[0]
    target = target_state.point.copy()
    movement_sections = movement_sections_between(all_sections, best.point[0], target[0], forward)
    si = next_section_index(movement_sections, float(best.point[0]), float(target[0]), forward)
    if si is None:
        return states, False

    section = movement_sections[si]
    next_states = []
    for st in states:
        candidates = generate_candidates(profile, movement_sections, si, st, source, target, direction)
        for kind, yz, branched, branch_x, trigger_reason in candidates:
            p = np.array([section["x"], yz[0], yz[1]], dtype=float)
            inc, log = score_candidate(
                profile,
                movement_sections,
                st,
                p,
                kind,
                source,
                target,
                direction,
                branched,
                branch_x,
                trigger_reason,
            )
            log["half"] = label
            log["dynamic_target"] = target.tolist()
            next_states.append(
                State(
                    st.cost + inc,
                    p,
                    st.point,
                    st.path + [p.tolist()],
                    st.logs + [log],
                    branched,
                    branch_x,
                )
            )

    if not next_states:
        print(f"[BIDIR:{profile.name}:{label}] no candidates at x={section['x']:.1f}")
        return states, False

    kept = dedupe_states(next_states)
    best = kept[0]
    last = best.logs[-1]
    print(
        f"[BIDIR:{profile.name}:{label}] x={best.point[0]:.1f} "
        f"target_x={target[0]:.1f} states={len(kept):>2} cand={len(next_states):>4} "
        f"kind={last['kind']} branched={last['branched']} hard={last['hard_bad']} "
        f"soft={last['soft_bad']} cost={best.cost:.1f}"
    )
    return kept, True


def dynamic_sides_connected(left: np.ndarray, right: np.ndarray, start: np.ndarray, goal: np.ndarray) -> bool:
    if dist(left, right) <= DYNAMIC_CONNECT_DISTANCE:
        return True
    if start[0] <= goal[0]:
        return float(left[0]) >= float(right[0]) - 1e-6
    return float(left[0]) <= float(right[0]) + 1e-6


def build_bidirectional_route(profile, sections, start, goal, start_dir, goal_dir):
    print(f"\n--- Planning {profile.name} ---")
    print(f"[BIDIR:{profile.name}] dynamic alternating bidirectional search")
    print(f"[BIDIR:{profile.name}] start_dir={start_dir.tolist()}, goal_dir={goal_dir.tolist()}")

    forward = bool(start[0] <= goal[0])
    sections = sorted(sections, key=lambda s: float(s["x"]))
    step_dx = max(float(getattr(settings, "SECTION_DX", 20.0)), 1.0)

    left_prev = start - norm(start_dir) * step_dx
    left_states = [State(0.0, start.copy(), left_prev.copy(), [start.tolist()], [], False, None)]

    # GOAL端反向规划：从goal往外走用 -goal_dir，但最后拼接后进入goal应符合 goal_dir
    rear_source_dir = -goal_dir
    right_prev = goal - norm(rear_source_dir) * step_dx
    right_states = [State(0.0, goal.copy(), right_prev.copy(), [goal.tolist()], [], False, None)]

    print(
        f"[BIDIR:{profile.name}] connect_distance={DYNAMIC_CONNECT_DISTANCE:.1f} "
        f"max_steps={DYNAMIC_MAX_STEPS}"
    )

    moved_left = moved_right = True
    for step in range(1, DYNAMIC_MAX_STEPS + 1):
        left_best = left_states[0]
        right_best = right_states[0]
        if dynamic_sides_connected(left_best.point, right_best.point, start, goal):
            print(f"[BIDIR:{profile.name}] connected before step {step}")
            break

        left_states, moved_left = expand_dynamic_side(
            profile,
            sections,
            left_states,
            start,
            right_states[0],
            start_dir,
            "front",
            forward,
        )
        left_best = left_states[0]
        right_best = right_states[0]
        if dynamic_sides_connected(left_best.point, right_best.point, start, goal):
            print(f"[BIDIR:{profile.name}] connected after front step {step}")
            break

        right_states, moved_right = expand_dynamic_side(
            profile,
            sections,
            right_states,
            goal,
            left_states[0],
            rear_source_dir,
            "rear",
            not forward,
        )

        if not moved_left and not moved_right:
            print(f"[BIDIR:{profile.name}] stopped: neither side can advance")
            break
    else:
        print(f"[BIDIR:{profile.name}] stopped: reached max dynamic steps")

    left_best = left_states[0]
    right_best = right_states[0]

    front_path = remove_duplicate_points(np.asarray(left_best.path, dtype=float))
    rear_path = remove_duplicate_points(np.asarray(right_best.path, dtype=float))
    rear_rev = rear_path[::-1]

    full = np.vstack([front_path, rear_rev[1:]])
    full = remove_duplicate_points(full)
    validation = validate_path(sections, full)
    meeting_point = ((left_best.point + right_best.point) * 0.5).tolist()
    connect_check = segment_check(sections, left_best.point, right_best.point)

    return {
        "name": profile.name,
        "description": profile.description,
        "allow_soft": bool(profile.allow_soft),
        "method": "dynamic_alternating_bidirectional_route",
        "meeting_point": meeting_point,
        "connection_segment": [left_best.point.tolist(), right_best.point.tolist()],
        "front_branch_x": None if left_best.branch_x is None else float(left_best.branch_x),
        "rear_branch_x": None if right_best.branch_x is None else float(right_best.branch_x),
        "path": full.tolist(),
        "front_path": front_path.tolist(),
        "rear_path": rear_path.tolist(),
        "logs": left_best.logs + right_best.logs,
        "cost": float(left_best.cost + right_best.cost),
        "connect_hard_bad": int(connect_check["hard_bad"]),
        "connect_soft_bad": int(connect_check["soft_bad"]),
        "length": float(path_length(full)),
        "point_count": int(len(full)),
        **validation,
    }


# ---------------------------------------------------------------------------
# Joint X/Y section lattice planner
# ---------------------------------------------------------------------------


class DualSectionModel:
    """Conservative collision model formed by X and Y section families."""

    def __init__(
        self,
        x_sections: list[dict],
        y_sections: list[dict],
        allow_hard: bool = False,
        reserved_routes=None,
        pipe_radius: float = 0.0,
        required_clearance: float = 0.0,
    ):
        if not x_sections or not y_sections:
            raise ValueError("Joint planner requires both x_sections and y_sections; run main1.py again")
        self.x_sections = sorted(x_sections, key=lambda s: s["value"])
        self.y_sections = sorted(y_sections, key=lambda s: s["value"])
        self.x_values = np.asarray([s["value"] for s in self.x_sections], dtype=float)
        self.y_values = np.asarray([s["value"] for s in self.y_sections], dtype=float)
        # A permissive model is used only for an explicitly authorized pipe.
        # It still records every original hard-boundary hit for diagnostics.
        self.allow_hard = bool(allow_hard)
        self.pipe_radius = float(pipe_radius)
        self.required_clearance = float(required_clearance)
        self.reserved_routes = []
        for item in reserved_routes or ():
            if isinstance(item, tuple) and len(item) == 2:
                other_pipe, route = item
                if isinstance(other_pipe, dict):
                    other_id = other_pipe.get("pipe_id", "reserved_pipe")
                    other_radius = other_pipe.get(
                        "planning_radius",
                        other_pipe.get("outer_radius", other_pipe.get("radius", 0.0)),
                    )
                else:
                    other_id = getattr(other_pipe, "pipe_id", "reserved_pipe")
                    other_radius = getattr(
                        other_pipe,
                        "planning_radius",
                        getattr(other_pipe, "outer_radius", getattr(other_pipe, "radius", 0.0)),
                    )
            elif isinstance(item, dict):
                route = item.get("route", item)
                other_id = item.get("pipe_id", "reserved_pipe")
                other_radius = item.get("radius", item.get("outer_radius", 0.0))
            else:
                continue
            if isinstance(route, dict):
                path = route.get("engineered_path") or route.get("path")
            else:
                path = route
            if path is None:
                continue
            from route_clearance import component_paths
            for component in component_paths(route, float(other_radius)):
                component_points = np.asarray(component["path"], dtype=float)
                self.reserved_routes.append({
                    "pipe_id": str(other_id),
                    "path": component['path'],
                    "radius": component['radius'],
                    "bounds": (
                        np.min(component_points, axis=0),
                        np.max(component_points, axis=0),
                    ),
                })
        self._reserved_sample_cache: dict[tuple[int, float], tuple[list[list[float]], object]] = {}
        self._point_status_cache: dict[tuple[float, float, float], tuple[bool, bool, tuple[str, ...]]] = {}
        self._segment_check_cache: dict[tuple, dict] = {}

    def _reserved_clearance_reports(self, a, b, sample_step: float) -> list[dict]:
        if not self.reserved_routes:
            return []
        from route_clearance import (
            _prepare_sampled_segments,
            centerline_distance_below,
            check_route_clearance,
            sample_route,
        )

        candidate = [np.asarray(a, dtype=float).tolist(), np.asarray(b, dtype=float).tolist()]
        candidate_sampled = sample_route(candidate, sample_step)
        candidate_min = np.minimum(np.asarray(a, dtype=float), np.asarray(b, dtype=float))
        candidate_max = np.maximum(np.asarray(a, dtype=float), np.asarray(b, dtype=float))
        reports = []
        for index, reserved in enumerate(self.reserved_routes):
            reserved_min, reserved_max = reserved["bounds"]
            bbox_gap = np.maximum(
                np.maximum(reserved_min - candidate_max, candidate_min - reserved_max), 0.0
            )
            required_distance = (
                self.pipe_radius + float(reserved["radius"]) + self.required_clearance
            )
            if float(np.linalg.norm(bbox_gap)) > required_distance:
                bbox_distance = float(np.linalg.norm(bbox_gap))
                minimum_clearance = bbox_distance - self.pipe_radius - float(reserved["radius"])
                reports.append({
                    "valid": True,
                    "minimum_clearance": minimum_clearance,
                    "min_clearance": minimum_clearance,
                    "required_clearance": float(self.required_clearance),
                    "radius_a": float(self.pipe_radius),
                    "radius_b": float(reserved["radius"]),
                    "sample_step": float(sample_step),
                    "pipe_id_b": reserved["pipe_id"],
                    "broad_phase_skipped": True,
                    "distance_mode": "bbox_lower_bound",
                })
                continue
            cache_key = (index, round(float(sample_step), 5))
            cached = self._reserved_sample_cache.get(cache_key)
            if cached is None:
                sampled_path = sample_route(reserved["path"], sample_step)
                cached = (sampled_path, _prepare_sampled_segments(sampled_path))
                self._reserved_sample_cache[cache_key] = cached
            sampled_path, prepared_segments = cached
            if not centerline_distance_below(
                candidate,
                sampled_path,
                required_distance,
                sample_step,
                prepared_segments_b=prepared_segments,
                sampled_path_a=candidate_sampled,
            ):
                reports.append({
                    "valid": True,
                    "minimum_clearance": float(self.required_clearance),
                    "min_clearance": float(self.required_clearance),
                    "required_clearance": float(self.required_clearance),
                    "radius_a": float(self.pipe_radius),
                    "radius_b": float(reserved["radius"]),
                    "sample_step": float(sample_step),
                    "pipe_id_b": reserved["pipe_id"],
                    "distance_mode": "threshold_only",
                })
                continue
            report = check_route_clearance(
                candidate,
                self.pipe_radius,
                reserved["path"],
                reserved["radius"],
                self.required_clearance,
                sample_step=max(float(sample_step), 1.0),
                sampled_path_a=candidate_sampled,
                sampled_path_b=sampled_path,
                prepared_segments_b=prepared_segments,
            )
            report["pipe_id_b"] = reserved["pipe_id"]
            reports.append(report)
        return reports

    @staticmethod
    def _nearest_index(values: np.ndarray, value: float) -> int:
        value = float(value)
        upper = bisect_left(values, value)
        if upper == 0:
            return 0
        if upper < len(values) and values[upper] - value < value - values[upper - 1]:
            return upper
        return bisect_left(values, values[upper - 1], 0, upper)

    def lattice_box_is_clear(self, low, high) -> bool:
        """Prove a box lies in free space for every nearest section slice."""
        if self.reserved_routes or self.allow_hard:
            return False

        # segment_check includes intersections up to 1e-9 in segment parameter
        # past an endpoint. Enclose that extension for every edge in the box.
        padding = 1e-9 * max(1.0, *(b - a for a, b in zip(low, high)))
        padding += 4 * math.ulp(max(1.0, *(abs(v) for v in (*low, *high))))
        for axis, values, sections in (
            (0, self.x_values, self.x_sections),
            (1, self.y_values, self.y_sections),
        ):
            first = self._nearest_index(values, low[axis] - padding)
            last = self._nearest_index(values, high[axis] + padding)
            cross_axis = 1 - axis
            face = box(
                low[cross_axis] - padding,
                low[2] - padding,
                high[cross_axis] + padding,
                high[2] + padding,
            )
            for section in sections[first:last + 1]:
                if soft_boundary_lines(section):
                    return False
                if not any(polygon.covers(face) for polygon in section["polys"]):
                    return False
        return True

    @staticmethod
    def _planar_point(axis: str, point) -> list[float]:
        if axis == "x":
            return [float(point[1]), float(point[2])]
        return [float(point[0]), float(point[2])]

    def _section_status(self, section: dict, point) -> tuple[bool, bool, str | None]:
        planar = self._planar_point(section["axis"], point)
        hard = not point_inside(section, planar)
        soft, soft_name = point_hits_soft_boundary(section, planar)
        return hard, soft, soft_name

    @staticmethod
    def _hard_component_names(section: dict, point) -> list[str]:
        """Return the nearest named obstacle at a hard section hit."""
        planar = DualSectionModel._planar_point(section["axis"], point)
        distances = []
        for component in hard_boundary_lines(section):
            distance = distance_to_lines(planar, component)
            distances.append((distance, str(component.get("name", "hard_boundary"))))
        if not distances:
            return []
        best = min(distance for distance, _name in distances)
        return [name for distance, name in distances if distance <= best + 1e-6]

    def hard_components(self, point) -> list[str]:
        """Return CATIA/IGES component names at a point outside free space."""
        point = np.asarray(point, dtype=float)
        names = []
        for values, sections, axis in (
            (self.x_values, self.x_sections, "x"),
            (self.y_values, self.y_sections, "y"),
        ):
            index = self._nearest_index(values, point[0 if axis == "x" else 1])
            section = sections[index]
            if not point_inside(section, self._planar_point(axis, point)):
                for name in self._hard_component_names(section, point):
                    if name not in names:
                        names.append(name)
        return names

    def point_status(self, point) -> tuple[bool, bool, list[str]]:
        point = np.asarray(point, dtype=float)
        cache_key = tuple(round(float(v), 5) for v in point)
        cached = self._point_status_cache.get(cache_key)
        if cached is not None:
            return cached[0], cached[1], list(cached[2])
        xi = self._nearest_index(self.x_values, point[0])
        yi = self._nearest_index(self.y_values, point[1])
        x_hard, x_soft, x_name = self._section_status(self.x_sections[xi], point)
        y_hard, y_soft, y_name = self._section_status(self.y_sections[yi], point)
        names = []
        if x_hard:
            names.append("x_hard_boundary")
        if y_hard:
            names.append("y_hard_boundary")
        if x_soft:
            names.append(x_name or "x_soft_boundary")
        if y_soft:
            names.append(y_name or "y_soft_boundary")
        result = (bool(x_hard or y_hard) and not self.allow_hard, bool(x_soft or y_soft), tuple(names))
        self._point_status_cache[cache_key] = result
        return result[0], result[1], list(result[2])

    @staticmethod
    def _point_at_axis(a, b, axis_index: int, value: float) -> np.ndarray | None:
        a = np.asarray(a, dtype=float)
        b = np.asarray(b, dtype=float)
        delta = float(b[axis_index] - a[axis_index])
        if abs(delta) < 1e-9:
            return None
        t = (float(value) - float(a[axis_index])) / delta
        if -1e-9 <= t <= 1.0 + 1e-9:
            return a + t * (b - a)
        return None

    def segment_check(self, a, b, sample_step: float = SEGMENT_SAMPLE_STEP) -> dict:
        a = np.asarray(a, dtype=float)
        b = np.asarray(b, dtype=float)
        ka = tuple(round(float(v), 5) for v in a)
        kb = tuple(round(float(v), 5) for v in b)
        cache_key = (tuple(sorted((ka, kb))), round(float(sample_step), 5))
        cached = self._segment_check_cache.get(cache_key)
        if cached is not None:
            return cached
        points = sample_segment(a, b, sample_step)

        for axis, values in enumerate((self.x_values, self.y_values)):
            lo, hi = sorted((float(a[axis]), float(b[axis])))
            if hi - lo < 1e-9:
                continue
            first = bisect_left(values, lo - 1e-9)
            last = bisect_right(values, hi + 1e-9)
            for value in values[first:last]:
                p = self._point_at_axis(a, b, axis, float(value))
                if p is not None:
                    points.append(p)

        unique = {}
        for p in points:
            unique[tuple(round(float(v), 5) for v in p)] = p

        hard_bad = soft_bad = 0
        hard_points = []
        hard_components = []
        names = []
        for p in unique.values():
            xi = self._nearest_index(self.x_values, p[0])
            yi = self._nearest_index(self.y_values, p[1])
            x_hard, x_soft, x_name = self._section_status(self.x_sections[xi], p)
            y_hard, y_soft, y_name = self._section_status(self.y_sections[yi], p)
            hard = bool(x_hard or y_hard)
            soft = bool(x_soft or y_soft)
            point_names = []
            if x_hard:
                point_names.append("x_hard_boundary")
            if y_hard:
                point_names.append("y_hard_boundary")
            if x_soft:
                point_names.append(x_name or "x_soft_boundary")
            if y_soft:
                point_names.append(y_name or "y_soft_boundary")
            hard_bad += int(hard)
            soft_bad += int(soft)
            names.extend(point_names)
            if hard:
                hard_points.append(p.tolist())
                # An explicitly authorized hard-conflict model is used inside
                # A* search.  Component-name distance scans are diagnostics,
                # not acceptance checks, and are reconstructed after a route
                # is selected with a strict model.
                if not self.allow_hard:
                    for component in self.hard_components(p):
                        if component not in hard_components:
                            hard_components.append(component)
        reserved_reports = self._reserved_clearance_reports(a, b, sample_step)
        inter_pipe_conflicts = [
            report for report in reserved_reports if not bool(report.get("valid", False))
        ]
        inter_pipe_bad = len(inter_pipe_conflicts)
        effective_hard_bad = 0 if self.allow_hard else hard_bad
        result = {
            "valid": effective_hard_bad == 0 and soft_bad == 0 and inter_pipe_bad == 0,
            "engineering_valid": effective_hard_bad == 0 and inter_pipe_bad == 0,
            "hard_bad": int(effective_hard_bad),
            "hard_bad_original": int(hard_bad),
            "soft_bad": int(soft_bad),
            "inter_pipe_bad": int(inter_pipe_bad),
            "inter_pipe_conflicts": inter_pipe_conflicts,
            "total": len(unique),
            "names": names[:8],
            "hard_conflict_points": hard_points,
            "hard_components": hard_components,
        }
        self._segment_check_cache[cache_key] = result
        return result


def joint_validate_path(model: DualSectionModel, path: np.ndarray, *, sample_step: float = SEGMENT_SAMPLE_STEP) -> dict:
    hard_bad_segments = soft_bad_segments = hard_bad_samples = soft_bad_samples = total_samples = 0
    inter_pipe_bad_segments = inter_pipe_bad_samples = 0
    inter_pipe_conflicts = []
    hard_bad_original_segments = hard_bad_original_samples = 0
    hard_components = []
    for a, b in zip(path[:-1], path[1:]):
        chk = model.segment_check(a, b, sample_step=sample_step)
        total_samples += chk["total"]
        hard_bad_segments += int(chk["hard_bad"] > 0)
        soft_bad_segments += int(chk["soft_bad"] > 0)
        inter_pipe_bad_segments += int(chk.get("inter_pipe_bad", 0) > 0)
        inter_pipe_bad_samples += int(chk.get("inter_pipe_bad", 0))
        hard_bad_samples += chk["hard_bad"]
        soft_bad_samples += chk["soft_bad"]
        original = int(chk.get("hard_bad_original", chk["hard_bad"]))
        hard_bad_original_segments += int(original > 0)
        hard_bad_original_samples += original
        for name in chk.get("hard_components", []):
            if name not in hard_components:
                hard_components.append(name)
        for report in chk.get("inter_pipe_conflicts", []):
            if report not in inter_pipe_conflicts:
                inter_pipe_conflicts.append(report)
    return {
        "valid": hard_bad_segments == 0 and soft_bad_segments == 0 and inter_pipe_bad_segments == 0,
        "engineering_valid": hard_bad_segments == 0 and inter_pipe_bad_segments == 0,
        "hard_bad_segments": int(hard_bad_segments),
        "soft_bad_segments": int(soft_bad_segments),
        "hard_bad_samples": int(hard_bad_samples),
        "hard_bad_original_segments": int(hard_bad_original_segments),
        "hard_bad_original_samples": int(hard_bad_original_samples),
        "hard_conflict_components": hard_components,
        "soft_bad_samples": int(soft_bad_samples),
        "inter_pipe_bad_segments": int(inter_pipe_bad_segments),
        "inter_pipe_bad_samples": int(inter_pipe_bad_samples),
        "inter_pipe_conflicts": inter_pipe_conflicts,
        "total_samples": int(total_samples),
    }


def hard_conflict_report(model: DualSectionModel, path: np.ndarray, *, sample_step: float = SEGMENT_SAMPLE_STEP) -> dict:
    """Describe hard-boundary segments, including the component names.

    ``DualSectionModel.allow_hard`` changes acceptance for one authorized pipe,
    so this report deliberately reads ``hard_bad_original`` and remains visible
    in JSON/HTML even when planning is allowed to continue.
    """
    # Re-run the small final route through a strict model so an allow-listed
    # search still reports the actual obstacle components it crosses.
    report_model = model
    if model.allow_hard:
        report_model = DualSectionModel(
            model.x_sections,
            model.y_sections,
            allow_hard=False,
            reserved_routes=model.reserved_routes,
            pipe_radius=model.pipe_radius,
            required_clearance=model.required_clearance,
        )
    conflicts = []
    path = np.asarray(path, dtype=float)
    for index, (a, b) in enumerate(zip(path[:-1], path[1:])):
        check = report_model.segment_check(a, b, sample_step=sample_step)
        if int(check.get("hard_bad_original", check.get("hard_bad", 0))) <= 0:
            continue
        hit_points = [np.asarray(point, dtype=float) for point in check.get("hard_conflict_points", [])]
        if hit_points:
            direction = np.asarray(b, dtype=float) - np.asarray(a, dtype=float)
            length_sq = float(np.dot(direction, direction))
            hit_points.sort(key=lambda point: float(np.dot(point - np.asarray(a, dtype=float), direction)) / max(length_sq, 1e-12))
            conflict_start = hit_points[0].tolist()
            conflict_end = hit_points[-1].tolist()
        else:
            conflict_start = a.tolist()
            conflict_end = b.tolist()
        conflicts.append({
            "segment_index": int(index),
            "start": conflict_start,
            "end": conflict_end,
            "segment_start": a.tolist(),
            "segment_end": b.tolist(),
            "hard_bad_samples": int(check.get("hard_bad_original", check.get("hard_bad", 0))),
            "components": list(check.get("hard_components", [])),
            "names": list(check.get("names", [])),
        })
    components = sorted({name for item in conflicts for name in item["components"]})
    return {
        "count": len(conflicts),
        "components": components,
        "segments": conflicts,
        "allowed": bool(model.allow_hard and conflicts),
    }


def joint_segment_allowed(model: DualSectionModel, a, b, allow_soft: bool) -> tuple[bool, dict]:
    chk = model.segment_check(a, b)
    allowed = (
        chk["hard_bad"] == 0
        and chk.get("inter_pipe_bad", 0) == 0
        and (allow_soft or chk["soft_bad"] == 0)
    )
    return allowed, chk


def endpoint_anchor(model: DualSectionModel, endpoint, travel_direction, sign: float, allow_soft: bool) -> np.ndarray:
    length = float(getattr(settings, "JOINT_ENDPOINT_TANGENT_LENGTH", 30.0))
    endpoint = np.asarray(endpoint, dtype=float)
    candidate = endpoint + float(sign) * norm(travel_direction) * length
    ranges_ok = (
        model.x_values[0] <= candidate[0] <= model.x_values[-1]
        and model.y_values[0] <= candidate[1] <= model.y_values[-1]
    )
    if not ranges_ok:
        raise RuntimeError(
            f"endpoint tangent anchor is outside the planning range: {candidate.tolist()}"
        )
    allowed, _chk = joint_segment_allowed(model, endpoint, candidate, allow_soft)
    if not allowed:
        raise RuntimeError(
            f"endpoint tangent anchor segment is blocked: {endpoint.tolist()} -> {candidate.tolist()}"
        )
    return candidate


def joint_lattice_axes(
    space: dict,
    model: DualSectionModel,
    waypoints=None,
    grid_dz=None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    xs = model.x_values.copy()
    ys = model.y_values.copy()
    zmin, zmax = [float(v) for v in space["ranges"]["z"]]
    dz = max(float(grid_dz or getattr(settings, "JOINT_GRID_DZ", 20.0)), 1.0)
    zs = np.arange(zmin, zmax + dz * 0.25, dz, dtype=float)
    if len(zs) == 0:
        zs = np.asarray([zmin], dtype=float)
    points = [np.asarray(point, dtype=float) for point in waypoints] if waypoints is not None else []
    if points:
        extra = np.asarray(points, dtype=float)
        xs = np.unique(np.concatenate((xs, extra[:, 0])))
        ys = np.unique(np.concatenate((ys, extra[:, 1])))
        zs = np.unique(np.concatenate((zs, extra[:, 2])))
    return xs, ys, zs


def nearest_axis_index(values: np.ndarray, value: float) -> int:
    return int(np.argmin(np.abs(values - float(value))))


def nearby_connector_nodes(
    point: np.ndarray,
    axes: tuple[np.ndarray, np.ndarray, np.ndarray],
    model: DualSectionModel,
    allow_soft: bool,
    radius: int = 2,
    keep: int = 24,
    connection_direction: np.ndarray | None = None,
    direction_from_point: bool = True,
    segment_model: DualSectionModel | None = None,
    cancelled=lambda: False,
) -> list[tuple[tuple[int, int, int], float]]:
    segment_model = segment_model or model
    centers = [nearest_axis_index(values, point[i]) for i, values in enumerate(axes)]
    candidates = []
    for ix in range(max(0, centers[0] - radius), min(len(axes[0]), centers[0] + radius + 1)):
        if cancelled():
            raise RuntimeError("route search cancelled")
        for iy in range(max(0, centers[1] - radius), min(len(axes[1]), centers[1] + radius + 1)):
            for iz in range(max(0, centers[2] - radius), min(len(axes[2]), centers[2] + radius + 1)):
                node = (ix, iy, iz)
                p = np.array([axes[0][ix], axes[1][iy], axes[2][iz]], dtype=float)
                hard, soft, _names = model.point_status(p)
                if hard or (soft and not allow_soft):
                    continue
                allowed, chk = joint_segment_allowed(segment_model, point, p, allow_soft)
                if not allowed:
                    continue
                direction_error = 0.0
                if connection_direction is not None:
                    connector_vector = p - point if direction_from_point else point - p
                    direction_error = angle_degrees(connector_vector, connection_direction)
                    max_angle = float(getattr(settings, "JOINT_ENDPOINT_CONNECTOR_MAX_ANGLE_DEG", 35.0))
                    if direction_error > max_angle:
                        continue
                connector_cost = (
                    dist(point, p)
                    + 8.0 * direction_error
                    + (chk["soft_bad"] * 25.0 if allow_soft else 0.0)
                )
                candidates.append((node, connector_cost))
    candidates.sort(key=lambda item: item[1])
    return candidates[:keep]


def reconstruct_nodes(came_from: dict, node: tuple[int, int, int]) -> list[tuple[int, int, int]]:
    result = [node]
    while node in came_from:
        node = came_from[node]
        result.append(node)
    result.reverse()
    return result


def smooth_joint_path(model: DualSectionModel, path: np.ndarray, allow_soft: bool) -> np.ndarray:
    path = remove_duplicate_points(np.asarray(path, dtype=float))
    if len(path) <= 2:
        return path
    # Keep the endpoint tangent anchor and its first lattice connector on each side.
    # The connector is direction-filtered in joint_astar_path; allowing smoothing to
    # remove it can create an immediate sharp turn right after the 30 mm endpoint
    # straight section.
    preserve = 2
    if len(path) > 2 * preserve + 1:
        prefix = path[:preserve]
        middle = smooth_joint_path_unlocked(model, path[preserve - 1:len(path) - preserve + 1], allow_soft)
        suffix = path[len(path) - preserve + 1:]
        return remove_duplicate_points(np.vstack([prefix, middle[1:], suffix]))
    return smooth_joint_path_unlocked(model, path, allow_soft)


def smooth_joint_path_unlocked(model: DualSectionModel, path: np.ndarray, allow_soft: bool) -> np.ndarray:
    """Line-of-sight smoothing for a path range without endpoint locks."""
    path = remove_duplicate_points(np.asarray(path, dtype=float))
    if len(path) <= 2:
        return path
    lookahead = max(2, int(getattr(settings, "JOINT_SMOOTH_LOOKAHEAD", 80)))
    result = [path[0]]
    current = 0
    while current < len(path) - 1:
        furthest = min(len(path) - 1, current + lookahead)
        chosen = current + 1
        for candidate in range(furthest, current, -1):
            allowed, _chk = joint_segment_allowed(model, path[current], path[candidate], allow_soft)
            if allowed:
                chosen = candidate
                break
        result.append(path[chosen])
        current = chosen
    return remove_duplicate_points(np.asarray(result, dtype=float))


def cubic_hermite_points(p0, p1, direction0, direction1, handle0: float, handle1: float, sample_step: float) -> np.ndarray:
    """Sample a cubic Hermite curve with prescribed endpoint directions."""
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    m0 = norm(direction0) * float(handle0)
    m1 = norm(direction1) * float(handle1)
    count = max(8, int(math.ceil(dist(p0, p1) / max(float(sample_step), 1.0))))
    points = []
    for index in range(count + 1):
        t = index / count
        t2 = t * t
        t3 = t2 * t
        h00 = 2.0 * t3 - 3.0 * t2 + 1.0
        h10 = t3 - 2.0 * t2 + t
        h01 = -2.0 * t3 + 3.0 * t2
        h11 = t3 - t2
        points.append(h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1)
    points = np.asarray(points, dtype=float)
    # The analytic derivative is already exact. Project the first/last sampled
    # chords as well, so polyline/CATIA exports are exactly tangent instead of
    # carrying a small finite-sampling angle error.
    if len(points) >= 3:
        # Keep these exact tangent chords short; the following original curve
        # sample then retains the analytic Hermite curvature.
        first_length = 0.2 * dist(points[0], points[1])
        last_length = 0.2 * dist(points[-2], points[-1])
        points[1] = p0 + norm(direction0) * first_length
        points[-2] = p1 - norm(direction1) * last_length
    return points


def circumradius(a, b, c) -> float:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    c = np.asarray(c, dtype=float)
    ab = dist(a, b)
    bc = dist(b, c)
    ca = dist(c, a)
    twice_area = float(np.linalg.norm(np.cross(b - a, c - a)))
    if twice_area < 1e-9:
        return float("inf")
    return float(ab * bc * ca / (2.0 * twice_area))


def minimum_path_bend_radius(path: np.ndarray) -> float:
    path = remove_duplicate_points(np.asarray(path, dtype=float))
    radii = [circumradius(a, b, c) for a, b, c in zip(path[:-2], path[1:-1], path[2:])]
    finite = [radius for radius in radii if math.isfinite(radius)]
    return min(finite) if finite else float("inf")


def maximum_path_turn(path: np.ndarray) -> float:
    path = remove_duplicate_points(np.asarray(path, dtype=float))
    turns = [angle_degrees(b - a, c - b) for a, b, c in zip(path[:-2], path[1:-1], path[2:])]
    return max(turns) if turns else 0.0


def curve_allowed(model: DualSectionModel, curve: np.ndarray, allow_soft: bool) -> bool:
    for a, b in zip(curve[:-1], curve[1:]):
        allowed, _chk = joint_segment_allowed(model, a, b, allow_soft)
        if not allowed:
            return False
    return True


def choose_start_tangent_transition(
    model: DualSectionModel,
    path: np.ndarray,
    start_direction: np.ndarray,
    allow_soft: bool,
) -> tuple[np.ndarray, dict]:
    sample_step = float(getattr(settings, "JOINT_ENDPOINT_CURVE_SAMPLE_STEP", 6.0))
    lookahead = max(2, int(getattr(settings, "JOINT_ENDPOINT_TRANSITION_LOOKAHEAD", 5)))
    target_radius = float(getattr(settings, "JOINT_ENDPOINT_MIN_BEND_RADIUS", 100.0))
    max_error = float(getattr(settings, "JOINT_ENDPOINT_MAX_TANGENT_ERROR_DEG", 3.0))
    factors = (0.50, 0.75, 1.00, 1.50, 2.00, 3.00, 4.00)
    candidates = []
    relaxed_candidates = []
    max_join = min(len(path) - 2, lookahead)
    for join_index in range(2, max_join + 1):
        join_direction = path[join_index + 1] - path[join_index]
        chord = dist(path[0], path[join_index])
        if chord < 1e-6 or np.linalg.norm(join_direction) < 1e-9:
            continue
        for factor0 in factors:
            for factor1 in factors:
                curve = cubic_hermite_points(
                    path[0], path[join_index], start_direction, join_direction,
                    chord * factor0, chord * factor1, sample_step,
                )
                local = np.vstack([curve, path[join_index + 1]])
                if not curve_allowed(model, local, allow_soft):
                    continue
                tangent_error = angle_degrees(curve[1] - curve[0], start_direction)
                join_error = angle_degrees(curve[-1] - curve[-2], join_direction)
                radius = minimum_path_bend_radius(local)
                relaxed_candidates.append((radius, tangent_error, join_error, join_index))
                radius_tolerance = max(0.5, 0.02 * target_radius)
                if radius + radius_tolerance < target_radius:
                    continue
                if tangent_error > max_error or join_error > max_error:
                    continue
                radius_shortfall = max(0.0, target_radius - radius)
                error_excess = max(0.0, tangent_error - max_error) + max(0.0, join_error - max_error)
                score = 5000.0 * radius_shortfall + 2000.0 * error_excess + path_length(curve)
                candidates.append((score, curve, join_index, radius, tangent_error, join_error))
    if not candidates:
        if relaxed_candidates:
            best_radius = max(relaxed_candidates, key=lambda item: item[0])
            best_tangent = min(relaxed_candidates, key=lambda item: item[1] + item[2])
            print(
                "[TANGENT] no strict transition; "
                f"best_radius={best_radius[0]:.1f}mm "
                f"(errors={best_radius[1]:.2f}/{best_radius[2]:.2f}deg, join={best_radius[3]}), "
                f"best_errors={best_tangent[1]:.2f}/{best_tangent[2]:.2f}deg "
                f"(radius={best_tangent[0]:.1f}mm, join={best_tangent[3]})"
            )
        raise RuntimeError("no collision-free start tangent transition was found")
    candidates.sort(key=lambda item: item[0])
    _score, curve, join_index, radius, tangent_error, join_error = candidates[0]
    result = remove_duplicate_points(np.vstack([curve, path[join_index + 1:]]))
    return result, {
        "join_index": int(join_index),
        "curve_point_count": int(len(curve)),
        "min_bend_radius": float(radius),
        "tangent_error_deg": float(tangent_error),
        "join_error_deg": float(join_error),
    }


def choose_goal_tangent_transition(
    model: DualSectionModel,
    path: np.ndarray,
    goal_direction: np.ndarray,
    allow_soft: bool,
) -> tuple[np.ndarray, dict]:
    # Reverse the route: arriving at GOAL along goal_direction becomes leaving
    # GOAL along -goal_direction. Reuse the exact same transition search.
    reversed_path = path[::-1].copy()
    transitioned, info = choose_start_tangent_transition(
        model, reversed_path, -norm(goal_direction), allow_soft
    )
    return transitioned[::-1].copy(), info


def enforce_endpoint_tangency(
    model: DualSectionModel,
    path: np.ndarray,
    start_direction: np.ndarray,
    goal_direction: np.ndarray,
    allow_soft: bool,
) -> tuple[np.ndarray, dict]:
    try:
        with_start, start_info = choose_start_tangent_transition(
            model, path, start_direction, allow_soft
        )
        with_both, goal_info = choose_goal_tangent_transition(
            model, with_start, goal_direction, allow_soft
        )
    except RuntimeError:
        if bool(getattr(settings, "JOINT_REQUIRE_SMOOTH_ENDPOINTS", True)):
            raise
        return path, {"required": False, "applied": False}

    start_error = angle_degrees(with_both[1] - with_both[0], start_direction)
    goal_error = angle_degrees(with_both[-1] - with_both[-2], goal_direction)
    validation = joint_validate_path(model, with_both)
    if (
        validation["hard_bad_segments"]
        or validation.get("inter_pipe_bad_segments", 0)
        or (validation["soft_bad_segments"] and not allow_soft)
    ):
        raise RuntimeError("endpoint tangent transition failed final collision validation")
    return with_both, {
        "required": True,
        "applied": True,
        "start": start_info,
        "goal": goal_info,
        "start_tangent_error_deg": float(start_error),
        "goal_tangent_error_deg": float(goal_error),
        "minimum_bend_radius": float(minimum_path_bend_radius(with_both)),
        "maximum_sample_turn_deg": float(maximum_path_turn(with_both)),
    }


def endpoint_anchor_tangency_info(path: np.ndarray, start: np.ndarray, goal: np.ndarray, start_anchor: np.ndarray, goal_anchor: np.ndarray, start_direction: np.ndarray, goal_direction: np.ndarray) -> dict:
    path = remove_duplicate_points(np.asarray(path, dtype=float))
    start_anchor_length = dist(start, start_anchor)
    goal_anchor_length = dist(goal_anchor, goal)
    start_applied = len(path) >= 2 and start_anchor_length > 1e-6 and dist(path[1], start_anchor) < 1e-4
    goal_applied = len(path) >= 2 and goal_anchor_length > 1e-6 and dist(path[-2], goal_anchor) < 1e-4
    start_error = angle_degrees(path[1] - path[0], start_direction) if len(path) >= 2 else float("nan")
    goal_error = angle_degrees(path[-1] - path[-2], goal_direction) if len(path) >= 2 else float("nan")
    start_count = 3 if start_applied and len(path) >= 3 else (2 if start_applied else 0)
    goal_count = 3 if goal_applied and len(path) >= 3 else (2 if goal_applied else 0)
    return {
        "required": True,
        "applied": bool(start_applied and goal_applied),
        "mode": "straight_endpoint_anchor",
        "start": {
            "curve_point_count": int(start_count),
            "anchor": start_anchor.tolist(),
            "length": float(start_anchor_length),
            "tangent_error_deg": float(start_error),
        },
        "goal": {
            "curve_point_count": int(goal_count),
            "anchor": goal_anchor.tolist(),
            "length": float(goal_anchor_length),
            "tangent_error_deg": float(goal_error),
        },
        "start_tangent_error_deg": float(start_error),
        "goal_tangent_error_deg": float(goal_error),
    }


def joint_astar_path(
    profile: RouteProfile,
    space: dict,
    model: DualSectionModel,
    start: np.ndarray,
    goal: np.ndarray,
    start_dir: np.ndarray,
    goal_dir: np.ndarray,
    validation_model: DualSectionModel | None = None,
    waypoints=None,
    cancelled=None,
    search_options=None,
    clamp_segments=(),
) -> tuple[np.ndarray, dict]:
    validation_model = validation_model or model
    cancelled = cancelled or (lambda: False)
    if cancelled():
        raise RuntimeError("route search cancelled")
    options = search_options or {}
    mandatory = [np.asarray(point, dtype=float) for point in waypoints] if waypoints is not None else []
    if any(point.shape != (3,) or not np.isfinite(point).all() for point in mandatory):
        raise ValueError("route waypoints must be finite XYZ points")
    clamps = clamp_records(clamp_segments)
    if clamps and waypoints is None:
        mandatory = [np.asarray(item[key]) for item in clamps for key in ("entry", "exit")]
    forced_exits = set()
    cursor = 0
    for clamp in clamps:
        entry, exit_point = np.asarray(clamp["entry"]), np.asarray(clamp["exit"])
        begin = next((i for i in range(cursor, len(mandatory)-1)
                      if dist(mandatory[i], entry) <= 1e-7), None)
        end = next((i for i in range(begin+1, len(mandatory))
                    if dist(mandatory[i], exit_point) <= 1e-7), None) if begin is not None else None
        if end is None:
            raise RuntimeError(f"卡扣 {clamp['name']} 的入口、出口须按配置顺序经过")
        # Ordinary editor points on the fixed span remain independently
        # checked after forming. The exact edge satisfies them without a bend.
        delta = exit_point-entry
        previous = 0.
        for p in mandatory[begin+1:end]:
            ratio = float(np.dot(p-entry, delta)/np.dot(delta, delta))
            if not previous < ratio < 1. or dist(entry+ratio*delta, p) > .1+1e-8:
                raise RuntimeError(f"卡扣 {clamp['name']} 内的途径点与固定金属直线冲突")
            previous = ratio
        del mandatory[begin+1:end]
        if not all(joint_segment_allowed(check, entry, exit_point, profile.allow_soft)[0]
                   for check in (model, validation_model)):
            raise RuntimeError(f"卡扣 {clamp['name']} 的金属直线与障碍或其他管路冲突")
        forced_exits.add(begin+1)
        cursor = begin+1
    for index, point in enumerate(mandatory, 1):
        hard, soft, _names = model.point_status(point)
        in_bounds = (model.x_values[0] <= point[0] <= model.x_values[-1]
                     and model.y_values[0] <= point[1] <= model.y_values[-1]
                     and space["ranges"]["z"][0] <= point[2] <= space["ranges"]["z"][1])
        if hard or not in_bounds or (soft and not profile.allow_soft):
            raise RuntimeError(f"途径点 {index} {point.tolist()} 不在可通行空间：{_names or '搜索边界或净空不足'}")
        if index > 1 and np.linalg.norm(point - mandatory[index - 2]) <= 1e-8:
            raise ValueError("consecutive route waypoints must have distinct coordinates")
    axes = joint_lattice_axes(space, model, mandatory, options.get("grid_dz"))
    start_anchor = endpoint_anchor(validation_model, start, start_dir, +1.0, profile.allow_soft)
    goal_anchor = endpoint_anchor(validation_model, goal, goal_dir, -1.0, profile.allow_soft)

    # Try the shortest guide through every required point before building a
    # lattice route. Both branches retain the same endpoint and clearance gates.
    if options.get("direct") or options.get("prefer_direct"):
        direct = remove_duplicate_points(np.vstack([start, start_anchor, *mandatory, goal_anchor, goal]))
        if len(direct) >= 3 and curve_allowed(validation_model, direct, profile.allow_soft):
            return direct, {
                "expanded_nodes": 0, "lattice_cost": path_length(direct),
                "ordered_waypoints": [point.tolist() for point in mandatory],
                "endpoint_tangency": endpoint_anchor_tangency_info(
                    direct, start, goal, start_anchor, goal_anchor, start_dir, goal_dir),
            }
        if options.get("direct"):
            raise RuntimeError("途径点之间的直连导线存在环境或管间阻挡")

    starts = nearby_connector_nodes(
        start_anchor, axes, model, profile.allow_soft,
        radius=options.get("connector_radius", 3), keep=options.get("connector_count", 24),
        connection_direction=start_dir,
        direction_from_point=True,
        segment_model=validation_model,
        cancelled=cancelled,
    )
    goals = nearby_connector_nodes(
        goal_anchor, axes, model, profile.allow_soft,
        radius=options.get("connector_radius", 3), keep=options.get("connector_count", 24),
        connection_direction=goal_dir,
        direction_from_point=False,
        segment_model=validation_model,
        cancelled=cancelled,
    )
    if not starts or not goals:
        raise RuntimeError(
            f"{profile.name}: endpoint cannot connect to joint lattice "
            f"(start_candidates={len(starts)}, goal_candidates={len(goals)})"
        )
    goal_cost = {node: cost for node, cost in goals}

    max_nodes = options.get("max_nodes", int(getattr(settings, "JOINT_MAX_EXPANDED_NODES", 250000)))
    heuristic_weight = options.get("weight", float(getattr(settings, "JOINT_HEURISTIC_WEIGHT", 1.08)))
    counter = itertools.count()
    heap = []
    g_score = {}
    came_from = {}
    point_cache = {}
    edge_cache = {}
    coordinate_cache = {}
    can_prove_clear_boxes = (
        type(model) is DualSectionModel
        and not model.reserved_routes
        and not model.allow_hard
    )
    clear_tiles = {}
    clear_neighborhoods = {}
    preference_cache = {}
    step_metrics = {}
    turn_angles = {}

    def node_point(node):
        point = coordinate_cache.get(node)
        if point is None:
            point = coordinate_cache[node] = np.array([axis[i] for axis, i in zip(axes, node)])
        return point

    def neighborhood_is_clear(node):
        # A four-node tile plus its one-node border contains every adjacent
        # edge from its nodes. At an obstacle, try the smaller one-node box.
        tile = tuple(index // 4 for index in node)
        if tile not in clear_tiles:
            low = tuple(
                axis[max(0, index * 4 - 1)]
                for axis, index in zip(axes, tile)
            )
            high = tuple(
                axis[min(len(axis) - 1, index * 4 + 4)]
                for axis, index in zip(axes, tile)
            )
            clear_tiles[tile] = model.lattice_box_is_clear(low, high)
        if clear_tiles[tile]:
            return True

        if node not in clear_neighborhoods:
            low = tuple(axis[max(0, index - 1)] for axis, index in zip(axes, node))
            high = tuple(
                axis[min(len(axis) - 1, index + 1)]
                for axis, index in zip(axes, node)
            )
            clear_neighborhoods[node] = model.lattice_box_is_clear(low, high)
        return clear_neighborhoods[node]

    waypoint_nodes = [
        tuple(int(np.searchsorted(axis, point[axis_index])) for axis_index, axis in enumerate(axes))
        for point in mandatory
    ]
    if any(not np.allclose(node_point(node), point, atol=1e-8, rtol=0.0)
           for node, point in zip(waypoint_nodes, mandatory)):
        raise RuntimeError("could not represent a required waypoint on the search lattice")

    def advance_waypoints(node, next_index):
        while next_index < len(waypoint_nodes) and node == waypoint_nodes[next_index]:
            next_index += 1
        return next_index

    targets = [*mandatory, goal_anchor]
    tails = [0.] * len(targets)
    for i in range(len(targets)-2, -1, -1):
        tails[i] = tails[i+1] + dist(targets[i], targets[i+1])

    def heuristic(node, next_index):
        return math.dist(node_point(node), targets[next_index]) + tails[next_index]

    for node, connector_cost in starts:
        state = (node, advance_waypoints(node, 0))
        if connector_cost < g_score.get(state, float("inf")):
            g_score[state] = connector_cost
            heapq.heappush(heap, (connector_cost + heuristic_weight * heuristic(*state), next(counter), state))

    neighbor_offsets = [
        (dx, dy, dz)
        for dx in (-1, 0, 1)
        for dy in (-1, 0, 1)
        for dz in (-1, 0, 1)
        if (dx, dy, dz) != (0, 0, 0)
    ]
    expanded = 0
    reached = None
    reached_total = float("inf")

    horizontal = max(math.hypot(*(goal_anchor-start_anchor)[:2]), 1.)
    while heap and (max_nodes is None or expanded < max_nodes):
        if expanded % 32 == 0 and cancelled():
            raise RuntimeError("route search cancelled")
        f_value, _order, state = heapq.heappop(heap)
        current, next_waypoint = state
        current_g = g_score.get(state, float("inf"))
        if f_value > current_g + heuristic_weight * heuristic(current, next_waypoint) + 1e-8:
            continue
        expanded += 1

        if next_waypoint == len(mandatory) and current in goal_cost:
            reached = state
            reached_total = current_g + goal_cost[current]
            break

        if expanded % 5000 == 0:
            print(
                f"[JOINT:{profile.name}] expanded={expanded} open={len(heap)} "
                f"distance_to_goal={heuristic(current, next_waypoint):.1f}"
            )
            if options.get("progress"):
                options["progress"](expanded, next_waypoint)

        cp = node_point(current)
        previous_state = came_from.get(state)
        incoming = tuple(cp - node_point(previous_state[0])) if previous_state else None
        incoming_length = math.hypot(*incoming) if incoming is not None else 0.
        angles = turn_angles.setdefault(incoming, {})
        offsets = neighbor_offsets
        free_neighbors = (
            can_prove_clear_boxes
            and next_waypoint not in forced_exits
            and neighborhood_is_clear(current)
        )
        if next_waypoint in forced_exits:
            # Entry and exit may be oblique to every lattice axis. Traverse
            # their already collision-checked chord as a single directed edge.
            target = waypoint_nodes[next_waypoint]
            offsets = [tuple(b-a for a, b in zip(current, target))]
        for dx, dy, dz_index in offsets:
            neighbor = (current[0] + dx, current[1] + dy, current[2] + dz_index)
            if not (0 <= neighbor[0] < len(axes[0]) and 0 <= neighbor[1] < len(axes[1]) and 0 <= neighbor[2] < len(axes[2])):
                continue

            npnt = node_point(neighbor)
            soft_bad = 0
            if not free_neighbors:
                if neighbor not in point_cache:
                    point_cache[neighbor] = model.point_status(npnt)
                hard, soft, _names = point_cache[neighbor]
                if hard or (soft and not profile.allow_soft):
                    continue

                edge_key = (current, neighbor) if current < neighbor else (neighbor, current)
                if edge_key not in edge_cache:
                    edge_cache[edge_key] = model.segment_check(
                        cp, npnt, sample_step=max(SEGMENT_SAMPLE_STEP, 10.0)
                    )
                chk = edge_cache[edge_key]
                soft_bad = chk["soft_bad"]
                if chk["hard_bad"] or chk.get("inter_pipe_bad", 0) or (
                    soft_bad and not profile.allow_soft
                ):
                    continue

            outgoing = (float(npnt[0] - cp[0]), float(npnt[1] - cp[1]), float(npnt[2] - cp[2]))
            metrics = step_metrics.get(outgoing)
            if metrics is None:
                step = math.hypot(*outgoing)
                diagonal = profile.joint_diagonal_xy_w * math.hypot(*outgoing[:2]) / 20.0
                upward = 0.025 * Z_UP_PENALTY * max(0.0, outgoing[2])
                metrics = (step, diagonal, upward)
                step_metrics[outgoing] = metrics
            step, diagonal_xy_cost, upward_cost = metrics
            if dx == 0 or dy == 0 or profile.joint_diagonal_xy_w <= 0.0:
                diagonal_xy_cost = 0.0
            turn_cost = 0.0
            if incoming_length > 1e-9 and step > 1e-9 and profile.joint_turn_w > 0.0:
                if outgoing not in angles:
                    c = max(-1.0, min(
                        1.0,
                        float(np.dot(incoming, outgoing) / (incoming_length * step)),
                    ))
                    angles[outgoing] = profile.joint_turn_w * math.degrees(math.acos(c)) / 90.0
                turn_cost = angles[outgoing]
            if neighbor not in preference_cache:
                progress = max(0.0, min(
                    1.0,
                    math.hypot(
                        float(npnt[0] - start_anchor[0]),
                        float(npnt[1] - start_anchor[1]),
                    ) / horizontal,
                ))
                desired_z = (1.0 - progress) * float(start_anchor[2]) + progress * float(goal_anchor[2])
                desired_z += profile.z_bias * math.sin(math.pi * progress)
                desired_y = (1.0 - progress) * float(start_anchor[1]) + progress * float(goal_anchor[1])
                desired_y += profile.y_bias * math.sin(math.pi * progress)
                preference = 0.012 * profile.goal_pull_w * abs(float(npnt[2]) - desired_z)
                preference += 0.004 * profile.goal_pull_w * abs(float(npnt[1]) - desired_y)
                preference_cache[neighbor] = preference
            preference = preference_cache[neighbor]
            soft_cost = 0.02 * profile.soft_w * soft_bad if profile.allow_soft else 0.0
            tentative = (
                current_g
                + profile.joint_length_w * step
                + preference
                + upward_cost
                + soft_cost
                + turn_cost
                + diagonal_xy_cost
            )
            neighbor_state = (neighbor, advance_waypoints(neighbor, next_waypoint))
            if tentative + 1e-8 < g_score.get(neighbor_state, float("inf")):
                g_score[neighbor_state] = tentative
                came_from[neighbor_state] = state
                priority = tentative + heuristic_weight * heuristic(*neighbor_state)
                heapq.heappush(heap, (priority, next(counter), neighbor_state))

    if reached is None:
        if cancelled():
            raise RuntimeError("route search cancelled")
        limit = "达到阶段节点上限" if heap else "网格队列已搜索完"
        raise RuntimeError(f"{profile.name}: {limit}（已搜索 {expanded} 个状态）")

    states = [reached]
    while states[-1] in came_from:
        states.append(came_from[states[-1]])
    states.reverse()
    nodes = [state[0] for state in states]
    lattice_path = np.asarray([node_point(node) for node in nodes], dtype=float)
    interior = np.vstack([start_anchor, lattice_path, goal_anchor])
    raw_interior = interior
    if mandatory:
        # Smooth each interval independently so line-of-sight shortcuts cannot
        # remove or reorder the exact waypoint vertices.
        waypoint_positions = [1] * states[0][1]
        previous_progress = states[0][1]
        for index, state in enumerate(states[1:], 1):
            if state[1] > previous_progress:
                waypoint_positions.append(index + 1)  # account for start_anchor
                previous_progress = state[1]
        if len(waypoint_positions) != len(mandatory):
            raise RuntimeError("search reconstruction lost an ordered waypoint")
        smooth_parts = []
        boundaries = [0, *waypoint_positions, len(interior) - 1]
        for begin, end in zip(boundaries[:-1], boundaries[1:]):
            part = (smooth_joint_path(model, interior[begin:end + 1], profile.allow_soft)
                    if options.get("keep_connectors")
                    else smooth_joint_path_unlocked(model, interior[begin:end + 1], profile.allow_soft))
            smooth_parts.append(part if not smooth_parts else part[1:])
        smooth_interior = remove_duplicate_points(np.vstack(smooth_parts))
    else:
        smooth_interior = smooth_joint_path(model, raw_interior, profile.allow_soft)
    # Keep endpoint anchors outside line-of-sight smoothing so the requested
    # start/end tangent segments cannot be skipped.
    raw = remove_duplicate_points(np.vstack([start, raw_interior, goal]))
    smooth = remove_duplicate_points(np.vstack([start, smooth_interior, goal]))
    validation = joint_validate_path(validation_model, smooth)
    if (
        validation["hard_bad_segments"]
        or validation.get("inter_pipe_bad_segments", 0)
        or (validation["soft_bad_segments"] and not profile.allow_soft)
    ):
        raise RuntimeError("straight endpoint anchor path failed final collision validation")
    tangent_path = smooth
    tangent_info = endpoint_anchor_tangency_info(
        tangent_path, start, goal, start_anchor, goal_anchor, start_dir, goal_dir
    )
    return tangent_path, {
        "expanded_nodes": int(expanded),
        "raw_point_count": int(len(raw)),
        "line_of_sight_point_count": int(len(smooth)),
        "smoothed_point_count": int(len(tangent_path)),
        "lattice_cost": float(reached_total),
        "ordered_waypoints": [point.tolist() for point in mandatory],
        "start_anchor": start_anchor.tolist(),
        "goal_anchor": goal_anchor.tolist(),
        "endpoint_tangency": tangent_info,
    }


def _insert_hard_waypoints(
    path: np.ndarray,
    waypoints: list[np.ndarray],
    model: DualSectionModel,
    allow_soft: bool,
    waypoint_normals=None,
) -> np.ndarray:
    """Insert required points only where both new chords pass the model."""
    result = remove_duplicate_points(np.asarray(path, dtype=float))
    next_segment = 0
    normals = list(waypoint_normals or [None] * len(waypoints))
    for waypoint, normal in zip(waypoints, normals):
        point = np.asarray(waypoint, dtype=float)
        candidates = []
        for index in range(next_segment, len(result) - 1):
            first = result[index]
            second = result[index + 1]
            bridge = [point]
            if normal is not None:
                axis = norm(np.asarray(normal, dtype=float))
                direction = second - first
                direction = direction - float(np.dot(direction, axis)) * axis
                if float(np.linalg.norm(direction)) < 1e-9:
                    continue
                direction = norm(direction)
                half_length = 2.0 * float(getattr(settings, 'ENGINEERING_HARD_WAYPOINT_MIN_STRAIGHT_MM', 15.0))
                bridge = [point - direction * half_length, point, point + direction * half_length]
            chain = [first, *bridge, second]
            if not all(joint_segment_allowed(model, a, b, allow_soft)[0]
                       for a, b in zip(chain[:-1], chain[1:])):
                continue
            segment = second - first
            denominator = float(np.dot(segment, segment))
            t = 0.0 if denominator <= 1e-12 else float(np.dot(point - first, segment) / denominator)
            t = max(0.0, min(1.0, t))
            nearest = first + t * segment
            candidates.append((float(np.linalg.norm(point - nearest)), index, bridge))
        if not candidates:
            raise RuntimeError(
                f"required guardian cannot be connected without collision: {point.tolist()}"
            )
        _, index, bridge = min(candidates, key=lambda item: item[:2])
        result = np.vstack([result[: index + 1], bridge, result[index + 1:]])
        next_segment = index + len(bridge)
    return remove_duplicate_points(result)


def build_joint_route(
    profile,
    space,
    model,
    start,
    goal,
    start_dir,
    goal_dir,
    validation_model=None,
    hard_waypoints=None,
    hard_waypoint_names=None,
    hard_waypoint_normals=None,
    route_waypoints=None,
    cancelled=None,
    search_options=None,
    clamp_segments=(),
):
    print(f"\n--- Planning {profile.name} with joint X/Y sections ---")
    validation_model = validation_model or model
    path, search_info = joint_astar_path(
        profile, space, model, start, goal, start_dir, goal_dir,
        validation_model=validation_model,
        waypoints=route_waypoints,
        cancelled=cancelled,
        search_options=search_options,
        **({"clamp_segments": clamp_segments} if clamp_segments else {}),
    )
    hard_points = [np.asarray(point, dtype=float) for point in (hard_waypoints or [])]
    if hard_points and route_waypoints is None:
        path = _insert_hard_waypoints(path, hard_points, validation_model, profile.allow_soft,
                                      waypoint_normals=hard_waypoint_normals)
    validation = joint_validate_path(validation_model, path)
    hard_conflicts = hard_conflict_report(validation_model, path)
    hanger_report = hanger_distance_report(
        path,
        settings_hanger_points(settings),
        float(getattr(settings, "HANGER_POINT_DISTANCE_RANGE", 100.0)),
    )
    hard_report = hard_waypoint_report(path, hard_points, hard_waypoint_names, tolerance=0.0)
    if not hard_report["all_within_tolerance"]:
        raise RuntimeError("required guardian was not preserved in the guide route")
    half = max(1, len(path) // 2)
    front_path = path[: half + 1]
    rear_path = path[half:]
    logs = []
    previous_axis = None
    axis_switches = 0
    for index, (a, b) in enumerate(zip(path[:-1], path[1:])):
        delta = np.abs(b - a)
        axis = "y" if delta[1] > delta[0] else "x"
        if previous_axis is not None and axis != previous_axis:
            axis_switches += 1
        previous_axis = axis
        chk = validation_model.segment_check(a, b)
        logs.append({
            "index": index,
            "planner_axis": axis,
            "point": b.tolist(),
            "hard_bad": chk["hard_bad"],
            "soft_bad": chk["soft_bad"],
            "inter_pipe_bad": chk.get("inter_pipe_bad", 0),
        })

    meeting_point = path[half].tolist()
    return {
        "name": profile.name,
        "allow_soft": profile.allow_soft,
        "description": profile.description,
        "strategy_weights": {
            "joint_length_w": float(profile.joint_length_w),
            "joint_turn_w": float(profile.joint_turn_w),
            "joint_diagonal_xy_w": float(profile.joint_diagonal_xy_w),
            "goal_pull_w": float(profile.goal_pull_w),
            "allow_soft": bool(profile.allow_soft),
        },
        "method": "joint_xy_section_lattice_astar",
        "active_pipe_spec": str(getattr(settings, "ACTIVE_PIPE_SPEC", "")),
        "pipe_spec_ids": sorted(getattr(settings, "selected_pipe_spec_ids", lambda: set())()),
        "route_max_envelope_radius": float(getattr(settings, "ROUTE_MAX_ENVELOPE_RADIUS", settings.PIPE_RADIUS)),
        "pipe_segments": list(getattr(settings, "PIPE_SEGMENTS", [])),
        "meeting_point": meeting_point,
        "connection_segment": [meeting_point, meeting_point],
        "front_branch_x": None,
        "rear_branch_x": None,
        "axis_switches": int(axis_switches),
        "path": path.tolist(),
        "front_path": front_path.tolist(),
        "rear_path": rear_path.tolist(),
        "logs": logs,
        "cost": float(search_info["lattice_cost"]),
        "connect_hard_bad": 0,
        "connect_soft_bad": 0,
        "length": float(path_length(path)),
        "point_count": int(len(path)),
        "hanger_distance": hanger_report,
        "hanger_valid": bool(hanger_report["all_within_range"]),
        "hard_waypoints": [point.tolist() for point in hard_points],
        "hard_waypoint_names": list(hard_waypoint_names or []),
        "clamp_segments": clamp_records(clamp_segments),
        "hard_waypoint_report": hard_report,
        "hard_waypoint_valid": bool(hard_report["all_within_tolerance"]),
        "search": search_info,
        **validation,
        "hard_conflicts": hard_conflicts["segments"],
        "hard_conflict_components": hard_conflicts["components"],
        "hard_conflicts_allowed": bool(hard_conflicts["allowed"]),
    }


def distance_to_lines(yz, comp: dict) -> float:
    best = 1e18
    for line in comp.get("lines", []):
        for a, b in zip(line[:-1], line[1:]):
            best = min(best, point_segment_distance_2d(yz, a, b))
    return best


def sampled_path(path: list[list[float]], step: float) -> tuple[list[list[float]], list[float]]:
    samples = [path[0]]
    along = [0.0]
    total = 0.0
    for a, b in zip(path[:-1], path[1:]):
        seg_samples = sample_segment(a, b, step)
        length = dist(a, b)
        count = max(1, len(seg_samples) - 1)
        for idx, p in enumerate(seg_samples[1:], start=1):
            samples.append(p.tolist())
            along.append(total + length * idx / count)
        total += length
    return samples, along


def export_distance_png(space: dict, path: list[list[float]], output: Path) -> None:
    print("[DISTANCE] exporting bidirectional distance png...")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    samples, along = sampled_path(path, float(getattr(settings, "DISTANCE_SAMPLE_STEP", 20.0)))
    sections = space["sections"]
    xs = np.array([s["x"] for s in sections], dtype=float)

    names = sorted({
        comp.get("name", "part")
        for sec in sections
        for comp in sec.get("all_obstacle_section_lines", sec.get("obstacle_section_lines", []))
    })
    profiles = {name: [] for name in names}

    for p in samples:
        si = int(np.argmin(np.abs(xs - float(p[0]))))
        comps = {
            c.get("name", "part"): c
            for c in sections[si].get("all_obstacle_section_lines", sections[si].get("obstacle_section_lines", []))
        }
        yz = [float(p[1]), float(p[2])]
        for name in names:
            comp = comps.get(name)
            if comp is None:
                profiles[name].append(float("nan"))
            else:
                profiles[name].append(max(distance_to_lines(yz, comp) - settings.PIPE_RADIUS, 0.0))

    fig, ax = plt.subplots(figsize=(12, 4.8))
    for name, values in profiles.items():
        arr = np.asarray(values, dtype=float)
        if np.any(np.isfinite(arr)):
            ax.plot(along, np.minimum(arr, settings.DISTANCE_Y_MAX), linewidth=1.4, label=name)

    ax.axhline(settings.DEFAULT_OBSTACLE_CLEARANCE, color="black", linestyle="--", linewidth=1.1)
    ax.set_xlim(0.0, max(along) if along else 1.0)
    ax.set_ylim(0.0, settings.DISTANCE_Y_MAX)
    ax.set_xlabel("Distance along bidirectional pipe route (mm)")
    ax.set_ylabel("Outer wall distance to STEP (mm)")
    ax.grid(True, color="0.88")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()

    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=180)
    plt.close(fig)
    print(f"[DISTANCE] saved: {output}")


def export_html(routes: list[dict], output: Path) -> None:
    print("[HTML] loading STEP meshes...")
    x_range = html_x_range(settings)
    meshes = load_step_meshes_for_html(settings, x_range)
    hanger_points = settings_hanger_points(settings).tolist()
    route_points = [
        p
        for r in routes
        for key in ("path", "front_path", "rear_path")
        for p in r.get(key, [])
    ]
    route_points.extend(hanger_points)
    payload = {
        "meshes": meshes,
        "hanger_points": hanger_points,
        "hanger_point_distance_range": float(getattr(settings, "HANGER_POINT_DISTANCE_RANGE", 100.0)),
        "routes": [
            {
                "name": r["name"],
                "description": r["description"],
                "path": r["path"],
                "front_path": r["front_path"],
                "rear_path": r["rear_path"],
                "meeting_point": r["meeting_point"],
                "front_branch_x": r["front_branch_x"],
                "rear_branch_x": r["rear_branch_x"],
                "length": r["length"],
                "valid": r["valid"],
                "engineering_valid": r["engineering_valid"],
                "hard_bad_segments": r["hard_bad_segments"],
                "soft_bad_segments": r["soft_bad_segments"],
                "allow_hard_conflicts": bool(r.get("allow_hard_conflicts", False)),
                "hard_conflicts_allowed": bool(r.get("hard_conflicts_allowed", False)),
                "hard_conflict_components": r.get("hard_conflict_components", []),
                "hard_conflicts": r.get("hard_conflicts", []),
                "inter_pipe_conflicts_allowed": bool(r.get("inter_pipe_conflicts_allowed", False)),
                "inter_pipe_conflicts": r.get("inter_pipe_conflicts", []),
                "allow_inter_pipe_conflicts": bool(r.get("allow_inter_pipe_conflicts", False)),
                "point_conflicts": r.get("point_conflicts", []),
                "channel_report": r.get("channel_report", {}),
                "diagnostic_only": bool(r.get("diagnostic_only", False)),
                "reason": r.get("reason"),
                "hanger_distance": r.get("hanger_distance", {}),
                "hanger_valid": r.get("hanger_valid", True),
            }
            for r in routes
        ],
        "x_range": list(x_range),
        "aspect_ratio": html_aspect_ratio(x_range, meshes, route_points),
    }

    data_json = json.dumps(payload, ensure_ascii=False)
    colors = ["#ef2929", "#111111", "#2563eb", "#16a34a", "#f97316"]
    colors_json = json.dumps(colors)

    html = """
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <title>Joint X/Y Section Route Preview</title>
  <script src="https://cdn.plot.ly/plotly-2.35.2.min.js"></script>
  <style>
    html, body { margin: 0; height: 100%; font-family: Arial, sans-serif; }
    #plot { width: 100vw; height: 100vh; }
    #panel {
      position: fixed; left: 12px; top: 12px; z-index: 10;
      background: rgba(255,255,255,.88); border: 1px solid #d0d0d0;
      padding: 8px 10px; font-size: 13px; line-height: 1.45;
      max-width: 420px;
    }
  </style>
</head>
<body>
  <div id="panel">
    <strong>Joint X/Y Section Route</strong><br>
    Drag: rotate / Shift+drag: pan / Wheel: zoom<br>
    Red route is the default route.
  </div>
  <div id="plot"></div>
  <script>
const DATA = __DATA__;
const COLORS = __COLORS__;
const traces = [];

for (const mesh of DATA.meshes) {
  traces.push({
    type: "mesh3d",
    name: mesh.name,
    x: mesh.x, y: mesh.y, z: mesh.z,
    i: mesh.i, j: mesh.j, k: mesh.k,
    color: mesh.boundary === "soft" ? "#60a5fa" : mesh.role === "ground" ? "#9ca3af" : "#9b9b9b",
    opacity: mesh.boundary === "soft" ? 0.16 : 0.24,
    flatshading: true,
    hoverinfo: "name",
  });
}

for (let idx = 0; idx < DATA.routes.length; idx++) {
  const route = DATA.routes[idx];
  const path = route.path || [];
  const color = COLORS[idx % COLORS.length];
  const hanger = route.hanger_distance || {};
  const hangerText = hanger.count ? " | Hmax=" + hanger.max_distance.toFixed(1) : "";
  traces.push({
    type: "scatter3d",
    mode: "lines+markers",
    name: route.name + " | L=" + route.length.toFixed(1) + hangerText,
    x: path.map(p => p[0]),
    y: path.map(p => p[1]),
    z: path.map(p => p[2]),
    line: { color, width: idx === 0 ? 8 : 5 },
    marker: { color, size: idx === 0 ? 3 : 2 },
    hovertemplate:
      route.name + "<br>x=%{x:.1f}<br>y=%{y:.1f}<br>z=%{z:.1f}<extra></extra>",
  });

  if (route.front_path && route.front_path.length) {
    traces.push({
      type: "scatter3d",
      mode: "lines",
      name: route.name + " front",
      x: route.front_path.map(p => p[0]),
      y: route.front_path.map(p => p[1]),
      z: route.front_path.map(p => p[2]),
      line: { color, width: 2, dash: "dash" },
      showlegend: false,
      hoverinfo: "skip",
    });
  }
  if (route.rear_path && route.rear_path.length) {
    traces.push({
      type: "scatter3d",
      mode: "lines",
      name: route.name + " rear",
      x: route.rear_path.map(p => p[0]),
      y: route.rear_path.map(p => p[1]),
      z: route.rear_path.map(p => p[2]),
      line: { color, width: 2, dash: "dot" },
      showlegend: false,
      hoverinfo: "skip",
    });
  }
  if (route.meeting_point) {
    traces.push({
      type: "scatter3d",
      mode: "markers",
      name: route.name + " meeting",
      x: [route.meeting_point[0]],
      y: [route.meeting_point[1]],
      z: [route.meeting_point[2]],
      marker: { color, size: 5, symbol: "diamond" },
      showlegend: false,
      hoverinfo: "name",
    });
  }
  for (const conflict of (route.hard_conflicts || [])) {
    const a = conflict.start || [];
    const b = conflict.end || [];
    if (a.length === 3 && b.length === 3) {
      traces.push({
        type: "scatter3d",
        mode: "lines+markers",
        name: route.name + " HARD CONFLICT: " + ((conflict.components || []).join(", ") || "hard boundary"),
        x: [a[0], b[0]], y: [a[1], b[1]], z: [a[2], b[2]],
        line: { color: "#dc2626", width: 12 },
        marker: { color: "#dc2626", size: 5 },
        hovertemplate: route.name + " hard conflict<br>component="
          + ((conflict.components || []).join(", ") || "hard boundary")
          + "<br>x=%{x:.1f}<br>y=%{y:.1f}<br>z=%{z:.1f}<extra></extra>",
      });
    }
  }
  for (const conflict of (route.inter_pipe_conflicts || [])) {
    const a = conflict.closest_point_a || [];
    const b = conflict.closest_point_b || [];
    if (a.length === 3 && b.length === 3) {
      traces.push({
        type: "scatter3d",
        mode: "lines+markers",
        name: route.name + " PIPE INTERFERENCE: " + (conflict.pipe_id_b || "reserved pipe"),
        x: [a[0], b[0]], y: [a[1], b[1]], z: [a[2], b[2]],
        line: { color: "#f97316", width: 14 },
        marker: { color: "#f97316", size: 6, symbol: "x" },
        hovertemplate: route.name + " pipe interference with "
          + (conflict.pipe_id_b || "reserved pipe")
          + "<br>minimum clearance=%{text:.2f} mm<extra></extra>",
        text: [conflict.minimum_clearance, conflict.minimum_clearance],
      });
    }
  }
}

if (DATA.hanger_points && DATA.hanger_points.length) {
  traces.push({
    type: "scatter3d",
    mode: "markers",
    name: "hanger points <= " + DATA.hanger_point_distance_range.toFixed(1) + "mm",
    x: DATA.hanger_points.map(p => p[0]),
    y: DATA.hanger_points.map(p => p[1]),
    z: DATA.hanger_points.map(p => p[2]),
    marker: { color: "#9333ea", size: 6, symbol: "circle" },
    hovertemplate: "hanger<br>x=%{x:.1f}<br>y=%{y:.1f}<br>z=%{z:.1f}<extra></extra>",
  });
}

Plotly.newPlot("plot", traces, {
  margin: { l: 0, r: 0, t: 0, b: 0 },
  scene: {
    aspectmode: "manual",
    aspectratio: DATA.aspect_ratio,
    xaxis: { title: "X mm", range: DATA.x_range },
    yaxis: { title: "Y mm" },
    zaxis: { title: "Z mm" },
  },
  legend: {
    orientation: "v",
    x: 0.17,
    xanchor: "left",
    y: 0.995,
    yanchor: "top",
    bgcolor: "rgba(255,255,255,0.72)",
    bordercolor: "rgba(0,0,0,0)",
  },
}, { responsive: true, scrollZoom: true });
  </script>
</body>
</html>
""".replace("__DATA__", data_json).replace("__COLORS__", colors_json)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding="utf-8")
    print(f"[HTML] saved: {output}")


def plan_pipe_routes(
    space: dict,
    pipe=None,
    reserved_routes=None,
    allow_hard_conflicts: bool | None = None,
    section_cache: tuple[list[dict], list[dict], list[dict], list[dict]] | None = None,
    route_waypoints=None,
    cancelled=None,
    progress=None,
) -> dict:
    """Plan one configured pipe against an already-built planning space.

    The legacy ``main()`` entry remains unchanged and still reads the single
    pipe from ``settings.py``.  Multi-pipe orchestration calls this function
    with a pipe object so endpoint coordinates are not written back globally.
    """
    def value(name, default=None):
        if pipe is None:
            return default
        if isinstance(pipe, dict):
            return pipe.get(name, default)
        return getattr(pipe, name, default)

    extra_clearance = float(getattr(settings, "MAIN2_EXTRA_CLEARANCE", 0.0))
    if not 0.0 <= extra_clearance <= 20.0:
        raise ValueError("MAIN2_EXTRA_CLEARANCE must be between 0 and 20 mm")
    if section_cache is None:
        x_sections = section_polygons(space, "x", extra_clearance=extra_clearance)
        y_sections = section_polygons(space, "y", extra_clearance=extra_clearance)
        validation_x_sections = section_polygons(space, "x")
        validation_y_sections = section_polygons(space, "y")
    else:
        x_sections, y_sections, validation_x_sections, validation_y_sections = section_cache
    if not y_sections:
        raise RuntimeError("planning space does not contain y_sections")
    pipe_radius = value(
        "planning_radius",
        value("outer_radius", value("radius", getattr(settings, "PIPE_RADIUS", 25.0))),
    )
    required_clearance = float(value("required_clearance", 0.0) or 0.0)
    model = DualSectionModel(
        x_sections,
        y_sections,
        reserved_routes=reserved_routes,
        pipe_radius=pipe_radius,
        required_clearance=required_clearance,
    )
    validation_model = DualSectionModel(
        validation_x_sections,
        validation_y_sections,
        reserved_routes=reserved_routes,
        pipe_radius=pipe_radius,
        required_clearance=required_clearance,
    )
    start = np.asarray(value("start", space.get("start", settings.START)), dtype=float)
    goal = np.asarray(value("goal", space.get("goal", settings.GOAL)), dtype=float)
    start_dir_point = np.asarray(value("start_dir", settings.START_DIR_POINT), dtype=float)
    goal_dir_point = np.asarray(value("goal_dir", settings.GOAL_DIR_POINT), dtype=float)
    start_dir = norm(start_dir_point - start)
    goal_dir = norm(goal_dir_point - goal)
    pipe_id = value("pipe_id", None)
    pipe_spec = value("pipe_spec", getattr(settings, "ACTIVE_PIPE_SPEC", ""))
    configured_allow_hard = value("allow_hard_conflicts", False)
    if allow_hard_conflicts is None:
        allow_hard_conflicts = configured_allow_hard
    if not isinstance(allow_hard_conflicts, bool):
        raise ValueError("allow_hard_conflicts must be a boolean")
    if allow_hard_conflicts:
        # Keep the original section geometry, but let this explicitly
        # authorized pipe pass through hard cells while recording each hit.
        model = DualSectionModel(
            x_sections,
            y_sections,
            allow_hard=True,
            reserved_routes=reserved_routes,
            pipe_radius=pipe_radius,
            required_clearance=required_clearance,
        )
        validation_model = DualSectionModel(
            section_polygons(space, "x"),
            section_polygons(space, "y"),
            allow_hard=True,
            reserved_routes=reserved_routes,
            pipe_radius=pipe_radius,
            required_clearance=required_clearance,
        )
    required_hangers = value("required_hangers", ())
    hard_waypoints = []
    hard_waypoint_names = []
    for guardian in required_hangers or ():
        point = guardian.get("point") if isinstance(guardian, dict) else getattr(guardian, "point", None)
        name = guardian.get("name") if isinstance(guardian, dict) else getattr(guardian, "name", None)
        if point is None:
            raise ValueError(f"required guardian {name or '(unnamed)'} has no point")
        hard_waypoints.append(np.asarray(point, dtype=float))
        hard_waypoint_names.append(str(name or f"GUADIAN_{len(hard_waypoint_names) + 1}"))

    routes = []
    profile_failures = []
    profile_timings = []
    clamps = clamp_records(value("clamp_segments", ()))
    clamp_normals = {item['guardian_name']: item['connector']
                     for item in value('double_clamp_constraints', ()) if item.get('guardian_name')}
    for index, profile in enumerate(make_profiles()):
        if cancelled is not None and cancelled():
            error = RuntimeError("route search cancelled")
            error.profile_timings = profile_timings
            raise error
        if progress is not None:
            progress(f"整线搜索：{profile.name}")
        started = time.perf_counter()
        try:
            route = build_joint_route(
                profile, space, model, start, goal, start_dir, goal_dir,
                validation_model=validation_model,
                hard_waypoints=hard_waypoints,
                hard_waypoint_names=hard_waypoint_names,
                hard_waypoint_normals=[clamp_normals.get(name) for name in hard_waypoint_names],
                route_waypoints=route_waypoints,
                cancelled=cancelled,
                **({"clamp_segments": clamps, "search_options": {"prefer_direct": index == 0}} if clamps else {}),
            )
        except RuntimeError as exc:
            profile_timings.append({
                "name": profile.name, "status": "failed", "seconds": time.perf_counter() - started,
            })
            if cancelled is not None and cancelled():
                error = RuntimeError("route search cancelled")
                error.profile_timings = profile_timings
                raise error from exc
            profile_failures.append({
                "name": profile.name,
                "type": type(exc).__name__,
                "reason": str(exc),
            })
            continue
        except Exception as exc:
            profile_timings.append({
                "name": profile.name, "status": "failed", "seconds": time.perf_counter() - started,
            })
            exc.profile_timings = profile_timings
            raise
        profile_timings.append({
            "name": profile.name, "status": "completed", "seconds": time.perf_counter() - started,
            "expanded_nodes": route.get("search", {}).get("expanded_nodes"),
        })
        route["requested_extra_clearance"] = float(extra_clearance)
        route["pipe_id"] = pipe_id
        route["pipe_spec"] = pipe_spec
        route["pipe_radius"] = float(pipe_radius)
        route["allow_hard_conflicts"] = bool(allow_hard_conflicts)
        if pipe_id:
            route["name"] = f"{pipe_id}_{route['name']}"
        routes.append(route)

    if not routes:
        detail = "; ".join(
            f"{item['name']}: {item['reason']}" for item in profile_failures
        )
        requirement = "required guardians" if hard_waypoints else "the planning constraints"
        error = RuntimeError(
            f"{pipe_id or 'pipe'}: no route profile satisfies {requirement}"
            + (f" ({detail})" if detail else "")
        )
        error.profile_timings = profile_timings
        raise error

    default_route = routes[0]
    return {
        "method": "joint_xy_section_lattice_astar",
        "pipe_id": pipe_id,
        "pipe_spec": pipe_spec,
        "pipe_radius": float(pipe_radius),
        "allow_hard_conflicts": bool(allow_hard_conflicts),
        "hard_waypoints": [point.tolist() for point in hard_waypoints],
        "hard_waypoint_names": hard_waypoint_names,
        "clamp_segments": clamps,
        "profile_failures": profile_failures,
        "profile_timings": profile_timings,
        "space_json": str(space.get("source_json", "")),
        "path": default_route["path"],
        "logs": default_route["logs"],
        "cost": default_route["cost"],
        "valid_segments": 0 if (
            default_route["hard_bad_segments"]
            or default_route["soft_bad_segments"]
            or default_route.get("inter_pipe_bad_segments", 0)
        ) else max(0, len(default_route["path"]) - 1),
        "total_segments": max(0, len(default_route["path"]) - 1),
        "routes": routes,
    }


def main() -> None:
    t0 = time.time()
    print("=== Main2 Joint X/Y Section Lattice Planner ===")

    space_path = settings.SPACE_JSON if settings.SPACE_JSON.exists() else settings.SPACE_CHECKPOINT_JSON
    print(f"[LOAD] space: {space_path}")
    space = load_json(space_path)
    extra_clearance = float(getattr(settings, "MAIN2_EXTRA_CLEARANCE", 0.0))
    if not 0.0 <= extra_clearance <= 20.0:
        raise ValueError("MAIN2_EXTRA_CLEARANCE must be between 0 and 20 mm")
    x_sections = section_polygons(space, "x", extra_clearance=extra_clearance)
    y_sections = section_polygons(space, "y", extra_clearance=extra_clearance)
    if not y_sections:
        raise RuntimeError(
            "planning_space.json does not contain y_sections. "
            "Run the updated main1.py before main2.py."
        )
    model = DualSectionModel(x_sections, y_sections)
    # Fixed endpoints and their prescribed tangent curves may lie inside the
    # optional extra-margin band. Validate those transitions against the
    # original engineering clearance, while the A* trunk uses the full margin.
    validation_model = DualSectionModel(
        section_polygons(space, "x"), section_polygons(space, "y")
    )

    start = np.asarray(space.get("start", settings.START), dtype=float)
    goal = np.asarray(space.get("goal", settings.GOAL), dtype=float)
    start_dir = get_start_dir()
    goal_dir = get_goal_dir()

    all_sections = x_sections + y_sections
    soft_total = sum(len(sec["raw"].get("soft_obstacle_section_lines", [])) for sec in all_sections)
    hard_total = sum(len(hard_boundary_lines(sec)) for sec in all_sections)

    print(f"[LOAD] x_sections={len(x_sections)}, y_sections={len(y_sections)}")
    print(f"[LOAD] main2_extra_clearance={extra_clearance:.1f} mm")
    print(f"[LOAD] start={start.tolist()}")
    print(f"[LOAD] goal={goal.tolist()}")
    print(f"[LOAD] start_dir={start_dir.tolist()}")
    print(f"[LOAD] goal_dir={goal_dir.tolist()}")
    print(f"[LOAD] hard_section_records={hard_total}, soft_section_records={soft_total}")
    print(
        f"[PARAM] dx={getattr(settings, 'SECTION_DX', 20.0)}, "
        f"dy={getattr(settings, 'SECTION_DY', 20.0)}, "
        f"dz={getattr(settings, 'JOINT_GRID_DZ', 20.0)}"
    )

    routes = []
    for profile in make_profiles():
        route = build_joint_route(
            profile, space, model, start, goal, start_dir, goal_dir,
            validation_model=validation_model,
        )
        route["requested_extra_clearance"] = float(extra_clearance)
        routes.append(route)
        tangent = route["search"].get("endpoint_tangency", {})
        hanger = route.get("hanger_distance", {})
        hanger_text = ""
        if hanger.get("count", 0):
            hanger_text = (
                f" | hanger={hanger.get('satisfied_count', 0)}/{hanger.get('count', 0)} "
                f"max={hanger.get('max_distance', float('nan')):.1f}mm"
            )
        print(
            f"[JOINT:{profile.name}] done | length={route['length']:.1f} | cost={route['cost']:.1f} | "
            f"valid={route['valid']} | engineering_valid={route['engineering_valid']} | "
            f"axis_switches={route['axis_switches']} expanded={route['search']['expanded_nodes']} | "
            f"startDirErr={tangent.get('start_tangent_error_deg', float('nan')):.2f}deg "
            f"goalDirErr={tangent.get('goal_tangent_error_deg', float('nan')):.2f}deg | "
            f"hardSeg={route['hard_bad_segments']} softSeg={route['soft_bad_segments']} | "
            f"hardSamples={route['hard_bad_samples']} softSamples={route['soft_bad_samples']}"
            f"{hanger_text}"
        )

    default_route = routes[0]
    result = {
        "method": "joint_xy_section_lattice_astar",
        "space_json": str(space_path),
        "hanger_points": settings_hanger_points(settings).tolist(),
        "hanger_point_distance_range": float(getattr(settings, "HANGER_POINT_DISTANCE_RANGE", 100.0)),
        "path": default_route["path"],
        "logs": default_route["logs"],
        "cost": default_route["cost"],
        "valid_segments": 0 if default_route["hard_bad_segments"] or default_route["soft_bad_segments"] else max(0, len(default_route["path"]) - 1),
        "total_segments": max(0, len(default_route["path"]) - 1),
        "routes": routes,
    }

    print("[SAVE] bidirectional route result json...")
    save_json(result, BIDIR_RESULT_JSON)

    export_html(routes, BIDIR_HTML)

    try:
        export_distance_png(space, default_route["path"], BIDIR_DISTANCE_PNG)
    except Exception as exc:
        print(f"[WARN] distance png failed: {type(exc).__name__}: {exc}")

    elapsed = time.time() - t0
    print("\n=== Done ===")
    print(f"[DONE] BIDIR_RESULT_JSON: {BIDIR_RESULT_JSON}")
    print(f"[DONE] BIDIR_HTML: {BIDIR_HTML}")
    print(f"[DONE] BIDIR_DISTANCE_PNG: {BIDIR_DISTANCE_PNG}")
    print(f"[DONE] elapsed={elapsed:.1f}s")


if __name__ == "__main__":
    main()
