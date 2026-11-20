"""Editable endpoint assignments; incomplete drafts never masquerade as runs.

CATIA candidates keep their object identity even when coordinates coincide.
The planner still receives its existing endpoint/auxiliary-point contract.
"""
from __future__ import annotations

import copy
from dataclasses import asdict
import math
from collections.abc import Mapping

from pipe_config import DoubleClamp, RunConfig, spec_outer_radius
from .hanger_drafts import PORTS, normalize_clamps, require_clamps


_ENDS = (("start", "起点"), ("goal", "终点"))
_MODES = {"axis", "vector", "line", "legacy", "two_points"}


def _array(value, label):
    if not isinstance(value, (list, tuple)):
        raise ValueError(f"{label}必须是列表")
    return value


def _object(value, label):
    if not isinstance(value, Mapping):
        raise ValueError(f"{label}格式无效")
    return value


def _text(value, label):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label}不能为空")
    return value.strip()


def _vector(value, label):
    values = _array(value, label)
    if len(values) != 3 or any(isinstance(v, bool) for v in values):
        raise ValueError(f"{label}需要三个有限数字")
    try:
        numbers = [float(v) for v in values]
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{label}需要三个有限数字") from exc
    if not all(math.isfinite(v) for v in numbers):
        raise ValueError(f"{label}需要三个有限数字")
    return numbers


def _unit(value, label):
    numbers = _vector(value, label)
    length = math.hypot(*numbers)
    if length <= 1e-9 or not math.isfinite(length):
        raise ValueError(f"{label}不能是零向量")
    return [v / length for v in numbers]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _two_point_direction(direction, identity, candidates, end, label):
    """Derive travel direction from the measured endpoint/helper identities."""
    endpoint_id = _text(direction.get("endpoint_id"), f"{label}方向端点")
    point_id = _text(direction.get("point_id"), f"{label}方向辅助点")
    if endpoint_id != identity:
        raise ValueError(f"{label}方向端点与当前端点不一致，请重新选择方向")
    endpoint, helper = candidates.get(endpoint_id), candidates.get(point_id)
    if endpoint is None or helper is None or endpoint["kind"] != "point" or helper["kind"] != "point":
        raise ValueError(f"{label}两点方向引用无效，请重新选择点")
    reversed_direction = direction.setdefault("reversed", False)
    if not isinstance(reversed_direction, bool):
        raise ValueError(f"{label}方向反向状态格式无效")
    delta = [b - a for a, b in zip(endpoint["point"], helper["point"])]
    if math.hypot(*delta) <= 1e-9:
        raise ValueError(f"{label}端点与方向辅助点坐标重合，请选择不同位置")
    # Untagged goals were saved with the pre-v3.5 helper-to-endpoint order.
    order = direction.setdefault("point_order", "helper_to_endpoint" if end == "goal" else "endpoint_to_helper")
    if order not in ("endpoint_to_helper", "helper_to_endpoint"):
        raise ValueError(f"{label}两点方向的点序无效")
    sign = (-1. if order == "helper_to_endpoint" else 1.) * (-1. if reversed_direction else 1.)
    direction.update(endpoint_id=endpoint_id, point_id=point_id,
                     vector=[sign * v for v in _unit(delta, f"{label}方向")])


def _explicit_pairs(clamps):
    """An old single-point link carries no information about the new two ports."""
    pairs = []
    for clamp in clamps:
        _object(clamp, "双管夹")
        if clamp.get("clamp_a") is not None or clamp.get("clamp_b") is not None:
            pairs.append(clamp)
    return pairs


def read_workbench_config(value):
    """Read old project configurations even when their old guardian links have gone."""
    return RunConfig.from_dict({**value, "double_clamps": _explicit_pairs(value.get("double_clamps") or [])})


def migrate_workbench_config(config):
    """Drop retired single-point constraints before running workbench geometry checks."""
    pipes = [asdict(pipe) for pipe in config.pipes]
    for pipe in pipes:
        pipe["required_hangers"] = []
    return read_workbench_config({**config.metadata, "pipes": pipes,
                                  "double_clamps": [asdict(pair) for pair in config.double_clamps]})


def from_config(config: RunConfig | None) -> dict:
    """Keep old configurations editable without requiring a CATIA rescan."""
    draft = {"source": None, "candidates": [], "pipes": [],
             "metadata": {}, "double_clamps": []}
    if config is None:
        return draft
    draft["metadata"] = copy.deepcopy(dict(config.metadata))
    draft["double_clamps"] = _explicit_pairs([asdict(clamp) for clamp in config.double_clamps])
    for pipe in config.pipes:
        row = {"pipe_id": pipe.pipe_id, "pipe_spec": pipe.pipe_spec,
               "enabled": True, "config": asdict(pipe)}
        for end, label in _ENDS:
            identity = f"legacy:{pipe.pipe_id}:{end}"
            point = list(getattr(pipe, end))
            reference = list(getattr(pipe, f"{end}_dir"))
            draft["candidates"].append({
                "id": identity, "name": f"{pipe.pipe_id} {label}", "kind": "point",
                "point": point, "legacy": True, "tree_path": f"{pipe.pipe_id}/{end}",
            })
            row[f"{end}_id"] = identity
            row[f"{end}_direction"] = {"mode": "legacy", "vector": _unit(
                [b - a for a, b in zip(point, reference)], f"{pipe.pipe_id} {label}方向")}
        normalize_clamps(row, {item["id"]: item for item in draft["candidates"]}, draft["candidates"])
        draft["pipes"].append(row)
    return draft


def validate_draft(value) -> dict:
    """Return a normalized independent copy, permitting empty endpoint slots.

    Missing objects survive refresh as stale candidate records. They can be
    saved and displayed, but ``build_config`` refuses to plan with them.
    """
    draft = copy.deepcopy(dict(_object(value, "端点草稿")))
    if draft.get("source") is not None:
        _object(draft["source"], "参考来源")
    draft.setdefault("source", None)
    draft["metadata"] = dict(_object(draft.get("metadata", {}), "工程信息"))
    draft["double_clamps"] = _explicit_pairs(_array(draft.get("double_clamps", []), "双管夹"))
    candidates = {}
    draft["candidates"] = list(_array(draft.get("candidates", []), "候选点线"))
    for item in draft["candidates"]:
        _object(item, "候选点线")
        identity = _text(item.get("id"), "候选对象编号")
        if identity in candidates:
            raise ValueError(f"候选对象编号重复：{identity}")
        item["id"] = identity
        if item.get("kind") not in {"point", "line"}:
            raise ValueError("候选对象必须是点或直线")
        item["name"] = _text(item.get("name", identity), "候选对象名称")
        item["point"] = _vector(item.get("point"), f"{item['name']} 坐标")
        if "stale" in item and not isinstance(item["stale"], bool):
            raise ValueError("候选对象失效状态格式无效")
        if item["kind"] == "line":
            item["direction"] = _unit(item.get("direction"), f"{item['name']} 直线方向")
        candidates[identity] = item

    draft["pipes"] = list(_array(draft.get("pipes", []), "管路"))
    pipe_ids, assigned = set(), {}
    for row in draft["pipes"]:
        _object(row, "管路")
        pipe_id = _text(row.get("pipe_id"), "管路编号")
        if pipe_id in pipe_ids:
            raise ValueError(f"管路编号重复：{pipe_id}")
        pipe_ids.add(pipe_id)
        row["pipe_id"] = pipe_id
        row["pipe_spec"] = _text(row.get("pipe_spec", "metal_9"), "管路规格")
        spec_outer_radius(row["pipe_spec"])
        row.setdefault("enabled", True)
        if not isinstance(row["enabled"], bool):
            raise ValueError(f"{pipe_id} 参与规划状态格式无效")
        row["config"] = dict(_object(row.get("config", {}), f"{pipe_id} 工程参数"))
        normalize_clamps(row, candidates, draft["candidates"])
        for end, label in _ENDS:
            identity = row.setdefault(f"{end}_id", None)
            if identity is not None:
                identity = _text(identity, f"{pipe_id} {label}编号")
                row[f"{end}_id"] = identity
                candidate = candidates.get(identity)
                if candidate is None or candidate["kind"] != "point":
                    raise ValueError(f"{pipe_id} {label}引用无效，请重新选择点")
                if identity in assigned:
                    raise ValueError(f"{candidate['name']} 已用于 {assigned[identity]}，不能重复分配")
                assigned[identity] = f"{pipe_id} {label}"
            direction = row.setdefault(f"{end}_direction", None)
            if direction is None:
                continue
            _object(direction, f"{pipe_id} {label}方向")
            if direction.get("mode") not in _MODES:
                raise ValueError(f"{pipe_id} {label}方向方式无效")
            if direction["mode"] == "two_points":
                _two_point_direction(direction, identity, candidates, end, f"{pipe_id} {label}")
                continue
            direction["vector"] = _unit(direction.get("vector"), f"{pipe_id} {label}方向")
            if direction["mode"] == "line":
                line_id = _text(direction.get("line_id"), f"{pipe_id} {label}方向线")
                line = candidates.get(line_id)
                if line is None or line["kind"] != "line":
                    raise ValueError(f"{pipe_id} {label}方向线引用无效，请重新选择")
                if abs(abs(_dot(direction["vector"], line["direction"])) - 1.) > 1e-8:
                    raise ValueError(f"{pipe_id} {label}方向与所选直线不一致，请重新选择方向")
                direction["line_id"] = line_id
    segments_by_pipe = {row["pipe_id"]: {segment["id"] for segment in row["clamp_segments"]}
                        for row in draft["pipes"]}
    paired = set()
    for raw_pair in draft["double_clamps"]:
        pair = DoubleClamp.from_dict(raw_pair)
        for pipe_id, segment_id in ((pair.pipe_a, pair.clamp_a), (pair.pipe_b, pair.clamp_b)):
            if segment_id not in segments_by_pipe.get(pipe_id, set()):
                raise ValueError(f"双管夹 {pair.name} 引用的 {pipe_id} 卡扣 {segment_id} 不存在")
            if (pipe_id, segment_id) in paired:
                raise ValueError(f"{pipe_id} 卡扣 {segment_id} 已绑定其他双管夹")
            paired.add((pipe_id, segment_id))
    return draft


def _auxiliary_point(base, end, point, vector):
    """Preserve exact legacy coordinates until their endpoint/direction changes."""
    if base.get(end) is not None and base.get(f"{end}_dir") is not None:
        old_point = _vector(base[end], end)
        old_aux = _vector(base[f"{end}_dir"], f"{end}_dir")
        delta = [b - a for a, b in zip(old_point, old_aux)]
        if old_point == point and math.hypot(*delta) > 1e-9:
            old_unit = _unit(delta, f"{end}_dir")
            if max(abs(a - b) for a, b in zip(old_unit, vector)) < 1e-12:
                return old_aux
    return [p + 10. * v for p, v in zip(point, vector)]


def build_config(value) -> RunConfig:
    """Convert exactly the enabled, complete rows to the existing run schema."""
    draft = validate_draft(value)
    enabled = [row for row in draft["pipes"] if row["enabled"]]
    if not enabled:
        raise ValueError("请至少勾选一根参与规划的管路")
    candidates = {item["id"]: item for item in draft["candidates"]}
    pipes = []
    for row in enabled:
        pipe_id = row["pipe_id"]
        base = copy.deepcopy(row["config"])
        pipe = {**base, "pipe_id": pipe_id, "pipe_spec": row["pipe_spec"]}
        for end, label in _ENDS:
            identity = row[f"{end}_id"]
            if identity is None:
                raise ValueError(f"{pipe_id}：请选择{label}，或取消参与规划")
            candidate = candidates[identity]
            if candidate.get("stale"):
                raise ValueError(f"{pipe_id}：{label}来源已失效，请重新选择")
            direction = row[f"{end}_direction"]
            if direction is None:
                raise ValueError(f"{pipe_id}：请设置{label}{'离开' if end == 'start' else '进入'}方向")
            if direction["mode"] == "line" and candidates[direction["line_id"]].get("stale"):
                raise ValueError(f"{pipe_id}：{label}方向线已失效，请重新选择")
            if direction["mode"] == "two_points" and candidates[direction["point_id"]].get("stale"):
                raise ValueError(f"{pipe_id}：{label}方向辅助点已失效，请重新选择")
            pipe[end] = candidate["point"]
            pipe[f"{end}_dir"] = _auxiliary_point(base, end, candidate["point"], direction["vector"])
        if math.dist(pipe["start"], pipe["goal"]) <= 1e-9:
            raise ValueError(f"{pipe_id}：起点与终点坐标重合，请选择不同位置")
        require_clamps(row, candidates)
        pipes.append(pipe)
    enabled_ids = {row["pipe_id"] for row in enabled}
    clamps = [copy.deepcopy(c) for c in draft["double_clamps"]
              if c.get("pipe_a") in enabled_ids and c.get("pipe_b") in enabled_ids]
    return RunConfig.from_dict({**draft["metadata"], "pipes": pipes, "double_clamps": clamps})


def merge_candidates(value, result) -> dict:
    """Refresh one selected source without guessing replacements for lost refs.

    Missing assigned records remain visible and stale. Legacy coordinates remain
    usable because they never claimed a live CATIA identity. Unused old records
    are discarded when the selected source changes.
    """
    draft = validate_draft(value)
    incoming = validate_draft({"source": result.get("source"),
                               "candidates": result.get("candidates", [])})
    previous = {item["id"]: item for item in draft["candidates"]}
    fresh = {item["id"]: item for item in incoming["candidates"]}
    used = set()
    for row in draft["pipes"]:
        for segment in row["clamp_segments"]:
            used.update(segment[f"{port}_id"] for port, _ in PORTS if segment[f"{port}_id"])
        for end, _label in _ENDS:
            identity = row[f"{end}_id"]
            if identity:
                used.add(identity)
            direction = row[f"{end}_direction"]
            if direction and direction["mode"] == "two_points":
                used.update((direction["endpoint_id"], direction["point_id"]))
            if direction and direction["mode"] == "line":
                line_id = direction["line_id"]
                used.add(line_id)
                if line_id in fresh:
                    old_line, new_line = previous[line_id], fresh[line_id]
                    if new_line["kind"] != "line":
                        raise ValueError("刷新后的参考对象类型变化，请重新选择来源")
                    sign = -1. if _dot(direction["vector"], old_line["direction"]) < 0 else 1.
                    direction["vector"] = [sign * v for v in new_line["direction"]]
    for identity, item in previous.items():
        if identity in fresh:
            if fresh[identity]["kind"] != item["kind"]:
                raise ValueError("刷新后的参考对象类型变化，请重新选择来源")
        elif item.get("legacy") or identity in used:
            retained = copy.deepcopy(item)
            if not item.get("legacy"):
                retained["stale"] = True
            fresh[identity] = retained
    draft["source"] = incoming["source"]
    draft["candidates"] = list(fresh.values())
    draft["binding_refresh"] = {
        "retained": sum(identity in used and not item.get("stale") and not item.get("legacy")
                        for identity, item in fresh.items()),
        "legacy_retained": sum(identity in used and bool(item.get("legacy"))
                               for identity, item in fresh.items()),
        "stale": sum(identity in used and bool(item.get("stale")) for identity, item in fresh.items()),
        "removed_unused": sum(identity not in fresh for identity in previous),
    }
    if "scope_ids" in result:
        draft["scope_ids"] = copy.deepcopy(result["scope_ids"])
    return validate_draft(draft)
