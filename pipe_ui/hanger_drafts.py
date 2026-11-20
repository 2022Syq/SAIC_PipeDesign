"""Ordered workbench clamp segments, bound to CATIA candidate identities."""
from __future__ import annotations

import math
from collections.abc import Mapping
from urllib.parse import quote

from pipe_config import ClampSegment, GuardianPoint


PORTS = (("entry", "A 入口"), ("exit", "B 出口"))


def _add_saved_point(candidates, catalogue, identity, name, xyz, path):
    point = GuardianPoint(name, xyz)
    if identity not in candidates:
        candidate = {"id": identity, "name": point.name, "kind": "point", "point": list(point.point),
                     "legacy": True, "tree_path": path}
        candidates[identity] = candidate
        catalogue.append(candidate)
    return identity


def normalize_clamps(row, candidates, catalogue):
    """Only binding IDs select a measured point. Partial segments stay editable."""
    pipe_id, config = row["pipe_id"], row["config"]
    # Keep the measured catalogue from bound drafts. A missing old identity
    # still has a usable saved coordinate in coordinate-only configurations.
    inherited = config.get("required_hangers", ()) or ()
    if isinstance(inherited, Mapping):
        inherited = [{"name": name, "point": xyz} for name, xyz in inherited.items()]
    old_ids = row.get("hanger_ids") or []
    for index, value in enumerate(inherited):
        if index < len(old_ids) and old_ids[index] in candidates:
            continue
        if not isinstance(value, Mapping):
            raise ValueError(f"{pipe_id} 旧工程挂点格式无效")
        _add_saved_point(candidates, catalogue, f"legacy:{pipe_id}:hanger:{index}",
                         value.get("name"), value.get("point"), f"旧工程/{pipe_id}/挂点/{value.get('name')}")
    if "clamp_segments" not in row:
        bindings = []
        for item in config.get("clamp_segments", ()):
            segment = ClampSegment(**item)
            binding = {"id": segment.id, "name": segment.name}
            for port, label in PORTS:
                identity = f"saved-clamp:{quote(pipe_id, safe='')}:{quote(segment.id, safe='')}:{port}"
                binding[f"{port}_id"] = _add_saved_point(
                    candidates, catalogue, identity, f"{segment.name} {label}", getattr(segment, port),
                    f"已保存/{pipe_id}/{segment.name}/{label}")
            bindings.append(binding)
        row["clamp_segments"] = bindings
    row.pop("hanger_ids", None)
    row.pop("hanger_state", None)
    config["required_hangers"] = []
    config.pop("double_clamp_constraints", None)
    segments = row["clamp_segments"]
    if not isinstance(segments, (list, tuple)):
        raise ValueError(f"{pipe_id} 卡扣必须是有序列表")
    seen = set()
    measured = []
    for segment in segments:
        if not isinstance(segment, Mapping):
            raise ValueError(f"{pipe_id} 卡扣格式无效")
        for key in ("id", "name"):
            if not isinstance(segment.get(key), str) or not segment[key].strip():
                raise ValueError(f"{pipe_id} 卡扣编号和名称不能为空")
            segment[key] = segment[key].strip()
        if segment["id"] in seen:
            raise ValueError(f"{pipe_id} 卡扣编号重复")
        seen.add(segment["id"])
        current = {"id": segment["id"], "name": segment["name"]}
        for port, label in PORTS:
            identity = segment.setdefault(f"{port}_id", None)
            if identity is None:
                continue
            if not isinstance(identity, str) or identity not in candidates or candidates[identity]["kind"] != "point":
                raise ValueError(f"{pipe_id} {segment['name']} {label} 引用无效，请重新选择点")
            current[port] = list(candidates[identity]["point"])
        if "entry" in current and "exit" in current:
            measured.append(current)
    config["clamp_segments"] = measured


def require_clamps(row, candidates):
    for segment in row["clamp_segments"]:
        title = f"{row['pipe_id']} {segment['name']}"
        for port, label in PORTS:
            identity = segment[f"{port}_id"]
            if not identity:
                raise ValueError(f"{title} 缺少 {label}，请完成选点或删除该卡扣")
            if candidates[identity].get("stale"):
                raise ValueError(f"{title} {label} 来源已失效，请重新选择")
        if math.dist(candidates[segment["entry_id"]]["point"], candidates[segment["exit_id"]]["point"]) <= 1e-9:
            raise ValueError(f"{title} 的 A 入口与 B 出口重合，请重新选点")
