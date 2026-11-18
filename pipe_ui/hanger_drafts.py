"""Candidate bindings for the existing ordered ``required_hangers`` input."""
from __future__ import annotations

from collections import Counter
from collections.abc import Mapping

from pipe_config import GuardianPoint


def normalize_hangers(row, candidates, catalogue):
    """Migrate saved bindings and derive coordinates from measured candidates."""
    pipe_id, config = row["pipe_id"], row["config"]
    if "hanger_state" not in row and "hanger_ids" not in row:
        inherited = config.get("required_hangers")
        if inherited is None:
            row.update(hanger_state="unset", hanger_ids=[])
        else:
            if isinstance(inherited, Mapping):
                inherited = [{"name": name, "point": point} for name, point in inherited.items()]
            if not isinstance(inherited, (list, tuple)):
                raise ValueError(f"{pipe_id} 挂点必须是列表")
            ids = []
            for index, value in enumerate(inherited):
                if not isinstance(value, Mapping):
                    raise ValueError(f"{pipe_id} 旧工程挂点格式无效")
                guardian = GuardianPoint(value.get("name"), value.get("point"))
                identity = f"legacy:{pipe_id}:hanger:{index}"
                candidate = {"id": identity, "name": guardian.name, "kind": "point",
                             "point": list(guardian.point), "legacy": True,
                             "tree_path": f"旧工程/{pipe_id}/挂点/{guardian.name}"}
                if identity in candidates and candidates[identity] != candidate:
                    raise ValueError(f"{pipe_id} 旧工程挂点身份冲突，请重新打开工程")
                if identity not in candidates:
                    candidates[identity] = candidate
                    catalogue.append(candidate)
                ids.append(identity)
            row.update(hanger_state="selected" if ids else "none", hanger_ids=ids)

    state, identities = row.get("hanger_state"), row.get("hanger_ids")
    if state not in {"unset", "none", "selected"}:
        raise ValueError(f"{pipe_id} 挂点状态无效")
    if not isinstance(identities, (list, tuple)) or any(not isinstance(i, str) or not i for i in identities):
        raise ValueError(f"{pipe_id} 挂点引用必须是候选点编号列表")
    if len(set(identities)) != len(identities):
        raise ValueError(f"{pipe_id} 不能重复选择同一个挂点")
    if bool(identities) != (state == "selected"):
        raise ValueError(f"{pipe_id} 挂点状态与所选挂点不一致")
    row["hanger_ids"] = list(identities)
    selected = []
    for identity in identities:
        candidate = candidates.get(identity)
        if candidate is None or candidate["kind"] != "point":
            raise ValueError(f"{pipe_id} 挂点引用无效，请重新选择点")
        selected.append(candidate)
    counts = Counter(item["name"] for item in selected)
    guardians = []
    for item in selected:
        # The existing planner identifies hangers by name. Distinct same-named
        # CATIA points stay distinct; inherited clamp names remain unchanged.
        name = item["name"]
        if counts[name] > 1 and not item.get("legacy"):
            name = f"{name} [{item['id']}]"
        guardians.append({"name": name, "point": list(item["point"])})
    if len({item["name"] for item in guardians}) != len(guardians):
        raise ValueError(f"{pipe_id} 旧工程挂点名称重复")
    config["required_hangers"] = guardians


def require_hangers(row, candidates):
    if row["hanger_state"] == "unset":
        raise ValueError(f"{row['pipe_id']}：请先选择挂点，或明确确认本管无挂点")
    for identity in row["hanger_ids"]:
        candidate = candidates[identity]
        if candidate.get("stale"):
            raise ValueError(f"{row['pipe_id']}：挂点“{candidate['name']}”来源已失效，请重新选择")


def require_clamp_hangers(pipes, clamps):
    """Explain a dangling existing clamp without deleting or redesigning it."""
    names = {pipe["pipe_id"]: {hanger["name"] for hanger in pipe["required_hangers"]}
             for pipe in pipes}
    for clamp in clamps:
        for side in ("a", "b"):
            pipe_id, name = clamp[f"pipe_{side}"], clamp[f"guardian_{side}"]
            if name not in names[pipe_id]:
                raise ValueError(f"{pipe_id} 挂点“{name}”仍被双管夹“{clamp['name']}”引用，不能移除；请保留原挂点绑定")
