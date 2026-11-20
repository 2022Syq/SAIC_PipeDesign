"""Clamp bindings use the ordered pair of measured CATIA candidates."""
import copy
from dataclasses import asdict
import json

import pytest

from pipe_config import RunConfig
from pipe_ui.endpoint_drafts import (
    build_config, from_config, merge_candidates, migrate_workbench_config,
    read_workbench_config, validate_draft,
)


def draft():
    return {"candidates": [
        {"id": name, "name": "任意同名点", "kind": "point", "point": point}
        for name, point in [("start", [0, 0, 0]), ("goal", [300, 0, 0]),
                            ("g1", [100, 10, 0]), ("g2", [200, 20, 0])]],
        "pipes": [{"pipe_id": "A", "start_id": "start", "goal_id": "goal",
                   "start_direction": {"mode": "axis", "vector": [1, 0, 0]},
                   "goal_direction": {"mode": "axis", "vector": [1, 0, 0]}}]}


def binding(entry="g1", exit="g2"):
    return {"id": "stable", "name": "卡扣1", "entry_id": entry, "exit_id": exit}


def test_no_clamps_and_legacy_single_bindings_are_optional():
    value = draft()
    assert build_config(value).pipes[0].clamp_segments == ()
    value["pipes"][0].update(hanger_state="selected", hanger_ids=["g1", "g2"])
    normalized = validate_draft(value)
    assert [c["id"] for c in normalized["candidates"]] == ["start", "goal", "g1", "g2"]
    assert normalized["pipes"][0]["clamp_segments"] == []
    assert build_config(normalized).pipes[0].required_hangers == ()


@pytest.mark.parametrize("entry,exit,match", [(None, "g2", "A 入口"), ("g1", None, "B 出口"),
                                               ("g1", "g1", "重合")])
def test_partial_or_coincident_saves_but_blocks_only_enabled_pipe(entry, exit, match):
    value = draft()
    value["pipes"][0]["clamp_segments"] = [binding(entry, exit)]
    normalized = validate_draft(json.loads(json.dumps(validate_draft(value))))
    assert normalized["pipes"][0]["clamp_segments"] == [binding(entry, exit)]
    with pytest.raises(ValueError, match="A 卡扣1.*"+match):
        build_config(normalized)


def test_refresh_remeasures_both_ports_and_preserves_missing_reference_as_stale():
    value = draft()
    value["pipes"][0]["clamp_segments"] = [binding()]
    incoming = copy.deepcopy(value["candidates"][:-1])
    incoming[-1]["point"] = [120, 30, 40]
    result = merge_candidates(value, {"candidates": incoming})
    segment = result["pipes"][0]["config"]["clamp_segments"][0]
    assert segment["entry"] == [120, 30, 40] and segment["exit"] == [200, 20, 0]
    assert result["binding_refresh"]["stale"] == 1
    with pytest.raises(ValueError, match="卡扣1 B 出口 来源已失效"):
        build_config(result)
    result["pipes"][0]["clamp_segments"][0]["exit_id"] = "goal"
    assert build_config(result).pipes[0].clamp_segments[0].exit == (300, 0, 0)


def old_project():
    return {"pipes": [
        {"pipe_id": name, "start": [0, y, 0], "goal": [300, y, 0],
         "start_dir": [10, y, 0], "goal_dir": [310, y, 0], "pipe_spec": "metal_9",
         "required_hangers": [{"name": "same-id", "point": [150, y, 0]}]}
        for name, y in [("A", 0), ("B", 30)]], "double_clamps": [
            {"name": "旧夹具", "pipe_a": "A", "guardian_a": "same-id",
             "pipe_b": "B", "guardian_b": "same-id"}]}


def test_old_unpaired_hangers_become_candidates_even_if_old_pair_is_broken():
    project = old_project()
    project["double_clamps"][0]["guardian_b"] = "已丢失挂点"
    config = read_workbench_config(project)
    normalized = from_config(config)
    assert normalized["double_clamps"] == []
    assert [c["point"] for c in normalized["candidates"] if ":hanger:" in c["id"]] == [
        [150, 0, 0], [150, 30, 0]]
    assert all(not p.required_hangers and not p.double_clamp_constraints
               for p in migrate_workbench_config(config).pipes)
    assert all(not p.clamp_segments for p in build_config(normalized).pipes)


def test_only_explicit_pair_is_applied_even_when_local_ids_match_legacy_names():
    project = old_project()
    for pipe in project["pipes"]:
        y = pipe["start"][1]
        pipe["clamp_segments"] = [{"id": "same-id", "name": "卡扣1", "entry": [100,y,0], "exit": [130,y,0]}]
    old = RunConfig.from_dict(project)
    assert not build_config(from_config(old)).double_clamps
    project["double_clamps"].append({"name": "新夹具", "pipe_a": "A", "clamp_a": "same-id",
                                     "pipe_b": "B", "clamp_b": "same-id"})
    config = read_workbench_config(project)
    migrated = migrate_workbench_config(config)
    rebuilt = build_config(from_config(config))
    assert asdict(migrated) == asdict(rebuilt)
    assert [p.name for p in rebuilt.double_clamps] == ["新夹具"]
    constraint = rebuilt.pipes[0].double_clamp_constraints[0]
    assert (constraint["clamp_id"], constraint["other_clamp_id"]) == ("same-id", "same-id")
    assert (constraint["entry"], constraint["exit"]) == ((100,0,0), (130,0,0))
    assert (constraint["other_entry"], constraint["other_exit"]) == ((100,30,0), (130,30,0))
    # Reversed segments still have the same center and cannot define a connector.
    project["pipes"][1]["clamp_segments"][0].update(entry=[130,0,0], exit=[100,0,0])
    with pytest.raises(ValueError, match="中点重合"):
        read_workbench_config(project)


def test_malformed_geometry_never_enters_planning_config():
    value = draft()
    value["candidates"][-1]["point"] = list(value["candidates"][-2]["point"])
    value["pipes"][0]["clamp_segments"] = [binding()]
    with pytest.raises(ValueError, match="重合"):
        build_config(value)
    value["pipes"][0]["clamp_segments"].append(binding())
    with pytest.raises(ValueError, match="编号重复"):
        validate_draft(value)
