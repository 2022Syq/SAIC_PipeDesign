"""v3.1 ordered candidate hangers without changing the planner contract."""
import copy
from dataclasses import asdict
import json

import pytest

from pipe_config import RunConfig
from pipe_ui.endpoint_drafts import build_config, from_config, merge_candidates, validate_draft


def draft():
    return {"candidates": [
        {"id": name, "name": name, "kind": "point", "point": point}
        for name, point in [("start", [0, 0, 0]), ("goal", [300, 0, 0]),
                            ("g1", [100, 10, 0]), ("g2", [200, 20, 0])]],
        "pipes": [{"pipe_id": "A", "start_id": "start", "goal_id": "goal",
                   "start_direction": {"mode": "axis", "vector": [1, 0, 0]},
                   "goal_direction": {"mode": "axis", "vector": [1, 0, 0]},
                   "hanger_state": "unset", "hanger_ids": []}]}


def test_unset_saves_but_blocks_plan_and_none_is_explicit():
    value = validate_draft(draft())
    assert value["pipes"][0]["hanger_state"] == "unset"
    assert json.loads(json.dumps(value))["pipes"][0]["hanger_ids"] == []
    with pytest.raises(ValueError, match="明确确认本管无挂点"):
        build_config(value)
    value["pipes"][0]["hanger_state"] = "none"
    assert build_config(value).pipes[0].required_hangers == ()


def test_candidate_order_is_the_existing_required_hanger_order():
    value = draft()
    row = value["pipes"][0]
    row.update(hanger_state="selected", hanger_ids=["g2", "g1"])
    row["config"] = {"required_hangers": [{"name": "forged", "point": [999, 0, 0]}]}
    result = build_config(value).pipes[0].required_hangers
    assert [(g.name, g.point) for g in result] == [("g2", (200, 20, 0)), ("g1", (100, 10, 0))]
    row["hanger_ids"].reverse()
    assert [g.name for g in build_config(value).pipes[0].required_hangers] == ["g1", "g2"]
    row["hanger_ids"].pop()
    assert [g.name for g in build_config(value).pipes[0].required_hangers] == ["g1"]


@pytest.mark.parametrize("state,ids", [("none", ["g1"]), ("unset", ["g1"]),
                                     ("selected", []), ("invalid", [])])
def test_mismatched_states_are_rejected(state, ids):
    value = draft()
    value["pipes"][0].update(hanger_state=state, hanger_ids=ids)
    with pytest.raises(ValueError, match="挂点状态"):
        validate_draft(value)


def test_same_point_is_not_added_twice_but_cross_role_reference_is_allowed():
    value = draft()
    value["pipes"][0].update(hanger_state="selected", hanger_ids=["g1", "g1"])
    with pytest.raises(ValueError, match="不能重复选择"):
        validate_draft(value)
    value["pipes"][0]["hanger_ids"] = ["start"]
    assert validate_draft(value)["pipes"][0]["hanger_ids"] == ["start"]


def test_equal_display_names_keep_distinct_hangers():
    value = draft()
    for item in value["candidates"][2:]:
        item["name"] = "任意点"
    value["pipes"][0].update(hanger_state="selected", hanger_ids=["g1", "g2"])
    result = build_config(value).pipes[0].required_hangers
    assert len({g.name for g in result}) == 2
    assert result[0].point != result[1].point


def test_refresh_updates_measured_hangers_and_retains_missing_as_stale():
    value = draft()
    value["pipes"][0].update(hanger_state="selected", hanger_ids=["g1", "g2"])
    incoming = copy.deepcopy(value["candidates"][:-1])
    incoming[-1]["point"] = [120, 30, 40]
    result = merge_candidates(value, {"source": {"label": "新来源"}, "candidates": incoming})
    assert result["pipes"][0]["config"]["required_hangers"][0]["point"] == [120, 30, 40]
    assert result["binding_refresh"]["stale"] == 1
    with pytest.raises(ValueError, match="挂点.*来源已失效"):
        build_config(result)
    result["pipes"][0]["hanger_ids"] = ["g1"]
    assert build_config(result).pipes[0].required_hangers[0].point == (120, 30, 40)


def test_old_config_and_old_draft_preserve_names_coordinates_and_double_clamps():
    config = RunConfig.from_dict({"pipes": [
        {"pipe_id": name, "start": [0, y, 0], "goal": [300, y, 0],
         "start_dir": [10, y, 0], "goal_dir": [310, y, 0], "pipe_spec": "metal_9",
         "required_hangers": [{"name": "G" + name, "point": [150, y, 0]}]}
        for name, y in [("A", 0), ("B", 30)]], "double_clamps": [
            {"name": "AB", "pipe_a": "A", "guardian_a": "GA", "pipe_b": "B", "guardian_b": "GB"}]})
    value = from_config(config)
    assert all(row["hanger_state"] == "selected" for row in value["pipes"])
    assert all(next(p for p in value["candidates"] if p["id"] == row["hanger_ids"][0])["legacy"]
               for row in value["pipes"])
    assert asdict(build_config(value)) == asdict(config)
    for row in value["pipes"]:
        del row["hanger_state"], row["hanger_ids"]
    value["candidates"] = [item for item in value["candidates"] if ":hanger:" not in item["id"]]
    assert asdict(build_config(json.loads(json.dumps(value)))) == asdict(config)
    normalized = validate_draft(value)
    normalized["pipes"][0].update(hanger_state="none", hanger_ids=[])
    with pytest.raises(ValueError, match="仍被双管夹.*引用"):
        build_config(normalized)
