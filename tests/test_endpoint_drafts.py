import copy
from dataclasses import asdict
from itertools import combinations
import json

import pytest

from pipe_config import RunConfig
from pipe_ui.endpoint_drafts import build_config, from_config, merge_candidates, validate_draft


def configured(count=1):
    return RunConfig.from_dict({
        "project_name": "任意点工程",
        "pipes": [{
            "pipe_id": f"PIPE_{i + 1:02d}", "pipe_spec": "metal_9",
            "start": [0, i * 40, 0], "goal": [300, i * 40, 0],
            "start_dir": [25, i * 40, 0], "goal_dir": [325, i * 40, 0],
            "priority": i, "required_clearance": 3,
            "engineering_parameters": {"metal_wall_thickness": 1.3},
            "clamp_segments": [{"id": "local-1", "name": "卡扣1",
                                "entry": [140, i * 40, 0], "exit": [160, i * 40, 0]}],
            "pipe_segments": [{"core_spec": "metal_9", "cover_spec": "hose_8DE3",
                               "hose_length_mm": 75, "position_ratio": .6}],
        } for i in range(count)],
        "double_clamps": ([{"name": "双管夹", "pipe_a": "PIPE_01", "clamp_a": "local-1",
                            "pipe_b": "PIPE_02", "clamp_b": "local-1"}] if count > 1 else []),
    })


def point(identity, xyz, **extra):
    return {"id": identity, "name": "点.随便", "kind": "point", "point": xyz,
            "document": "reference.CATPart", "tree_path": f"Part/参考集/{identity}", **extra}


def fresh_draft():
    return {
        "source": {"path": "reference.CATPart", "label": "参考点"},
        "candidates": [point("p1", [0, 0, 0]), point("p2", [200, 0, 0]),
                       point("unused", [0, 0, 0])],
        "pipes": [{"pipe_id": "管1", "pipe_spec": "metal_9", "enabled": True,
                   "start_id": "p1", "goal_id": "p2",
                   "start_direction": {"mode": "axis", "vector": [1, 0, 0]},
                   "goal_direction": {"mode": "vector", "vector": [0, -3, 0]},
                   "hanger_state": "none", "hanger_ids": [],
                   "config": {}}],
    }


def test_legacy_round_trip_keeps_exact_endpoints_engineering_and_metadata():
    config = configured(4)
    draft = from_config(config)
    loaded = json.loads(json.dumps(draft, ensure_ascii=False))
    rebuilt = build_config(loaded)
    assert asdict(rebuilt) == asdict(config)
    assert len(draft["candidates"]) == 16
    assert all(c["legacy"] for c in draft["candidates"])


def test_empty_and_partial_drafts_save_without_fabricated_coordinates():
    assert validate_draft(from_config(None))["pipes"] == []
    draft = fresh_draft()
    draft["pipes"][0]["goal_id"] = None
    draft["pipes"][0]["goal_direction"] = None
    saved = json.loads(json.dumps(validate_draft(draft)))
    assert saved["pipes"][0]["goal_id"] is None
    assert "goal" not in saved["pipes"][0]["config"]
    with pytest.raises(ValueError, match="请选择终点"):
        build_config(saved)


def test_arbitrary_names_and_same_coordinates_do_not_merge_candidate_objects():
    draft = validate_draft(fresh_draft())
    assert len(draft["candidates"]) == 3
    assert draft["candidates"][0]["name"] == draft["candidates"][2]["name"]
    assert draft["candidates"][0]["point"] == draft["candidates"][2]["point"]
    assert build_config(draft).pipes[0].start == (0, 0, 0)


def test_duplicate_assignment_rejected_transactionally_even_on_disabled_pipe():
    original = fresh_draft()
    changed = copy.deepcopy(original)
    second = copy.deepcopy(changed["pipes"][0])
    second.update(pipe_id="管2", enabled=False, goal_id=None)
    changed["pipes"].append(second)
    before = copy.deepcopy(changed)
    with pytest.raises(ValueError, match="不能重复分配"):
        validate_draft(changed)
    assert changed == before
    assert original["pipes"][0]["start_id"] == "p1"
    assert len(original["pipes"]) == 1


def test_duplicate_start_goal_object_rejected():
    draft = fresh_draft()
    draft["pipes"][0]["goal_id"] = "p1"
    with pytest.raises(ValueError, match="不能重复分配"):
        validate_draft(draft)


def test_clearing_assignment_releases_original_object():
    draft = fresh_draft()
    first = draft["pipes"][0]
    first["start_id"] = None
    draft["pipes"].append({"pipe_id": "管2", "start_id": "p1", "enabled": False})
    result = validate_draft(draft)
    assert result["pipes"][1]["start_id"] == "p1"
    assert result["pipes"][0]["start_id"] is None


@pytest.mark.parametrize("selection", [subset for count in range(1, 5)
                                    for subset in combinations(range(4), count)])
def test_any_enabled_pipe_subset_and_clamp_membership(selection):
    draft = from_config(configured(4))
    for index, pipe in enumerate(draft["pipes"]):
        pipe["enabled"] = index in selection
        if not pipe["enabled"]:
            pipe["goal_id"] = None
            pipe["goal_direction"] = None
    config = build_config(draft)
    assert [p.pipe_id for p in config.pipes] == [f"PIPE_{i + 1:02d}" for i in selection]
    assert bool(config.double_clamps) == ({0, 1} <= set(selection))
    assert all(p.clamp_segments for p in config.pipes)
    if not config.double_clamps:
        assert all(not p.double_clamp_constraints for p in config.pipes)


def test_no_enabled_pipes_is_explicit_error():
    draft = fresh_draft()
    draft["pipes"][0]["enabled"] = False
    with pytest.raises(ValueError, match="至少勾选"):
        build_config(draft)


@pytest.mark.parametrize("vector", [[0, 0, 0], [1e-12, 0, 0], [float("nan"), 0, 0],
                                    [float("inf"), 0, 0], [True, 0, 0], [1, 0]])
def test_invalid_direction_rejected_without_mutation(vector):
    draft = fresh_draft()
    draft["pipes"][0]["start_direction"]["vector"] = vector
    original = repr(draft)
    with pytest.raises(ValueError):
        validate_draft(draft)
    assert repr(draft) == original


def test_direction_vectors_encode_outgoing_start_and_incoming_goal():
    config = build_config(fresh_draft())
    pipe = config.pipes[0]
    assert pipe.start_dir == (10, 0, 0)
    assert pipe.goal_dir == (200, -10, 0)
    # Final segment arrives in -Y: its anchor lies on the +Y side of GOAL.
    incoming = [b - a for a, b in zip(pipe.goal, pipe.goal_dir)]
    assert incoming == [0, -10, 0]


def test_changed_legacy_endpoint_preserves_direction_not_old_auxiliary_position():
    draft = from_config(configured())
    draft["candidates"][0]["point"] = [40, 20, 30]
    pipe = build_config(draft).pipes[0]
    assert pipe.start_dir == (50, 20, 30)
    assert pipe.goal_dir == (325, 0, 0)


def test_missing_direction_allowed_in_draft_but_not_selected_run():
    draft = fresh_draft()
    draft["pipes"][0]["goal_direction"] = None
    assert validate_draft(draft)["pipes"][0]["goal_direction"] is None
    with pytest.raises(ValueError, match="终点进入方向"):
        build_config(draft)


def test_line_direction_reversal_and_refresh_preserve_sign():
    draft = fresh_draft()
    line = {"id": "line1", "name": "直线.随便", "kind": "line",
            "point": [0, 0, 0], "direction": [0, 0, 10]}
    draft["candidates"].append(line)
    draft["pipes"][0]["start_direction"] = {
        "mode": "line", "line_id": "line1", "vector": [0, 0, -1]}
    assert build_config(draft).pipes[0].start_dir == (0, 0, -10)
    refreshed = copy.deepcopy(draft["candidates"])
    refreshed[-1]["direction"] = [0, 1, 0]
    updated = merge_candidates(draft, {"source": draft["source"], "candidates": refreshed})
    assert updated["pipes"][0]["start_direction"]["vector"] == [0, -1, 0]
    assert build_config(updated).pipes[0].start_dir == (0, -10, 0)
    assert draft["pipes"][0]["start_direction"]["vector"] == [0, 0, -1]


def test_line_mode_cannot_send_an_unrelated_vector():
    draft = fresh_draft()
    draft["candidates"].append({"id": "line1", "name": "线", "kind": "line",
                                "point": [0, 0, 0], "direction": [1, 0, 0]})
    draft["pipes"][0]["start_direction"] = {
        "mode": "line", "line_id": "line1", "vector": [0, 1, 0]}
    with pytest.raises(ValueError, match="与所选直线不一致"):
        validate_draft(draft)


def test_lost_reference_kept_stale_not_matched_by_name_or_position():
    draft = fresh_draft()
    result = {"source": draft["source"], "candidates": [
        point("replacement", [0, 0, 0]), point("p2", [210, 0, 0])]}
    updated = merge_candidates(draft, result)
    lookup = {p["id"]: p for p in updated["candidates"]}
    assert updated["pipes"][0]["start_id"] == "p1"
    assert lookup["p1"]["stale"] is True
    assert lookup["p2"]["point"] == [210, 0, 0]
    assert "unused" not in lookup
    assert "replacement" in lookup
    with pytest.raises(ValueError, match="起点来源已失效"):
        build_config(updated)
    updated["pipes"][0]["start_id"] = "replacement"
    assert build_config(updated).pipes[0].goal == (210, 0, 0)


def test_refresh_restores_same_identity_and_keeps_legacy_config():
    draft = fresh_draft()
    result = {"source": draft["source"], "candidates": draft["candidates"][1:]}
    stale = merge_candidates(draft, result)
    restored = merge_candidates(stale, {"source": draft["source"], "candidates": draft["candidates"]})
    assert not next(c for c in restored["candidates"] if c["id"] == "p1").get("stale")
    assert build_config(restored)
    original = configured()
    loaded = merge_candidates(from_config(original), result)
    assert asdict(build_config(loaded)) == asdict(original)


def test_missing_direction_line_is_saved_stale_and_blocks_plan():
    draft = fresh_draft()
    draft["candidates"].append({"id": "line1", "name": "线", "kind": "line",
                                "point": [0, 0, 0], "direction": [1, 0, 0]})
    draft["pipes"][0]["start_direction"] = {
        "mode": "line", "line_id": "line1", "vector": [-1, 0, 0]}
    refreshed = merge_candidates(draft, {"source": draft["source"], "candidates": draft["candidates"][:-1]})
    assert validate_draft(refreshed)
    with pytest.raises(ValueError, match="方向线已失效"):
        build_config(refreshed)


def test_validation_result_is_deep_copy_of_nested_engineering_data():
    draft = from_config(configured())
    result = validate_draft(draft)
    result["pipes"][0]["config"]["clamp_segments"][0]["entry"] = [999, 0, 0]
    assert draft["pipes"][0]["config"]["clamp_segments"][0]["entry"] != [999, 0, 0]


def two_point_draft(reversed_direction=False):
    draft = fresh_draft()
    draft["candidates"].append(point("helper", [100, 100, 0]))
    for end in ("start", "goal"):
        draft["pipes"][0][f"{end}_direction"] = {
            "mode": "two_points", "endpoint_id": draft["pipes"][0][f"{end}_id"],
            "point_id": "helper", "reversed": reversed_direction,
            "vector": [999, 0, 0],  # Clients cannot choose a different vector.
        }
    return draft


@pytest.mark.parametrize("reversed_direction,sign", [(False, 1), (True, -1)])
def test_two_points_compute_start_leaving_goal_entering_and_reversal(reversed_direction, sign):
    draft = two_point_draft(reversed_direction)
    normalized = validate_draft(draft)
    row = normalized["pipes"][0]
    diagonal = 2 ** -.5
    assert row["start_direction"]["vector"] == pytest.approx([sign * diagonal, sign * diagonal, 0])
    assert row["goal_direction"]["vector"] == pytest.approx([sign * diagonal, -sign * diagonal, 0])
    assert row["start_direction"]["endpoint_id"] == "p1"
    assert row["goal_direction"]["endpoint_id"] == "p2"
    assert row["start_direction"]["point_id"] == row["goal_direction"]["point_id"] == "helper"
    assert row["start_direction"]["point_order"] == "endpoint_to_helper"
    assert row["goal_direction"]["point_order"] == "helper_to_endpoint"
    assert draft["pipes"][0]["start_direction"]["vector"] == [999, 0, 0]
    pipe = build_config(json.loads(json.dumps(normalized))).pipes[0]
    assert pipe.start_dir == pytest.approx([sign * 10 * diagonal, sign * 10 * diagonal, 0])
    assert pipe.goal_dir == pytest.approx([200 + sign * 10 * diagonal, -sign * 10 * diagonal, 0])


def test_direction_helper_may_be_another_endpoint_and_reused_by_multiple_pipes():
    draft = two_point_draft()
    second = {"pipe_id": "管2", "pipe_spec": "metal_9", "enabled": False,
              "start_id": "helper", "goal_id": None,
              "start_direction": {"mode": "two_points", "endpoint_id": "helper", "point_id": "p2"}}
    draft["pipes"].append(second)
    assert len(validate_draft(draft)["pipes"]) == 2
    assert build_config(draft).pipes[0].start == (0, 0, 0)


@pytest.mark.parametrize("reversed_direction,sign", [(False, 1), (True, -1)])
def test_explicit_endpoint_to_helper_order_persists_for_new_goals(reversed_direction, sign):
    draft = two_point_draft(reversed_direction)
    draft["pipes"][0]["goal_direction"]["point_order"] = "endpoint_to_helper"
    reopened = validate_draft(json.loads(json.dumps(validate_draft(draft))))
    diagonal = 2 ** -.5
    direction = reopened["pipes"][0]["goal_direction"]
    assert direction["point_order"] == "endpoint_to_helper"
    assert direction["vector"] == pytest.approx([-sign * diagonal, sign * diagonal, 0])
    assert build_config(reopened).pipes[0].goal_dir == pytest.approx(
        [200 - sign * 10 * diagonal, sign * 10 * diagonal, 0])


@pytest.mark.parametrize("point_id", ["p1", "unused"])
def test_two_points_reject_coincident_coordinates_even_for_distinct_objects(point_id):
    draft = two_point_draft()
    draft["pipes"][0]["start_direction"]["point_id"] = point_id
    with pytest.raises(ValueError, match="坐标重合"):
        validate_draft(draft)


@pytest.mark.parametrize("change,message", [
    ({"endpoint_id": "p2"}, "与当前端点不一致"),
    ({"point_id": "missing"}, "引用无效"),
    ({"reversed": "false"}, "反向状态格式无效"),
    ({"point_order": "unknown"}, "点序无效"),
])
def test_two_points_reject_invalid_identity_or_reversal(change, message):
    draft = two_point_draft()
    draft["pipes"][0]["start_direction"].update(change)
    with pytest.raises(ValueError, match=message):
        validate_draft(draft)


def test_two_points_reject_line_as_helper():
    draft = two_point_draft()
    draft["candidates"][-1].update(kind="line", direction=[0, 1, 0])
    with pytest.raises(ValueError, match="引用无效"):
        validate_draft(draft)


def test_two_point_refresh_recomputes_measured_vector_and_retains_missing_helper_stale():
    draft = two_point_draft(True)
    refreshed = copy.deepcopy(draft["candidates"])
    refreshed[-1]["point"] = [100, 0, 0]
    moved = merge_candidates(draft, {"source": draft["source"], "candidates": refreshed})
    assert moved["pipes"][0]["start_direction"]["vector"] == [-1, 0, 0]
    assert moved["pipes"][0]["goal_direction"]["vector"] == [-1, 0, 0]
    missing = merge_candidates(moved, {"source": draft["source"], "candidates": refreshed[:-1]})
    assert next(p for p in missing["candidates"] if p["id"] == "helper")["stale"] is True
    assert validate_draft(missing)["pipes"][0]["start_direction"]["point_id"] == "helper"
    with pytest.raises(ValueError, match="方向辅助点已失效"):
        build_config(missing)
    restored = merge_candidates(missing, {"source": draft["source"], "candidates": refreshed})
    assert build_config(restored).pipes[0].start_dir == (-10, 0, 0)


def test_two_point_refresh_does_not_replace_missing_helper_by_same_name_or_position():
    draft = two_point_draft()
    refreshed = copy.deepcopy(draft["candidates"])
    refreshed[-1]["id"] = "replacement"
    missing = merge_candidates(draft, {"source": draft["source"], "candidates": refreshed})
    assert missing["pipes"][0]["start_direction"]["point_id"] == "helper"
    with pytest.raises(ValueError, match="方向辅助点已失效"):
        build_config(missing)
