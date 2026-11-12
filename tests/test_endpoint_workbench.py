"""Exercise v2.1 endpoint drafts at the Workbench persistence/worker boundary."""
import copy
from dataclasses import asdict
from itertools import combinations
from pathlib import Path
import threading
from types import SimpleNamespace

import pytest

from pipe_config import RunConfig
from pipe_ui import app as app_module
from pipe_ui.app import Workbench, read_json, write_json
from pipe_ui.endpoint_drafts import from_config
from pipe_ui.engineering import COVERS, config_payload


class ModelStub:
    def __init__(self, directory, _cache=None):
        self.directory = Path(directory)
        self.closed = False
        self.started = False

    def snapshot(self):
        return {"status": "done", "items": [{
            "id": "environment", "name": "fixture.igs", "label": "fixture.igs",
            "status": "ready", "mesh_version": "test-version"}]}

    def start(self):
        self.started = True

    def close(self):
        self.closed = True


def config_for(count=1):
    return RunConfig.from_dict({"project_name": "端点集成测试", "pipes": [{
        "pipe_id": f"P{i + 1}", "pipe_spec": "metal_9",
        "start": [0, 50 * i, 0], "goal": [600, 50 * i, 0],
        "start_dir": [20, 50 * i, 0], "goal_dir": [620, 50 * i, 0],
        "required_clearance": 2, "engineering_parameters": {"metal_wall_thickness": 1.3, "metal_inner_diameter": 6.4},
    } for i in range(count)]})


@pytest.fixture
def workbench(tmp_path, monkeypatch):
    output = tmp_path / "ui"
    output.mkdir()
    model_dir = tmp_path / "models"
    model_dir.mkdir()
    (model_dir / "fixture.igs").write_text("test fixture signature", encoding="ascii")
    monkeypatch.setattr(app_module, "OUTPUT", output)
    monkeypatch.setattr(app_module, "ModelStore", ModelStub)
    app = Workbench.__new__(Workbench)
    app.prices = app_module.default_prices()
    app.config = None
    app.endpoint_draft = from_config(None)
    app.model_dir = model_dir
    app.models = ModelStub(model_dir)
    app.part_rules = {}
    app.selected_part = None
    app.environment_dirty = False
    app.environment_rules_path = output / "environment_parts.json"
    app.routes = []
    app.space_path = None
    app.models_by_pipe = {}
    app.stage = "configure"
    app.revision = 0
    app.saved = None
    app.result_project = None
    app.point_source = "参考点.CATPart"
    app.token = "test-token"
    app.lock = threading.RLock()
    app.job = {"status": "idle"}
    app.planning_process = None
    return app


def configure(app, count=1):
    app.config = config_for(count)
    app.endpoint_draft = from_config(app.config)


def worker_boundary(monkeypatch, app, *, invalid_routes=None):
    captured = {}

    def launch(command, **kwargs):
        config_path = Path(command[command.index("--config") + 1])
        captured["config_path"] = config_path
        captured["config"] = read_json(config_path)
        captured["command"] = command
        captured["options"] = kwargs
        directory = Path(command[command.index("--output-root") + 1]) / command[command.index("--run-id") + 1]
        routes = [{"pipe_id": pipe["pipe_id"], "segments": [
            {"type": "line", "start": pipe["start"], "end": pipe["goal"]}]
        } for pipe in captured["config"]["pipes"]]
        if invalid_routes == "missing":
            routes = routes[:-1]
        elif invalid_routes == "duplicate":
            routes.append(copy.deepcopy(routes[0]))
        elif invalid_routes == "extra":
            routes.append({**copy.deepcopy(routes[0]), "pipe_id": "unexpected-pipe"})
        write_json(directory / "routes_engineered.json", {"routes": routes})
        return SimpleNamespace(returncode=0, poll=lambda: 0)

    def refreshed(route, _pipe, _entry, _model=None):
        return {**route, "constraint_version": "v3", "geometry_report": {"valid": True},
                "protected_waypoint_geometry": {"valid": True}, "formal_valid": True, "exportable": True}

    monkeypatch.setattr(app_module.subprocess, "Popen", launch)
    monkeypatch.setattr(app_module, "refresh_route", refreshed)
    monkeypatch.setattr(app_module, "check_pairs", lambda routes, config: None)
    monkeypatch.setattr(app, "_load_collision_models", lambda config, space: {p.pipe_id: None for p in config.pipes})
    return captured


def test_incomplete_draft_saves_and_reopens_without_config_or_routes(workbench, tmp_path):
    configure(workbench)
    local = copy.deepcopy(workbench.endpoint_draft)
    local["pipes"][0]["goal_id"] = None
    local["pipes"][0]["goal_direction"] = None
    workbench.routes = [{"pipe_id": "P1", "old": True}]
    workbench.space_path = "old-space.json"
    result = workbench.do_save_draft({"draft": local, "directory": str(tmp_path / "草稿")})
    data = read_json(result["path"])
    assert data["project_kind"] == "endpoint_draft"
    assert data["endpoint_draft"]["pipes"][0]["goal_id"] is None
    assert "routes" not in data and "config" not in data
    assert workbench.routes == [] and workbench.space_path is None
    workbench.do_open_project({"path": result["path"]})
    assert workbench.stage == "configure" and workbench.config is None
    assert workbench.endpoint_draft["pipes"][0]["goal_direction"] is None
    assert workbench.result_project is None


def test_plain_v20_config_opens_in_configuration_mode(workbench, tmp_path):
    config = config_for(2)
    path = tmp_path / "v2.0_config.json"
    write_json(path, {**config.metadata, **config_payload(config)})
    workbench.do_open_project({"path": str(path)})
    assert workbench.stage == "configure"
    assert asdict(workbench.config) == asdict(config)
    assert [p["pipe_id"] for p in workbench.endpoint_draft["pipes"]] == ["P1", "P2"]
    assert len(workbench.endpoint_draft["candidates"]) == 4
    assert workbench.routes == []


def test_plain_v20_point_config_preserves_selected_environment_rules(workbench, tmp_path):
    configure(workbench)
    selected_rules = {"fixture.igs": {"role": "ignore", "boundary": "none",
                                      "clearance": 7.0, "solid": False, "soft_penalty": 1.0}}
    workbench.part_rules = copy.deepcopy(selected_rules)
    workbench.selected_part = "fixture.igs"
    path = tmp_path / "old_point_config.json"
    write_json(path, config_payload(config_for(2)))
    workbench.do_open_project({"path": str(path)})
    assert workbench.part_rules == selected_rules
    assert workbench.selected_part == "fixture.igs"
    assert read_json(workbench.environment_rules_path)["part_rules"] == selected_rules


def test_snapshot_exposes_templates_before_any_pipe_exists(workbench):
    state = workbench.snapshot()
    assert state["pipes"] == []
    assert state["endpoint_draft"]["pipes"] == []
    assert set(state["spec_parameter_templates"]) == set(COVERS)
    for rows in state["spec_parameter_templates"].values():
        assert any(row.get("actual_key") == "metal_outer_diameter" for row in rows)
    state["endpoint_draft"]["pipes"].append({"pipe_id": "client-only"})
    assert workbench.endpoint_draft["pipes"] == []


def test_reference_import_preserves_unsaved_assignments_and_merges_measured_candidates(workbench, monkeypatch):
    configure(workbench)
    local = copy.deepcopy(workbench.endpoint_draft)
    local["pipes"][0]["enabled"] = False
    local["pipes"][0]["goal_id"] = None
    source = {"path": "D:/参考.CATPart", "label": "参考.CATPart"}
    measured = {"source": source, "candidates": [{
        "id": "new-point", "name": "任意名称", "kind": "point", "point": [5, 6, 7],
        "document": source["path"], "tree_path": "Part/参考点/任意名称"}]}
    calls = []

    def read(path, scopes):
        calls.append((path, scopes))
        return copy.deepcopy(measured)

    monkeypatch.setattr("pipe_ui.catia_references.read_references", read)
    workbench.do_reference_import({"path": source["path"], "scope_ids": ["scope1"], "draft": local})
    draft = workbench.endpoint_draft
    assert calls == [(source["path"], ["scope1"])]
    assert draft["source"] == source and draft["scope_ids"] == ["scope1"]
    assert draft["pipes"][0]["goal_id"] is None
    assert draft["pipes"][0]["enabled"] is False
    assert any(point["id"] == "new-point" for point in draft["candidates"])
    assert workbench.point_source == "参考.CATPart"


def test_duplicate_assignment_rejects_update_without_invalidating_original_result(workbench):
    configure(workbench, 2)
    before = copy.deepcopy(workbench.endpoint_draft)
    local = copy.deepcopy(before)
    local["pipes"][1]["start_id"] = local["pipes"][0]["start_id"]
    old_routes = [{"pipe_id": "P1", "segments": ["existing"]}]
    workbench.routes = old_routes
    workbench.space_path = "original-space.json"
    with pytest.raises(ValueError, match="不能重复分配"):
        workbench.do_update_draft({"draft": local})
    assert workbench.endpoint_draft == before
    assert workbench.routes is old_routes
    assert workbench.space_path == "original-space.json"


def test_client_cannot_replace_measured_catalogue_or_clear_stale_markers(workbench):
    configure(workbench)
    workbench.endpoint_draft["source"] = {"path": "D:/real.CATPart", "label": "真实来源"}
    workbench.endpoint_draft["scope_ids"] = ["original-scope"]
    workbench.endpoint_draft["candidates"][0].update(legacy=False, stale=True)
    local = copy.deepcopy(workbench.endpoint_draft)
    local["source"] = {"path": "forged.CATPart", "label": "假来源"}
    local["scope_ids"] = ["forged"]
    local["candidates"][0].update(point=[999, 999, 999], stale=False)
    local["pipes"][0]["enabled"] = False
    workbench.do_update_draft({"draft": local})
    saved = workbench.endpoint_draft
    assert saved["source"]["label"] == "真实来源"
    assert saved["scope_ids"] == ["original-scope"]
    assert saved["candidates"][0]["stale"] is True
    assert saved["candidates"][0]["point"] == [0, 0, 0]
    assert saved["pipes"][0]["enabled"] is False


@pytest.mark.parametrize("selection", [subset for count in range(1, 5)
                                    for subset in combinations(range(4), count)])
def test_plan_worker_receives_exact_enabled_subset_and_saves_disabled_drafts(workbench, monkeypatch, selection):
    configure(workbench, 4)
    local = copy.deepcopy(workbench.endpoint_draft)
    for index, row in enumerate(local["pipes"]):
        row["enabled"] = index in selection
        if not row["enabled"]:
            row["goal_id"] = None
            row["goal_direction"] = None
    captured = worker_boundary(monkeypatch, workbench)
    specs = {f"P{i + 1}": "metal_12" for i in selection}
    parameters = {f"P{i + 1}": {"metal_bend_radius_minimum": 25, "required_clearance": 3,
                                "metal_inner_diameter": 9.4} for i in selection}
    workbench.do_plan({"draft": local, "specs": specs, "parameters": parameters})
    expected = [f"P{i + 1}" for i in selection]
    assert [p["pipe_id"] for p in captured["config"]["pipes"]] == expected
    assert [p.pipe_id for p in workbench.config.pipes] == expected
    assert workbench.stage == "edit"
    assert all(p["pipe_spec"] == "metal_12" for p in captured["config"]["pipes"])
    assert all(p["engineering_parameters"]["metal_bend_radius_minimum"] == 25 for p in captured["config"]["pipes"])
    assert all(p["required_clearance"] == 3 for p in captured["config"]["pipes"])
    assert all(p["pipe_segments"][0]["cover_spec"] == COVERS["metal_12"] for p in captured["config"]["pipes"])
    saved = read_json(Path(workbench.saved) / "ui_project.json")
    assert len(saved["endpoint_draft"]["pipes"]) == 4
    assert [p["pipe_id"] for p in saved["endpoint_draft"]["pipes"] if p["enabled"]] == expected
    for row in saved["endpoint_draft"]["pipes"]:
        if not row["enabled"]:
            assert row["goal_id"] is None
            assert row["config"]["engineering_parameters"]["metal_wall_thickness"] == 1.3
    workbench.do_open_project({"path": str(Path(workbench.saved) / "ui_project.json")})
    assert len(workbench.endpoint_draft["pipes"]) == 4
    assert [p.pipe_id for p in workbench.config.pipes] == expected


def test_v20_complete_project_restores_editable_legacy_draft(workbench, monkeypatch, tmp_path):
    configure(workbench)
    worker_boundary(monkeypatch, workbench)
    path = tmp_path / "v2.0_project.json"
    route = {"pipe_id": "P1", "segments": [{"type": "line", "start": [0, 0, 0], "end": [600, 0, 0]}]}
    write_json(path, {"config": config_payload(workbench.config), "model_dir": str(workbench.model_dir),
                      "routes": [route], "space_path": None})
    workbench.endpoint_draft = from_config(None)
    workbench.do_open_project({"path": str(path)})
    assert workbench.stage == "edit"
    assert len(workbench.endpoint_draft["pipes"]) == 1
    assert len(workbench.endpoint_draft["candidates"]) == 2
    assert all(c["legacy"] for c in workbench.endpoint_draft["candidates"])
    assert workbench.endpoint_draft["pipes"][0]["start_direction"]["mode"] == "legacy"


def test_changed_assignment_invalidates_old_in_memory_result_only(workbench):
    configure(workbench)
    workbench.routes = [{"pipe_id": "P1", "segments": ["existing"]}]
    workbench.space_path = "old-space.json"
    workbench.models_by_pipe = {"P1": object()}
    workbench.result_project = "saved-old/ui_project.json"
    local = copy.deepcopy(workbench.endpoint_draft)
    local["pipes"][0]["start_direction"] = {"mode": "axis", "vector": [0, 1, 0]}
    workbench.do_update_draft({"draft": local})
    assert workbench.routes == [] and workbench.space_path is None and workbench.models_by_pipe == {}
    assert workbench.result_project == "saved-old/ui_project.json"


def test_plan_preserves_project_metadata_in_worker_and_saved_config(workbench, monkeypatch):
    configure(workbench)
    captured = worker_boundary(monkeypatch, workbench)
    workbench.do_plan({})
    assert captured["config"]["project_name"] == "端点集成测试"
    assert workbench.config.metadata["project_name"] == "端点集成测试"
    saved = read_json(Path(workbench.saved) / "ui_project.json")
    assert saved["config"]["project_name"] == "端点集成测试"


@pytest.mark.parametrize("invalid_routes", ["missing", "duplicate", "extra"])
def test_worker_route_ids_must_exactly_match_selected_pipes(workbench, monkeypatch, invalid_routes):
    configure(workbench, 2)
    original_config = workbench.config
    original_draft = copy.deepcopy(workbench.endpoint_draft)
    worker_boundary(monkeypatch, workbench, invalid_routes=invalid_routes)
    with pytest.raises(ValueError, match="管路|路线"):
        workbench.do_plan({})
    assert workbench.stage == "configure"
    assert workbench.config is original_config
    assert workbench.endpoint_draft == original_draft
