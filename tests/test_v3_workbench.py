"""v3 workbench trust boundaries: old projects, atomic acceptance and costing."""
import copy
from dataclasses import replace
import threading
from types import SimpleNamespace

import pytest

from pipe_config import PipeInstance, RunConfig
from multi_pipeline import planning_space_cache_key
from pipe_ui import app as app_module
from pipe_ui.app import Workbench, read_json, write_json
from pipe_ui.costing import build_costs, default_prices, route_version
from pipe_ui.endpoint_drafts import from_config
from pipe_ui.engineering import config_payload, default_hose


def line(start=0., end=600.):
    return {"type": "line", "start": [start, 0., 0.], "end": [end, 0., 0.]}


@pytest.fixture
def bench(tmp_path, monkeypatch):
    pipe = PipeInstance.from_dict({"pipe_id": "P1", "pipe_spec": "metal_9",
        "start": [0, 0, 0], "goal": [600, 0, 0],
        "start_dir": [10, 0, 0], "goal_dir": [610, 0, 0],
        "pipe_segments": [default_hose("metal_9")]})
    app = Workbench.__new__(Workbench)
    app.config = RunConfig((pipe,))
    app.routes = [{"pipe_id": "P1", "constraint_version": "v3", "segments": [line()],
                   "formal_valid": True, "exportable": True}]
    app.stage = "edit"
    app.model_dir = tmp_path / "models"
    app.model_dir.mkdir()
    app.space_path = "space.json"
    app.models_by_pipe = {"P1": object()}
    app.models = SimpleNamespace(snapshot=lambda: {"items": []})
    app.prices = default_prices()
    app.endpoint_draft = from_config(app.config)
    app.environment_dirty = False
    app.part_rules = {}
    app.selected_part = None
    app.point_source = "original.CATPart"
    app.saved = "original-folder"
    app.result_project = "original-project.json"
    app.lock = threading.RLock()
    app.optimization_candidate = None
    app.cancel_optimization = threading.Event()
    app.job = {"status": "idle"}
    app.environment_rules_path = tmp_path / "environment.json"
    monkeypatch.setattr(app_module, "OUTPUT", tmp_path / "outputs")
    return app


def sign_space(bench):
    path = bench.model_dir.parent / "planning_space.json"
    bench.space_path = str(path)
    write_json(path, {"ranges": {"x": [-200, 800], "y": [-500, 500], "z": [-500, 500]}})
    write_json(path.with_name("planning_space.cache.json"), {"cache_key": planning_space_cache_key(
        bench.model_dir, bench.config.pipes, component_rules=bench._environment_rules())})


def test_legacy_open_does_not_reconstruct_or_modify_original(bench, tmp_path, monkeypatch):
    original = {"pipe_id": "P1", "segments": [line()], "exportable": True, "formal_valid": True}
    path = tmp_path / "legacy.json"
    write_json(path, {"config": config_payload(bench.config), "model_dir": str(bench.model_dir),
                      "space_path": "old-space.json", "routes": [original]})
    before = path.read_bytes()
    monkeypatch.setattr(app_module, "refresh_route", lambda *a: pytest.fail("viewing must not reconstruct"))
    monkeypatch.setattr(bench, "_load_collision_models", lambda *a: pytest.fail("viewing must not revalidate"))
    result = bench.do_open_project({"path": str(path)})
    assert "只读" in result["message"]
    assert bench.routes[0]["segments"] == original["segments"]
    assert bench._legacy_routes()
    assert not bench.routes[0]["exportable"]
    assert path.read_bytes() == before
    for operation in (bench.do_edit, bench.do_optimize, bench.do_accept_optimization, bench.do_export):
        with pytest.raises(ValueError, match="旧规则工程只读"):
            operation({})


def test_invalid_edit_rolls_back_after_pair_check(bench, monkeypatch):
    original = copy.deepcopy(bench.routes)
    monkeypatch.setattr(app_module, "edit_route", lambda route, *a: {**route, "segments": [line(0, 601)]})
    def reject_pair(routes, config):
        routes[0].update(formal_valid=False, exportable=False)
    monkeypatch.setattr(app_module, "check_pairs", reject_pair)
    monkeypatch.setattr(bench, "save_project", lambda *a: pytest.fail("failed candidate cannot be saved"))
    with pytest.raises(ValueError, match="完整硬约束"):
        bench.do_edit({"pipe_id": "P1", "edit": {"kind": "hose"}})
    assert bench.routes == original


def test_edit_save_failure_restores_live_route_and_saved_pointer(bench, monkeypatch):
    original = copy.deepcopy(bench.routes)
    monkeypatch.setattr(app_module, "edit_route", lambda route, *a: {**route, "segments": [line(0, 601)]})
    monkeypatch.setattr(app_module, "check_pairs", lambda *a: None)
    def fail_save(*args):
        bench.saved = "partial-folder"
        bench.result_project = "partial-project.json"
        raise OSError("disk full")
    monkeypatch.setattr(bench, "save_project", fail_save)
    with pytest.raises(OSError, match="disk full"):
        bench.do_edit({"pipe_id": "P1", "edit": {"kind": "hose"}})
    assert bench.routes == original
    assert bench.saved == "original-folder"
    assert bench.result_project == "original-project.json"


def test_optimization_accept_recomputes_candidate_and_preserves_it_on_failure(bench, monkeypatch):
    original = copy.deepcopy(bench.routes)
    sign_space(bench)
    candidate = {**copy.deepcopy(original[0]), "optimization_source_version": route_version(original[0]),
                 "optimization_space_key": list(bench._replan_space_key())}
    bench.optimization_candidate = candidate
    called = []
    def reject_actual_geometry(route, *args):
        called.append(True)
        route.update(formal_valid=False, exportable=False)
        return route
    monkeypatch.setattr(app_module, "refresh_route", reject_actual_geometry)
    monkeypatch.setattr(app_module, "check_pairs", lambda *a: None)
    with pytest.raises(ValueError, match="完整硬约束"):
        bench.do_accept_optimization({})
    assert called and bench.routes == original
    assert bench.optimization_candidate is candidate


def test_conversion_failure_preserves_legacy_geometry_and_configuration(bench, monkeypatch):
    bench.routes[0].pop("constraint_version")
    original = copy.deepcopy(bench.routes)
    config = bench.config
    monkeypatch.setattr(bench, "_load_collision_models", lambda *a: bench.models_by_pipe)
    monkeypatch.setattr(app_module, "refresh_route", lambda route, *a: {**route, "formal_valid": False, "exportable": False})
    monkeypatch.setattr(app_module, "check_pairs", lambda *a: None)
    with pytest.raises(ValueError, match="完整硬约束"):
        bench.do_convert_v3({})
    assert bench.routes == original and bench.config is config
    assert bench.saved == "original-folder"


def test_successful_explicit_conversion_is_saved_as_new_v3_project(bench, monkeypatch):
    bench.routes[0].pop("constraint_version")
    monkeypatch.setattr(bench, "_load_collision_models", lambda *a: bench.models_by_pipe)
    monkeypatch.setattr(app_module, "refresh_route", lambda route, *a: {**route, "constraint_version": "v3", "formal_valid": True, "exportable": True})
    monkeypatch.setattr(app_module, "check_pairs", lambda *a: None)
    bench.do_convert_v3({})
    assert not bench._legacy_routes()
    project = read_json(bench.result_project)
    assert project["schema_version"] == "3.0" and project["constraint_version"] == "v3"
    assert "converted_v3_" in bench.result_project


def test_costs_use_hose_dimensions_for_sleeves_without_charging_hose_bends(bench):
    pipe = replace(bench.config.pipes[0], engineering_parameters={"hose_outer_diameter": 16.,
        "hose_inner_diameter": 10., "hose_wall_thickness": 3., "hose_bend_radius_minimum": 999.})
    route = {**bench.routes[0], "total_bend_count": 1, "hose_bend_count": 1,
        "component_segments": [{"kind": kind, "spec_id": "hose_8DE3", "outer_radius": 8.,
          "segments": [line(i*100, (i+1)*100)]} for i, kind in enumerate(("sleeve", "hose", "sleeve"))]}
    costs = build_costs([route], RunConfig((pipe,)), default_prices())
    for item in costs["materials"]:
        assert (item["outer_diameter"], item["inner_diameter"], item["wall_thickness"]) == (16., 10., 3.)
    assert costs["materials"][0]["material"] is None
    assert costs["materials"][1]["minimum_bend_radius"] == 48.
    assert "严格大于" in costs["materials"][1]["radius_rule"]
    assert next(item for item in costs["details"] if item["key"] == "bend")["quantity"] == 0


def test_legacy_cost_report_does_not_claim_v3_radius_validation(bench):
    route = {"pipe_id": "P1", "segments": [line()], "component_segments": [
        {"kind": "hose", "spec_id": "hose_8DE3", "outer_radius": 7.5, "segments": [line()]}]}
    material = build_costs([route], bench.config, default_prices())["materials"][0]
    assert material["minimum_bend_radius"] is None
    assert material["radius_rule"] == "旧规则，未做 v3 复核"


def test_replan_draft_acceptance_cache_invalidation_and_reopen(bench):
    from test_pipe_ui import straight_pipe, open_model
    from main2 import DualSectionModel
    from shapely.geometry import box
    model = DualSectionModel(
        [{"axis": "x", "value": float(x), "polys": [box(-500, -500, 500, 500)], "raw": {}}
         for x in range(-200, 801, 20)],
        [{"axis": "y", "value": float(y), "polys": [box(-200, -500, 800, 500)], "raw": {}}
         for y in range(-500, 501, 20)],
    )
    pipe, route = straight_pipe(model=model)
    bench.config = RunConfig((pipe,))
    bench.routes = [route]
    bench.endpoint_draft = from_config(bench.config)
    bench.models_by_pipe = {pipe.pipe_id: model}
    sign_space(bench)
    original = copy.deepcopy(bench.routes)
    draft = {"kind": "batch", "points": [
        {"id": "draft", "station": 150., "point": [150.,55.,0.]},
    ]}
    action = {"pipe_id": pipe.pipe_id, "edit": draft}
    bench.cancel_optimization.set()
    with pytest.raises(ValueError, match="取消"):
        bench.do_optimize(action)
    bench.cancel_optimization.clear()
    assert bench.routes == original and bench.optimization_candidate is None

    bench._replan_space = (tuple(bench._replan_space_key()[1:]), {"ranges": {"z": [-500, 500]}})
    bench.do_optimize(action)
    assert bench.routes == original
    candidate = bench.optimization_candidate
    assert candidate["formal_valid"] and candidate["exportable"]
    assert candidate["optimization_report"]["environment_cache_reused"]
    assert candidate["editor_waypoint_report"]["tolerance_mm"] == .1
    assert candidate["optimization_source_version"] == route_version(original[0])
    with pytest.raises(ValueError, match="草稿已改变"):
        bench.do_accept_optimization({"edit": {**draft, "points": []}})

    replacement = bench.model_dir / "replaced.stl"
    replacement.write_text("environment was modified", encoding="utf-8")
    with pytest.raises(ValueError, match="变更"):
        bench.do_accept_optimization({"edit": draft})
    replacement.unlink()
    assert bench.routes == original

    bench.do_accept_optimization({"edit": draft})
    assert bench.routes != original and bench.routes[0]["formal_valid"]
    assert bench.optimization_candidate is None
    saved = read_json(bench.result_project)["routes"][0]
    assert [p["id"] for p in saved["editor_waypoints"]] == ["draft"]
    from pipe_ui.editing import waypoint_report
    assert waypoint_report(saved)["valid"]
    assert saved["editor_waypoint_report"]["points"][0]["distance_mm"] <= .1
    bench._load_collision_models = lambda *args: {pipe.pipe_id: model}
    bench.do_open_project({"path": bench.result_project})
    assert bench.routes[0]["formal_valid"] and waypoint_report(bench.routes[0])["valid"]
