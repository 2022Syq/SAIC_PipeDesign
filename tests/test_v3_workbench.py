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


@pytest.mark.parametrize("source", ["config", "route", "components"])
def test_workbench_never_saves_or_exports_a_truncated_multi_hose_route(bench, tmp_path, source):
    project = {"config": config_payload(bench.config), "model_dir": str(bench.model_dir),
               "routes": copy.deepcopy(bench.routes)}
    route = project["routes"][0]
    if source == "components":
        route["component_segments"] = [{"kind": "hose"}, {"kind": "hose"}]
    else:
        target = project["config"]["pipes"][0] if source == "config" else route
        target["pipe_segments"] = [default_hose("metal_9"), default_hose("metal_9")]
    path = tmp_path / "multi.json"
    write_json(path, project)
    original = path.read_bytes()
    current_routes = bench.routes
    with pytest.raises(ValueError, match="P1.*多段胶管"):
        bench.do_open_project({"path": str(path)})
    assert bench.routes is current_routes and original == path.read_bytes()
    bench.config = RunConfig.from_dict(project["config"])
    bench.routes = [route]
    with pytest.raises(ValueError, match="P1.*多段胶管"):
        bench.do_export({})
    assert not (app_module.OUTPUT / "exports").exists()


def test_curved_hose_reopens_with_two_separate_straight_sleeves_and_original_plane(bench, tmp_path, monkeypatch):
    from test_pipe_ui import curved_hose_pipe, open_model
    model = open_model()
    pipe, route = curved_hose_pipe(model)
    bench.config, bench.routes = RunConfig((pipe,)), [route]
    bench.endpoint_draft = from_config(bench.config)
    bench.save_project(tmp_path / "curved")
    monkeypatch.setattr(bench, "_load_collision_models", lambda *args: {pipe.pipe_id: model})
    bench.do_open_project({"path": bench.result_project})
    reopened = bench.routes[0]
    before = next(c for c in route["component_segments"] if c["kind"] == "hose")
    after = next(c for c in reopened["component_segments"] if c["kind"] == "hose")
    sleeves = [c for c in reopened["component_segments"] if c["kind"] == "sleeve"]
    assert reopened["formal_valid"] and reopened["exportable"]
    assert len(sleeves) == 2 and all([s["type"] for s in c["segments"]] == ["line"] for c in sleeves)
    assert not after["spline_report"]["is_straight"] and after["spline_report"]["assembly_plane_error_mm"] < 1e-6
    assert before["segments"][0]["control_points"] == after["segments"][0]["control_points"]
    assert before["segments"][0]["reference_segments"] == after["segments"][0]["reference_segments"]


@pytest.mark.parametrize("with_neighbour", [False, True])
def test_edit_replan_retries_only_after_ordinary_guides_and_keeps_all_fixed_inputs(monkeypatch, with_neighbour):
    import main2
    import main3
    from pipe_ui.editing import replan_route
    from test_pipe_ui import straight_pipe, open_model
    model = open_model()
    pipe, route = straight_pipe(guardian=True, model=model)
    other, other_route = straight_pipe("B", y=100., model=model)
    routes = [route, other_route] if with_neighbour else [route]
    config = RunConfig((pipe, other) if with_neighbour else (pipe,))
    guide_calls, engineering_calls = [], []
    def guide(profile, *args, **kwargs):
        number = len(guide_calls) + 1
        guide_calls.append(number)
        assert kwargs["hard_waypoints"] == [pipe.required_hangers[0].point]
        assert kwargs["route_waypoints"] == [[150., 0., 0.], [300., 0., 0.]]
        return {"path": [[0, 0, 0], [number, 0, 0], [600, 0, 0]], "search": {"expanded_nodes": number}}
    def engineer(source, planning_pipe, color, *, collision_model, recover_sleeves, replan, reserved_hose_routes=()):
        assert planning_pipe.start == pipe.start and planning_pipe.goal_dir == pipe.goal_dir
        assert planning_pipe.required_hangers == pipe.required_hangers
        assert (collision_model is model) == (not with_neighbour)
        if recover_sleeves and with_neighbour:
            assert len(reserved_hose_routes) == 1
            assert reserved_hose_routes[0][0] is other and reserved_hose_routes[0][1] is other_route
        else:
            assert not reserved_hose_routes
        assert [r["source"] for r in replan["ordered_waypoints"]] == ["editor", "hanger"]
        assert replan["replan_hose_ratio"] == pytest.approx(.75) and not replan["cancelled"]()
        engineering_calls.append(recover_sleeves)
        if not recover_sleeves:
            raise main3.SleeveLayoutSearchError("铝套所在区间不是直线")
        return copy.deepcopy(route)
    monkeypatch.setattr(main2, "build_joint_route", guide)
    monkeypatch.setattr(main3, "engineer_pipe_route", engineer)
    draft = {"points": [{"id": "E", "station": 150., "point": [150., 0., 0.]}]}
    candidate = replan_route(route, pipe, {}, model, routes, config, draft, lambda: False, lambda _: None)
    assert len(guide_calls) == 7
    assert engineering_calls == [False] * 7 + [True]
    assert candidate["formal_valid"] and candidate["exportable"]
    assert candidate["editor_waypoint_report"]["valid"]
    assert candidate["protected_waypoint_geometry"]["valid"]


@pytest.mark.parametrize("placement", [{"position_s_mm": 411.37}, {"position_ratio": .63}])
def test_fixed_hose_request_survives_reopen_and_replan(bench, tmp_path, monkeypatch, placement):
    from pipe_ui.editing import replan_route
    from test_pipe_ui import straight_pipe
    model = replan_test_model()
    pipe, route = straight_pipe(model=model)
    entry = {**pipe.pipe_segments[0], **placement}
    pipe = replace(pipe, pipe_segments=(entry,))
    bench.config, bench.routes = RunConfig((pipe,)), [route]
    bench.endpoint_draft = from_config(bench.config)
    bench.save_project(tmp_path / "fixed")
    monkeypatch.setattr(bench, "_load_collision_models", lambda *args: {pipe.pipe_id: model})
    bench.do_open_project({"path": bench.result_project})
    point = {"id": "E", "station": 100., "point": [100., 0., 0.]}
    candidate = replan_route(bench.routes[0], bench.config.pipes[0], {"ranges": {"z": [-500, 500]}},
                             model, bench.routes, bench.config, {"points": [point]}, lambda: False, lambda _: None)
    expected = placement.get("position_s_mm", .63*candidate["engineered_length"])
    assert candidate["hose_layout"]["position_s_mm"] == pytest.approx(expected)
    assert candidate["formal_valid"] and candidate["exportable"]


def test_invalid_edit_rolls_back_after_pair_check(bench, monkeypatch):
    original = copy.deepcopy(bench.routes)
    monkeypatch.setattr(app_module, "edit_route", lambda route, *a: {**route, "segments": [line(0, 601)]})
    def reject_pair(routes, config):
        routes[0].update(formal_valid=False, exportable=False)
    monkeypatch.setattr(app_module, "check_pairs", reject_pair)
    monkeypatch.setattr(bench, "save_project", lambda *a: pytest.fail("failed candidate cannot be saved"))
    with pytest.raises(ValueError, match="完整硬约束"):
        bench.do_edit({"pipe_id": "P1", "edit": {"kind": "batch", "points": []}})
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
        bench.do_edit({"pipe_id": "P1", "edit": {"kind": "batch", "points": []}})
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


def replan_test_model():
    from main2 import DualSectionModel
    from shapely.geometry import box
    return DualSectionModel(
        [{"axis": "x", "value": float(x), "polys": [box(-500, -500, 500, 500)], "raw": {}}
         for x in range(-200, 801, 20)],
        [{"axis": "y", "value": float(y), "polys": [box(-200, -500, 800, 500)], "raw": {}}
         for y in range(-500, 501, 20)],
    )


def test_strict_length_legacy_open_preserves_geometry_and_blocks_export(bench, tmp_path, monkeypatch):
    import hose_spline
    from test_pipe_ui import straight_pipe
    from pipe_ui.engineering import hose_entry, refresh_route
    model = replan_test_model()
    pipe, route = straight_pipe(model=model)
    entry = {**hose_entry(route, pipe), "hose_length_mm": 100.}
    strict = hose_spline.hose_length_report
    # Construct a historical project under its inclusive length rule.
    with monkeypatch.context() as old:
        old.setattr(hose_spline, "hose_length_report", lambda *a, **kw: {**strict(*a, **kw), "valid": True})
        route = refresh_route({"pipe_id": pipe.pipe_id, "segments": [line()]}, pipe, entry, model)
    bench.routes, bench.config = [route], RunConfig((pipe,))
    bench.endpoint_draft = from_config(bench.config)
    bench.save_project(tmp_path / "old100")
    original = copy.deepcopy(route["segments"])
    path = tmp_path / "old100" / "ui_project.json"
    original_file = path.read_bytes()
    monkeypatch.setattr(bench, "_load_collision_models", lambda *args: {pipe.pipe_id: model})
    bench.do_open_project({"path": str(path)})
    viewed = bench.routes[0]
    assert viewed["segments"] == original and path.read_bytes() == original_file
    assert viewed["legacy_hose_length_mm"] == pytest.approx(100.)
    assert not viewed["exportable"] and not viewed["formal_valid"]
    with pytest.raises(ValueError, match="不能生成 CATPart"):
        bench.do_export({})


def test_hose_targets_cannot_be_satisfied_by_metal_and_keep_endpoint_identity():
    from pipe_ui.editing import waypoint_report
    from test_pipe_ui import straight_pipe
    pipe, route = straight_pipe(model=replan_test_model())
    hose = next(c for c in route["component_segments"] if c["kind"] == "hose")
    a, b = hose["segments"][0]["start"], hose["segments"][-1]["end"]
    def check(target, role):
        row = {"id": "H", "point": target, "source": "editor", "hose_role": role}
        return waypoint_report({**route, "ordered_waypoints": [row]})
    assert check(a, "start")["valid"] and check(b, "end")["valid"]
    assert not check(b, "start")["valid"]
    wrong_material = check([100., 0., 0.], "body")
    assert wrong_material["points"][0]["distance_mm"] < .1
    assert not wrong_material["valid"]


def test_local_hose_xyz_replan_retains_two_distinct_hard_targets():
    import numpy as np
    import hose_spline
    from pipe_ui.editing import replan_hose, hose_material_report
    from test_pipe_ui import curved_hose_pipe
    model = replan_test_model()
    pipe, route = curved_hose_pipe(model)
    pipe = replace(pipe, engineering_parameters={"hose_slack_preferred": False})
    hose = next(c for c in route["component_segments"] if c["kind"] == "hose")
    old = hose["segments"][0]
    tangents = [hose_spline.derivatives(old, x)[0] for x in (0., 1.)]
    tensions = [k*1.1 for k in old["catia_tensions"]]
    moved = hose_spline.catia_quintic(old["start"], old["end"],
        *(v/np.linalg.norm(v) for v in tangents), tensions)
    points = [{"id": f"H{i}", "station": hose["start_s"]+hose_spline.arc_length(old, 0., u),
               "point": hose_spline.evaluate(moved, u).tolist(), "hose_role": "body"}
              for i, u in enumerate((.3, .65))]
    assert not hose_material_report(route, points)["valid"]
    original = copy.deepcopy(route)
    candidate = replan_hose(route, pipe, {}, model, [route], RunConfig((pipe,)),
        {"kind": "hose", "points": points}, lambda: False, lambda _: None)
    assert [p["id"] for p in candidate["editor_waypoints"]] == ["H0", "H1"]
    assert hose_material_report(candidate, points)["valid"] and candidate["exportable"]
    assert route == original


@pytest.mark.parametrize("preference", [None, False, True])
def test_dragged_sleeves_lengthen_the_hose_without_turning_metal_back(preference):
    import numpy as np
    from pipe_ui.editing import hose_material_report, measured_hose, replan_hose
    from pipe_ui.geometry import RouteCurve
    from test_pipe_ui import straight_pipe

    model = replan_test_model()
    pipe, route = straight_pipe(model=model)
    if preference is not None:
        pipe = replace(pipe, engineering_parameters={"hose_slack_preferred": preference})
    original = copy.deepcopy(route)
    old = next(c for c in route["component_segments"] if c["kind"] == "hose")
    start, end = [245., 75., 12.], [444., 90., 0.]
    # A user can drag the end first. Saved stations still define material order.
    points = [{"id": role, "station": old[role + "_s"], "point": xyz, "hose_role": role}
              for role, xyz in (("end", end), ("start", start))]
    candidate = replan_hose(route, pipe, {}, model, [route], RunConfig((pipe,)),
        {"kind": "hose", "points": points}, lambda: False, lambda _: None)
    report = candidate["optimization_report"]
    assert report["slack_preferred"] is bool(preference)
    assert hose_material_report(candidate, candidate["editor_waypoints"])["max_error_mm"] <= .1
    assert [p["id"] for p in candidate["editor_waypoints"]] == ["start", "end"]
    measured = measured_hose(candidate)
    assert measured["chord_mm"] == pytest.approx(np.linalg.norm(np.subtract(end, start)))
    assert measured["length_mm"] > old["length_mm"]
    if preference:
        assert measured["slack_mm"] >= 35.
    else:
        assert measured["slack_mm"] == pytest.approx(0., abs=1e-7)
    for c in candidate["component_segments"]:
        if c["kind"] == "aluminum":
            metal = RouteCurve(c["segments"])
            chord = metal.pieces[-1].end - metal.pieces[0].start
            assert all(piece.at(s)[1] @ chord >= 0 for piece in metal.pieces for s in (0., piece.length))
    assert candidate["formal_valid"] and candidate["exportable"]
    assert route == original


def test_full_route_fallback_keeps_the_hose_interface_target():
    from pipe_ui.editing import replan_route, hose_material_report
    from test_pipe_ui import straight_pipe
    model = replan_test_model()
    pipe, route = straight_pipe(model=model)
    pipe = replace(pipe, engineering_parameters={"hose_slack_preferred": False})
    hose = next(c for c in route["component_segments"] if c["kind"] == "hose")
    p = {"id": "start", "hose_role": "start", "station": hose["start_s"],
         "point": [hose["start_s"]-8., 0., 0.]}
    candidate = replan_route(route, pipe, {"ranges": {"z": [-500, 500]}}, model,
        [route], RunConfig((pipe,)), {"kind": "hose", "points": [p]}, lambda: False, lambda _: None)
    assert candidate["optimization_report"]["method"] == "ordered_whole_route_replan"
    assert candidate["formal_valid"] and hose_material_report(candidate, [p])["valid"]


@pytest.mark.parametrize("whole_route", [False, True])
def test_slide_can_lengthen_a_hose_to_put_both_sleeves_outside_an_obstacle_zone(monkeypatch, whole_route):
    from pipe_ui.editing import measured_hose, replan_hose, replan_route
    from test_pipe_ui import straight_pipe

    model = replan_test_model()
    pipe, route = straight_pipe(model=model)
    source = copy.deepcopy(route)
    # The body can pass through the middle of this interval; both sleeve axes
    # must lie outside it. The previous 101 mm span cannot reach both supports.
    monkeypatch.setattr("main3._sleeve_axis_distance", lambda p, *a, **k:
                        (35. if abs(p[0]-300.) < 68. else 80., "obstacle"))
    draft = {"kind": "hose", "center": 300., "length": 101., "handle": "center"}
    search = replan_route if whole_route else replan_hose
    result = search(route, pipe, {}, model, [route], RunConfig((pipe,)), draft, lambda: False, lambda _: None)
    assert route == source and result["formal_valid"]
    assert result["optimization_report"]["waypoint_max_error_mm"] <= .1
    assert measured_hose(result)["length_mm"] > 136.
    assert result["requested_hose_layout"]["hose_length_mm"] == pytest.approx(measured_hose(result)["length_mm"])
    if whole_route:
        assert 0 < result["optimization_report"]["after_hose_ratio"] < 1


def test_whole_route_edit_compares_quick_guides_before_returning_a_verified_candidate(monkeypatch):
    import math
    import main2
    import main3
    from pipe_ui.editing import replan_route
    from pipe_ui.engineering import refresh_route
    from test_pipe_ui import curved_hose_pipe, open_model

    model = open_model()
    pipe, original = curved_hose_pipe(model)
    # Both routes turn through the same right angle with tangential sleeves.
    # The second one takes a broader inside corner while still hitting the waypoint.
    radius = 120.
    segments = [
        {"type": "line", "start": [0, 0, 0], "end": [180, 0, 0]},
        {"type": "arc", "start": [180, 0, 0], "end": [300, 120, 0], "center": [180, 120, 0],
         "radius": radius, "angle_deg": 90.},
        {"type": "line", "start": [300, 120, 0], "end": [300, 300, 0]},
    ]
    entry = {**pipe.pipe_segments[0], "position_s_mm": 180.+math.pi*radius/4, "hose_length_mm": math.pi*radius/2}
    shorter = refresh_route({"pipe_id": pipe.pipe_id, "segments": segments}, pipe, entry, model)
    assert shorter["formal_valid"] and shorter["engineered_length"] < original["engineered_length"]
    calls = []
    def plan(*args, **kwargs):
        calls.append(1)
        return {"name": str(len(calls)), "path": [[0, 0, 0], [len(calls), 0, 0], [300, 300, 0]],
                "search": {"expanded_nodes": 0}}
    monkeypatch.setattr(main2, "build_joint_route", plan)
    monkeypatch.setattr(main3, "engineer_pipe_route", lambda guide, *a, **kw:
                        copy.deepcopy(shorter if guide["name"] == "2" else original))
    draft = {"points": [{"id": "W", "station": 50., "point": [50., 0., 0.]}]}
    chosen = replan_route(original, pipe, {}, model, [original], RunConfig((pipe,)), draft,
                          lambda: False, lambda _: None)
    assert len(calls) == 3
    assert chosen["engineered_length"] == pytest.approx(shorter["engineered_length"])
    assert chosen["editor_waypoint_report"]["valid"] and chosen["formal_valid"]


@pytest.mark.parametrize("handle,target", [("center", 438.), ("start", 383.), ("end", 493.)])
def test_hose_apply_previews_then_accepts_local_candidate(bench, tmp_path, monkeypatch, handle, target):
    from test_pipe_ui import straight_pipe
    from pipe_ui.editing import measured_hose
    model = replan_test_model()
    pipe, route = straight_pipe(model=model)
    pipe = replace(pipe, engineering_parameters={"hose_slack_preferred": False})
    bench.config, bench.routes = RunConfig((pipe,)), [route]
    bench.endpoint_draft = from_config(bench.config)
    bench.models_by_pipe = {pipe.pipe_id: model}
    sign_space(bench)
    before = copy.deepcopy(route)
    draft = {"kind": "hose", "handle": handle, "center": 438., "length": 110.}
    bench.do_edit({"pipe_id": pipe.pipe_id, "edit": draft})
    candidate = bench.optimization_candidate
    assert bench.routes[0] == before and candidate["optimization_report"]["method"] == "local_hose_replan"
    assert measured_hose(candidate)["length_mm"] > 100.
    from pipe_ui.geometry import RouteCurve
    new_hose = next(c for c in candidate["component_segments"] if c["kind"] == "hose")
    new_curve = RouteCurve(new_hose["segments"])
    fraction = {"start": 0., "center": .5, "end": 1.}[handle]
    assert new_curve.at(fraction*new_curve.length)[0].tolist() == pytest.approx([target, 0., 0.], abs=.1)
    with pytest.raises(ValueError, match="草稿已改变"):
        bench.do_accept_optimization({"edit": {**draft, "center": 430.}})
    assert bench.routes[0] == before
    bench.do_accept_optimization({"edit": draft})
    assert bench.optimization_candidate is None
    assert bench.routes[0]["formal_valid"] and bench.routes[0]["exportable"]
    assert "optimization_hose_targets" not in bench.routes[0]
    accepted = copy.deepcopy(bench.routes[0]["segments"])
    monkeypatch.setattr(bench, "_load_collision_models", lambda *args: {pipe.pipe_id: model})
    bench.do_open_project({"path": bench.result_project})
    assert bench.routes[0]["segments"] == accepted


def test_replan_draft_acceptance_cache_invalidation_and_reopen(bench):
    from test_pipe_ui import straight_pipe
    model = replan_test_model()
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
