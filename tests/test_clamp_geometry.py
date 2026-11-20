import numpy as np
import pytest

import main2
import main3
from clamp_geometry import clamp_segment_report
from main4 import create_catia_part, validate_catia_route_geometry
from multi_pipeline import _double_clamp_reports, _engineering_is_formally_valid
from pipe_config import RunConfig
from pipe_ui.editing import replan_route
from pipe_ui.engineering import ui_exportable, valid_after_edit, refresh_route
from pipe_ui.geometry import RouteCurve


def span(name, a, b):
    return {"id": name, "name": name, "entry": a, "exit": b}


def line(a, b):
    return {"type": "line", "start": a, "end": b}


def open_space():
    polygon = [[-600, -120], [1000, -120], [1000, 120], [-600, 120]]
    space = {"ranges": {"z": [-10., 10.]}}
    for axis, marks in (("x", range(0, 601, 60)), ("y", [-100., 0., 90.])):
        space[axis+"_sections"] = [{axis: v, "free_regions": [{"polygon": polygon}]} for v in marks]
    return space


def test_lattice_and_forming_with_tangent_arcs_and_real_material():
    clamps = [span("C1", [120., 55., 0.], [160., 55., 0.])]
    config = RunConfig.from_dict({"pipes": [{"pipe_id": "P", "pipe_spec": "metal_9", "start": [0, 0, 0], "goal": [600, 0, 0],
            "start_dir": [10, 0, 0], "goal_dir": [610, 0, 0], "clamp_segments": clamps,
            "pipe_segments": [{"core_spec": "metal_9", "cover_spec": "hose_8DE3",
                               "hose_length_mm": 130., "sleeve_length_mm": 30.}],
            "engineering_parameters": {"hose_slack_preferred": False}}]})
    pipe = config.pipes[0]
    space = open_space()
    guides = main2.plan_pipe_routes(space, pipe)
    guide = guides["routes"][1]
    assert guide["search"]["expanded_nodes"] > 0
    assert guide["clamp_segments"] == clamps
    model = main2.DualSectionModel(*(main2.section_polygons(space, axis) for axis in ("x", "y")))
    route = main3.engineer_pipe_route(guide, pipe, "#fff", model)
    checked = route["clamp_segment_report"]["segments"][0]
    assert checked["valid"]
    assert checked["exit_s"] - checked["entry_s"] == pytest.approx(40.)
    assert route["constraint_report"]["valid"] and route["geometry_report"]["valid"]
    assert route["ui_environment_checked"]
    assert any(c["kind"] == "hose" for c in route["component_segments"])
    metal = [s for c in route["component_segments"] if c["kind"] == "aluminum" for s in c["segments"]]
    assert any(s["type"] == "arc" and np.allclose(s["end"], clamps[0]["entry"]) for s in metal)
    assert any(s["type"] == "arc" and np.allclose(s["start"], clamps[0]["exit"]) for s in metal)
    point = RouteCurve(route["segments"]).at(84.)[0] + [0., 0., 3.]
    draft = {"points": [{"id": "edit", "station": 84., "point": point.tolist()},
                        {"id": "on_clamp", "station": checked["entry_s"]+20., "point": [140., 55., .05]}]}
    edited = replan_route(route, pipe, space, model, [route], config, draft, lambda: False, lambda _: None)
    assert edited["formal_valid"] and edited["clamp_segment_report"]["valid"]
    assert edited["editor_waypoint_report"]["valid"]
    assert [p["source"] for p in edited["ordered_waypoints"]] == ["editor", "clamp", "editor", "clamp"]


def test_direction_order_tolerance_and_material_with_split_lines(tmp_path):
    x = lambda value: [value, 0., 0.]
    segs = [line(x(0), x(10)), line(x(10), x(40))]
    clamps = [span("A", [5., .1, 0.], x(15)), span("B", x(22), x(30))]
    assert clamp_segment_report(segs, clamps)["valid"]
    assert not clamp_segment_report(segs, clamps[::-1])["valid"]
    assert not clamp_segment_report(segs, [span("A", x(15), x(5))])["valid"]
    assert not clamp_segment_report(segs, [span("A", [5., .101, 0.], x(15))])["valid"]
    cut = [line(x(0), x(10)), line(x(10), [12., 1., 0.]), line([12., 1., 0.], x(40))]
    assert not clamp_segment_report(cut, [span("A", x(5), x(40))])["valid"]
    materials = [{"kind": "aluminum", "start_s": 0., "end_s": 14.99},
                 {"kind": "sleeve", "start_s": 14.99, "end_s": 20.},
                 {"kind": "aluminum", "start_s": 20., "end_s": 40.}]
    assert not clamp_segment_report(segs, clamps, materials)["valid"]
    with pytest.raises(ValueError, match="卡扣"):
        create_catia_part({"segments": segs, "clamp_segments": clamps, "component_segments": materials,
                           "clamp_segment_report": {"valid": True}}, tmp_path/"invalid.CATPart", 4.5, False, False)


def test_automatic_hose_station_moves_away_from_middle_clamp():
    clamps = [span("middle", [280., 0., 0.], [320., 0., 0.])]
    guide = {"path": [[0., 0., 0.], [30., 0., 0.], clamps[0]["entry"], clamps[0]["exit"],
                      [570., 0., 0.], [600., 0., 0.]]}
    pipe = {"pipe_id": "P", "pipe_spec": "metal_9", "start": [0, 0, 0], "goal": [600, 0, 0],
            "start_dir": [10, 0, 0], "goal_dir": [610, 0, 0], "clamp_segments": clamps,
            "pipe_segments": [{"core_spec": "metal_9", "cover_spec": "hose_8DE3",
                               "hose_length_mm": 130., "sleeve_length_mm": 30.}],
            "engineering_parameters": {"hose_slack_preferred": False}}
    route = main3.engineer_pipe_route(guide, pipe, "#fff")
    assert route["clamp_segment_report"]["valid"]
    assert route["hose_layout"]["position_search"]["positions_tested"] > 1
    for component in route["component_segments"]:
        if component["kind"] != "aluminum":
            assert component["end_s"] <= 280.+1e-7 or component["start_s"] >= 320.-1e-7


@pytest.mark.parametrize("materials", [None, [], [{"kind": "aluminum", "start_s": 0., "end_s": 100.}]])
def test_missing_final_material_never_uses_bare_guide_or_cached_clamp_success(materials):
    points = [[0., 0., 0.], [100., 0., 0.]]
    segments = [line(*points)]
    clamp = span("C", [20., 0., 0.], [40., 0., 0.])
    passed = {"valid": True}
    route = {"pipe_id": "P", "constraint_version": "v3", "ui_environment_checked": True,
             "formal_valid": True, "exportable": True, "segments": segments, "clamp_segments": [clamp],
             "geometry_report": passed, "constraint_report": passed, "clamp_segment_report": passed,
             "protected_waypoint_geometry": passed, "guide_path": points, "engineered_path": points}
    if materials is not None:
        route["component_segments"] = materials
    assert clamp_segment_report(segments, [clamp])["valid"]
    assert not _engineering_is_formally_valid(route)
    assert not ui_exportable(route)
    assert not valid_after_edit(route, "P")
    with pytest.raises(ValueError, match="卡扣缺少最终材料"):
        validate_catia_route_geometry(route)
    config = RunConfig.from_dict({"pipes": [{"pipe_id": "P", "pipe_spec": "metal_9", "start": points[0],
        "goal": points[-1], "start_dir": [10, 0, 0], "goal_dir": [110, 0, 0], "clamp_segments": [clamp]}]})
    with pytest.raises(ValueError, match="卡扣缺少最终材料"):
        refresh_route(route, config.pipes[0], {})


def test_explicit_double_clamp_uses_measured_midpoints_and_each_straight_run():
    pipes, routes = [], {}
    for key, y in (("A", 0.), ("B", 25.)):
        start, end = [0., y, 0.], [100., y, 0.]
        clamp = span(key+"1", [30., y, 0.], [70., y, 0.])
        pipes.append({"pipe_id": key, "pipe_spec": "metal_9", "start": start, "goal": end,
                      "start_dir": [10, y, 0], "goal_dir": [110, y, 0], "clamp_segments": [clamp]})
        routes[key] = {"segments": [line(start, end)], "path": [start, end]}
    config = RunConfig.from_dict({"pipes": pipes, "double_clamps": [{
        "name": "pair", "pipe_a": "A", "clamp_a": "A1", "pipe_b": "B", "clamp_b": "B1"}]})
    by_id = {p.pipe_id: p for p in config.pipes}
    checked = _double_clamp_reports(config, by_id, routes)[0]
    assert checked["valid"]
    assert checked["midpoint_b"] == [50., 25., 0.]
    assert checked["minimum_clearance_mm"] == pytest.approx(16.)
    routes["B"]["segments"] = [line([100., 25., 0.], [0., 25., 0.])]
    assert not _double_clamp_reports(config, by_id, routes)[0]["valid"]
