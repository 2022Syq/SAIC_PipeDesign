import math

import numpy as np
import pytest

import main3
from main4 import validate_catia_route_geometry
from pipe_ui.geometry import RouteCurve


def make_pipe(points, entry, **overrides):
    path = np.asarray(points, float)
    pipe = {"pipe_id": "CUSTOM", "pipe_spec": "metal_9", "outer_radius": 4.5,
            "start": path[0], "goal": path[-1],
            "start_dir": path[0]+main3.norm(path[1]-path[0])*10.,
            "goal_dir": path[-1]+main3.norm(path[-1]-path[-2])*10.,
            "pipe_segments": [{"core_spec": "metal_9", "cover_spec": "hose_8DE3",
                               "sleeve_length_mm": 30., **entry}],
            "engineering_parameters": {"hose_slack_preferred": False, **overrides}}
    guide = {"name": "angled", "path": path.tolist(), "search": {"endpoint_tangency": {
             "applied": True, "start": {"curve_point_count": 2}, "goal": {"curve_point_count": 2}}}}
    return pipe, guide


@pytest.mark.parametrize("angle,length,outer,side", [(90., 100., 15., 132.), (105., 140., 18., 180.),
                                                    (65., 118., 17., 150.)])
def test_rotated_hose_bends_independently_of_metal_angle_cap(angle, length, outer, side):
    # Intrinsic coordinates in an oblique plane, translated away from the origin.
    x = main3.norm(np.array([1., -2., 3.]))
    y = main3.norm(np.cross(x, [0., 1., 1.]))
    corner = np.array([185., -73., 28.])
    turn = math.radians(angle)
    direction = math.cos(turn)*x+math.sin(turn)*y
    pipe, guide = make_pipe([corner-side*x, corner, corner+side*direction],
                            {"hose_length_mm": length, "position_ratio": .5},
                            hose_outer_diameter=outer, hose_inner_diameter=outer-6.,
                            hose_wall_thickness=3., bend_angle_maximum=55.)
    route = main3.engineer_pipe_route(guide, pipe, "#fff", recover_sleeves=True)
    assert route["constraint_report"]["valid"] and route["geometry_report"]["valid"]
    assert route["metal_bend_count"] == 0 and route["hose_bend_count"] == 1
    a, hose, b = route["component_segments"][1:4]
    for sleeve, expected in ((a, x), (b, direction)):
        assert sleeve["kind"] == "sleeve" and len(sleeve["segments"]) == 1
        axis = sleeve["segments"][0]
        assert axis["type"] == "line"
        np.testing.assert_allclose(np.subtract(axis["end"], axis["start"]), 30.*expected, atol=1e-7)
    report = hose["spline_report"]
    assert report["assembly_plane_error_mm"] < 1e-6
    assert report["minimum_radius_lower_bound_mm"] > 3.*outer
    assert route["hose_layout"]["position_ratio"] == pytest.approx(.5)
    validate_catia_route_geometry(route)


def test_material_reference_replaces_only_its_turn_and_preserves_metal_tool_radius():
    path = [[-230., -120., 0.], [-230., 0., 0.], [0., 0., 0.], [0., 230., 0.], [120., 230., 0.]]
    pipe, guide = make_pipe(path, {"hose_length_mm": 110., "position_ratio": .5})
    route = main3.engineer_route(guide, "#fff", {**main3.make_engineering_params(pipe), "hose_bend_search": True})
    assert route["geometry_report"]["valid"] and route["constraint_report"]["valid"]
    assert (route["metal_bend_count"], route["hose_bend_count"]) == (2, 1)
    metal_radii = [s["radius"] for c in route["component_segments"] if c["kind"] == "aluminum"
                  for s in c["segments"] if s["type"] == "arc"]
    assert max(metal_radii) == pytest.approx(min(metal_radii))
    hose = next(c for c in route["component_segments"] if c["kind"] == "hose")
    assert hose["spline_report"]["minimum_radius_lower_bound_mm"] > max(metal_radii)
    assert RouteCurve(hose["segments"]).length >= 100.
    validate_catia_route_geometry(route)


def test_one_flexible_body_takes_both_turns_between_offset_parallel_sleeves():
    angle = math.radians(18.)
    offset = 50.*np.array([math.cos(angle), math.sin(angle), 0.])
    pipe, guide = make_pipe([[-119., 0., 0.], [0., 0., 0.], offset, offset+[119., 0., 0.]],
                            {"hose_length_mm": 105., "position_ratio": .5}, bend_angle_maximum=10.)
    route = main3.engineer_pipe_route(guide, pipe, "#fff", recover_sleeves=True)
    assert (route["metal_bend_count"], route["hose_bend_count"]) == (0, 1)
    a, hose, b = route["component_segments"][1:4]
    for sleeve in (a, b):
        axis, = sleeve["segments"]
        assert axis["type"] == "line"
        np.testing.assert_allclose(np.subtract(axis["end"], axis["start"]), [30., 0., 0.], atol=1e-7)
    assert b["segments"][0]["start"][1] - a["segments"][0]["end"][1] == pytest.approx(offset[1])
    assert hose["spline_report"]["minimum_radius_lower_bound_mm"] > 45.
    assert hose["spline_report"]["assembly_plane_error_mm"] < 1e-6
    validate_catia_route_geometry(route)


def test_clamp_guide_follows_only_its_named_companion_and_required_points():
    from types import SimpleNamespace
    points = [[0, 0, 0], [30, 0, 0], [70, 20, 5], [120, 22, 5], [170, 22, 5]]
    other = SimpleNamespace(pipe_id="A", required_hangers=[SimpleNamespace(name="G1", point=points[2])])
    own_guard = [70., 55., 12.]
    pipe = SimpleNamespace(start=[0., 31., 0.], start_dir=[10., 31., 0.], goal=[170., 42., 7.],
                           goal_dir=[180., 42., 7.], required_hangers=[SimpleNamespace(name="G2", point=own_guard)],
                           double_clamp_constraints=[dict(other_pipe_id="A", guardian_name="G2", other_guardian_name="G1")])
    reserved = [(other, {"control_path": points})]
    path, details = next(main3._clamp_companion_controls(pipe, reserved))
    assert path[0] == pipe.start and path[-1] == pipe.goal and path[2] == own_guard
    assert np.asarray(path)[1, 1] == pipe.start[1] and np.asarray(path)[-2, 1] == pipe.goal[1]
    assert details["companion_pipe_id"] == "A" and points[2] == [70, 20, 5]
    pipe.required_hangers.append(SimpleNamespace(name="G3", point=[100., 100., 100.]))
    assert not list(main3._clamp_companion_controls(pipe, reserved))


def test_single_hose_can_cover_three_coplanar_guide_corners():
    # Three 30 degree guide corners describe one 90 degree flexible bend.
    # None could be retained in metal under this job's 15 degree bend cap.
    radius = 70.
    inner_leg = 2*radius*math.tan(math.radians(15.))
    points = [np.zeros(3), np.array([140., 0., 0.])]
    for degrees, length in ((30., inner_leg), (60., inner_leg), (90., 140.)):
        angle = math.radians(degrees)
        points.append(points[-1]+length*np.array([math.cos(angle), math.sin(angle), 0.]))
    pipe, guide = make_pipe(points, {"hose_length_mm": radius*math.pi/2, "position_ratio": .5},
                            bend_angle_maximum=15.)
    ordered = [{"id": "S", "source": "end", "point": points[0]}, {"id": "G", "source": "end", "point": points[-1]}]
    route = main3.engineer_route(guide, "#fff", {**main3.make_engineering_params(pipe),
                                "hose_bend_search": True, "ordered_waypoints": ordered})
    assert (route["metal_bend_count"], route["hose_bend_count"]) == (0, 1)
    sleeves = [c["segments"] for c in route["component_segments"] if c["kind"] == "sleeve"]
    assert len(sleeves) == 2 and all(len(s) == 1 and s[0]["type"] == "line" for s in sleeves)
    validate_catia_route_geometry(route)


def test_default_layout_replaces_an_off_center_guide_turn_without_adding_metal_bends():
    angle = math.radians(42.)
    corner = np.array([620., 0., 0.])
    direction = np.array([math.cos(angle), math.sin(angle), 0.])
    pipe, guide = make_pipe([np.zeros(3), corner, corner+300.*direction], {"hose_length_mm": 101.})
    pipe["engineering_parameters"].pop("hose_slack_preferred")
    route = main3.engineer_pipe_route(guide, pipe, "#fff")
    hose, = [c for c in route["component_segments"] if c["kind"] == "hose"]
    assert route["hose_layout"]["position_search"]["termination"] == "natural_bend"
    assert (route["metal_bend_count"], route["hose_bend_count"]) == (0, 1)
    assert hose["length_mm"] > 101. and hose["spline_report"]["minimum_radius_lower_bound_mm"] > 45.
    assert 0. < hose["spline_report"]["slack_mm"] < 35.
    assert "hose_slack" not in [w["rule"] for w in route["constraint_report"]["warnings"]]
    assert route["constraint_report"]["valid"] and route["geometry_report"]["valid"]


def test_first_plan_grows_a_short_hose_seed_to_take_a_turn_above_the_metal_cap():
    # Even a circular 90 degree turn at the 75 mm curvature limit needs
    # more than 117 mm of body, before adding either straight sleeve.
    pipe, guide = make_pipe([[-220., 0., 0.], [0., 0., 0.], [0., 220., 0.]],
                            {"hose_length_mm": 100.}, bend_angle_maximum=45.,
                            hose_outer_diameter=25., hose_inner_diameter=19., hose_wall_thickness=3.)
    route = main3.engineer_pipe_route(guide, pipe, "#fff")
    hose = next(c for c in route["component_segments"] if c["kind"] == "hose")
    assert route["hose_layout"]["position_search"]["source_bends_replaced"] == 1
    assert (route["metal_bend_count"], route["hose_bend_count"]) == (0, 1)
    assert hose["length_mm"] > 75.*math.pi/2.
    assert hose["spline_report"]["minimum_radius_lower_bound_mm"] > 75.
    validate_catia_route_geometry(route)


def test_short_endpoint_arms_can_share_the_turn_with_a_hose_on_either_side():
    from multi_pipeline import finished_route_rank

    points = [[-30., 0., 0.], [0., 0., 0.], [260., 160., 0.], [260., 190., 0.]]
    pipe, guide = make_pipe(points, {"hose_length_mm": 101.})
    original = main3.engineer_pipe_route(guide, pipe, "#fff")
    assert original["hose_bend_count"] == 0
    alternatives = list(main3.endpoint_hose_candidates(guide, original, pipe))
    assert {r["endpoint_hose_support"]["side"] for r in alternatives} == {"start", "goal"}
    # On this 305 mm diagonal both ends can spread the turn over more than
    # 200 mm of hose; accepting the shortest feasible stock misses these fits.
    assert all(r["component_segments"][2]["length_mm"] > 200. for r in alternatives)
    for route in alternatives:
        assert route["metal_bend_count"] < original["metal_bend_count"]
        assert route["constraint_report"]["valid"] and route["geometry_report"]["valid"]
        assert route["geometry_report"]["goal_tangent_error_deg"] < 1e-4
        assert route["geometry_report"]["start_tangent_error_deg"] < 1e-4
        hose = next(c for c in route["component_segments"] if c["kind"] == "hose")
        assert hose["length_mm"] > 100.
        assert hose["spline_report"]["minimum_radius_lower_bound_mm"] > 45.
    assert min([original, *alternatives], key=finished_route_rank) is not original


def test_straight_route_needs_no_terminal_hose_bend():
    points = [[0., 0., 0.], [30., 0., 0.], [370., 0., 0.], [400., 0., 0.]]
    pipe, guide = make_pipe(points, {"hose_length_mm": 101.})
    original = main3.engineer_pipe_route(guide, pipe, "#fff")
    assert original["engineered_length"] == pytest.approx(400.)
    assert original["hose_bend_count"] == 0
    assert not list(main3.endpoint_hose_candidates(guide, original, pipe))
