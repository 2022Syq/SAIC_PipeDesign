import math

import numpy as np
import pytest

import main3
import settings
from hose_stations import center_intervals, clearance_runs, straight_runs
from pipe_ui.geometry import RouteCurve


def line(a, b):
    return {"type": "line", "start": a, "end": b}


def layout(segments, entries, **params):
    points = np.asarray([segments[0]["start"], *[s["end"] for s in segments]])
    return main3._build_hose_layout_for_route(points, entries, settings.PIPE_SPECS, segments,
                                              {"pipe_radius": 4.5, **params}, None)


ENTRY = {"core_spec": "metal_9", "cover_spec": "hose_8DE3"}


def test_narrow_center_window_includes_both_sleeve_backs_on_split_straight():
    # Only the middle straight fits the 100+30+30 mm assembly and both 15 mm backs.
    prefix = 71.27
    start = prefix+22.
    segments = [
        line([0., 0., 0.], [prefix, 0., 0.]),
        {"type": "arc", "start": [prefix, 0., 0.], "center": [prefix, 22., 0.],
         "end": [start, 22., 0.], "radius": 22., "angle_deg": 90.},
        line([start, 22., 0.], [start, 101., 0.]),
        line([start, 101., 0.], [start, 212.10, 0.]),
        {"type": "arc", "start": [start, 212.10, 0.], "center": [start+22., 212.10, 0.],
         "end": [start+22., 234.10, 0.], "radius": 22., "angle_deg": 90.},
        line([start+22., 234.10, 0.], [start+72., 234.10, 0.])]
    result = layout(segments, [ENTRY])
    low = prefix+math.pi*11+95.
    assert result["valid"], result["hard_failures"]
    assert low-1e-6 <= result["position_s_mm"] <= low+.10+1e-6


def test_clearance_transition_finds_sub_grid_placement_between_obstacles():
    curve = RouteCurve([line([0., 0., 0.], [400., 0., 0.])])
    runs = straight_runs(curve)
    # Both clear stretches allow only 30.2 mm of the two 30 mm sleeves.
    def distance(point):
        x = point[0]
        return 65.1 if 22.63 <= x <= 52.83 or 152.63 <= x <= 182.83 else 64.
    allowed = clearance_runs(curve, 0., 400., distance, 65., 5.)
    windows = center_intervals(runs, 100., 30., 15., axis_windows=lambda index: allowed)
    assert windows and all(102.63 <= a <= b <= 102.83 for a, b in windows)


def test_assigned_reference_arc_applies_to_its_component_and_fixed_position():
    source = [line([0., 0., 0.], [640., 0., 0.])]
    params = {"hose_reference_intervals": {0: (122., 174.), 1: (420., 470.)}}
    bad = layout(source, [{**ENTRY, "position_s_mm": 500.}, {**ENTRY, "position_s_mm": 150.}], **params)
    assert not bad["valid"]
    assert bad["hard_failures"][0]["rule"] == "hose_reference_coverage"
    good = layout(source, [{**ENTRY, "position_s_mm": 150.}, ENTRY], **params)
    assert good["valid"], good["hard_failures"]
    hoses = [c for c in good["components"] if c["kind"] == "hose"]
    assert len(hoses) == 2
    assert hoses[0]["position_s_mm"] == pytest.approx(150.)
    for h in hoses:
        a, b = params["hose_reference_intervals"][h["entry_index"]]
        assert h["start_s"] <= a < b <= h["end_s"]+1e-6


def test_multiple_automatic_assemblies_share_required_metal_back_without_overlap():
    # Two bodies strictly over 100 mm cannot fit the original exact 365 mm limit.
    assert not layout([line([0.,0.,0.],[365.,0.,0.])],[ENTRY,ENTRY])["valid"]
    source = [line([0., 0., 0.], [365.1, 0., 0.])]
    result = layout(source, [ENTRY, ENTRY])
    assert result["valid"], result["hard_failures"]
    metals = [c for c in result["components"] if c["kind"] == "aluminum"]
    assert len(metals) == 3
    assert all(c["length_mm"] >= 15.-1e-6 for c in metals)


def test_fixed_station_outside_route_and_missing_reference_owner_cannot_pass():
    source = [line([0., 0., 0.], [400., 0., 0.])]
    for fixed in ({"position_s_mm": 12.}, {"position_ratio": .98}):
        rejected = layout(source, [{**ENTRY, **fixed}])
        assert not rejected["valid"]
        assert any(f["rule"] == "hose_position_out_of_bounds" for f in rejected["hard_failures"])
    missing = layout(source, [ENTRY], hose_reference_intervals={1: (150., 180.)})
    assert not missing["valid"] and missing["hard_failures"][0]["rule"] == "hose_reference_coverage"


def test_automatic_hose_extends_to_the_existing_major_turn():
    # The 15-degree XY turn fits a short stock body. The subsequent ~80-degree
    # XZ turn needs a longer hose. A single planar hose cannot cross both.
    points = np.array([[-470., -45., 0.], [-300., 0., 0.], [0., 0., 0.], [40., 0., 225.]])
    source = main3.build_line_arc_route(points, 15., 90., 4., 90.)
    result = layout(source["segments"], [{**ENTRY, "hose_length_mm": 101.}], search_hose_shapes=True)
    hose = next(c for c in result["components"] if c["kind"] == "hose")
    assert result["valid"], result["hard_failures"]
    assert result["position_search"]["source_bend_angle_deg"] == pytest.approx(main3.turn_angle_degrees(*points[1:]))
    assert hose["length_mm"] > 101.
    assert hose["spline_report"]["minimum_radius_lower_bound_mm"] > 45.


def test_opposite_turns_do_not_outscore_the_underlying_change_of_direction():
    # Replacing both opposite turns would give an S-curve with parallel sleeves.
    # Either individual 45-degree turn actually changes the end direction.
    points = np.array([[-230., 0., 0.], [0., 0., 0.], [70., 70., 0.], [300., 70., 0.]])
    source = main3.build_line_arc_route(points, 15., 90., 4., 90.)
    result = layout(source["segments"], [{**ENTRY, "hose_length_mm": 101.}], search_hose_shapes=True)
    assert result["valid"], result["hard_failures"]
    assert result["position_search"]["source_bends_replaced"] == 1
    assert result["position_search"]["source_bend_angle_deg"] == pytest.approx(45.)
