import numpy as np
import pytest

from hose_replanning import hose_target_report, iter_hose_candidates
from hose_spline import evaluate
from main3 import engineer_pipe_route


def straight_assembly(slack=None):
    pipe = {
        "pipe_id": "P",
        "pipe_spec": "metal_9",
        "outer_radius": 4.5,
        "start": [0.0, 0.0, 0.0],
        "goal": [600.0, 0.0, 0.0],
        "start_dir": [30.0, 0.0, 0.0],
        "goal_dir": [630.0, 0.0, 0.0],
        "pipe_segments": [{"core_spec": "metal_9", "cover_spec": "hose_8DE3", "hose_length_mm": 100.0}],
    }
    if slack is not None:
        pipe["engineering_parameters"] = {"hose_slack_preferred": slack}
    return engineer_pipe_route({"path": [pipe["start"], pipe["goal"]]}, pipe, "#fff")


def test_straight_guide_keeps_a_natural_hose_by_default():
    route = straight_assembly()
    fit = route["component_segments"][2]["spline_report"]
    assert route["constraint_report"]["valid"] and route["geometry_report"]["valid"]
    assert fit["is_straight"] and fit["slack_mm"] == pytest.approx(0., abs=1e-7)
    assert fit["length_mm"] > 100


def test_straight_guide_rebuilds_two_sleeve_axes_for_slack():
    route = straight_assembly(True)
    hose = route["component_segments"][2]
    fit = hose["spline_report"]
    assert route["constraint_report"]["valid"] and route["geometry_report"]["valid"]
    assert fit["length_mm"] > 100 and fit["slack_mm"] >= 35
    assert fit["minimum_radius_lower_bound_mm"] > 3 * hose["outer_diameter"]
    assert fit["slack_mm"] == pytest.approx(fit["length_mm"] - fit["chord_mm"])


def test_two_body_targets_keep_their_order_on_the_native_hose():
    original = straight_assembly(False)
    original["engineering_parameters"]["hose_slack_preferred"] = True
    first = next(
        c
        for c in iter_hose_candidates(original)
        if c["component_segments"][2]["spline_report"]["slack_mm"] >= 35
    )
    spline = first["component_segments"][2]["segments"][0]
    targets = [{"point": evaluate(spline, t).tolist(), "role": "body"} for t in (0.3, 0.7)]
    found = next(iter_hose_candidates(original, targets=targets))
    final = found["component_segments"][2]["segments"][0]
    report = hose_target_report(final, targets)
    assert report["valid"] and report["max_error_mm"] <= 0.1
    assert not hose_target_report(final, targets[::-1])["valid"]
    assert not np.array_equal(
        final["control_points"], original["component_segments"][2]["segments"][0]["control_points"]
    )
