import numpy as np
import pytest
from shapely.geometry import Polygon, box

import main2
import settings


def _section(axis, value, polygon, soft_lines=()):
    return {
        "axis": axis,
        "value": float(value),
        "polys": [polygon],
        "raw": {"soft_obstacle_section_lines": list(soft_lines)},
    }


def _model(x_values, y_values, polygon, *, allow_hard=False):
    return main2.DualSectionModel(
        [_section("x", value, polygon) for value in x_values],
        [_section("y", value, polygon) for value in y_values],
        allow_hard=allow_hard,
    )


def test_nearest_index_matches_argmin_for_ties_duplicates_and_boundaries():
    values = np.asarray([-4.0, -2.0, -2.0, 0.0, 2.0, 4.0])
    for value in (-10.0, -4.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0, 10.0):
        assert main2.DualSectionModel._nearest_index(values, value) == int(
            np.argmin(np.abs(values - value))
        )


def test_lattice_box_proof_requires_every_slice_and_strict_containment():
    clearance = box(-20.0, -20.0, 20.0, 20.0)
    model = _model([-10.0, 0.0, 10.0], [-10.0, 0.0, 10.0], clearance)
    assert model.lattice_box_is_clear((-2.0, -2.0, -2.0), (2.0, 2.0, 2.0))

    narrow_x = _model(
        [-10.0, 0.0, 10.0],
        [-10.0, 0.0, 10.0],
        box(-20.0, -20.0, 20.0, 20.0),
    )
    narrow_x.x_sections[1]["polys"] = [box(-1.0, -20.0, 1.0, 20.0)]
    assert not narrow_x.lattice_box_is_clear((-2.0, -2.0, -2.0), (2.0, 2.0, 2.0))

    hole = Polygon(
        [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)],
        holes=[[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]],
    )
    with_hole = _model([-10.0, 0.0, 10.0], [-10.0, 0.0, 10.0], hole)
    assert not with_hole.lattice_box_is_clear((-2.0, -2.0, -2.0), (2.0, 2.0, 2.0))

    soft = _model([-10.0, 0.0, 10.0], [-10.0, 0.0, 10.0], clearance)
    soft.x_sections[1]["raw"]["soft_obstacle_section_lines"] = [{"name": "soft"}]
    assert not soft.lattice_box_is_clear((-2.0, -2.0, -2.0), (2.0, 2.0, 2.0))

    authorized = _model(
        [-10.0, 0.0, 10.0], [-10.0, 0.0, 10.0], clearance, allow_hard=True
    )
    assert not authorized.lattice_box_is_clear((-2.0, -2.0, -2.0), (2.0, 2.0, 2.0))
    reserved = _model([-10.0, 0.0, 10.0], [-10.0, 0.0, 10.0], clearance)
    reserved.reserved_routes.append({"pipe_id": "P"})
    assert not reserved.lattice_box_is_clear((-2.0, -2.0, -2.0), (2.0, 2.0, 2.0))


def test_astar_box_proof_preserves_path_cost_and_expansion(monkeypatch):
    monkeypatch.setattr(settings, "JOINT_ENDPOINT_TANGENT_LENGTH", 2.0)
    polygon = box(-100.0, -100.0, 100.0, 100.0)
    x_values = [-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0]
    y_values = [-20.0, 0.0, 20.0]
    profile = main2.RouteProfile(
        "test", "", False, 0.5, joint_length_w=1.0, joint_turn_w=2.0
    )
    space = {"ranges": {"z": [-20.0, 20.0]}}

    def run(force_sampling):
        model = _model(x_values, y_values, polygon)
        counts = {"points": 0, "segments": 0, "proofs": 0}
        point_status = model.point_status
        segment_check = model.segment_check
        lattice_box_is_clear = model.lattice_box_is_clear

        def counted_point(point):
            counts["points"] += 1
            return point_status(point)

        def counted_segment(start, end, sample_step=main2.SEGMENT_SAMPLE_STEP):
            counts["segments"] += 1
            return segment_check(start, end, sample_step)

        def counted_proof(low, high):
            counts["proofs"] += 1
            return False if force_sampling else lattice_box_is_clear(low, high)

        model.point_status = counted_point
        model.segment_check = counted_segment
        model.lattice_box_is_clear = counted_proof
        path, info = main2.joint_astar_path(
            profile,
            space,
            model,
            np.asarray([-50.0, 0.0, 0.0]),
            np.asarray([50.0, 0.0, 0.0]),
            np.asarray([-60.0, 0.0, 0.0]),
            np.asarray([60.0, 0.0, 0.0]),
        )
        return path, info, counts

    optimized_path, optimized_info, optimized_counts = run(False)
    sampled_path, sampled_info, sampled_counts = run(True)

    assert np.array_equal(optimized_path, sampled_path)
    assert optimized_info["lattice_cost"] == pytest.approx(sampled_info["lattice_cost"])
    assert optimized_info["expanded_nodes"] == sampled_info["expanded_nodes"]
    assert optimized_counts["proofs"] > 0
    assert optimized_counts["segments"] < sampled_counts["segments"]
