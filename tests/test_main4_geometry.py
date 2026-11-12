from __future__ import annotations

import math
from pathlib import Path

import pytest

from main4 import (
    create_catia_part,
    physical_bend_angles,
    set_arc_limitation,
    validate_catia_route_geometry,
    validate_centerline_segments,
)


def _arc(radius: float, start_deg: float, end_deg: float) -> dict:
    def point(angle: float) -> list[float]:
        radians = math.radians(angle)
        return [radius * math.cos(radians), radius * math.sin(radians), 0.0]

    return {
        "type": "arc",
        "center": [0.0, 0.0, 0.0],
        "radius": radius,
        "angle_deg": end_deg - start_deg,
        "start": point(start_deg),
        "end": point(end_deg),
    }


def _route(segments: list[dict]) -> dict:
    return {"name": "PIPE_01", "segments": segments}


def test_centerline_accepts_true_tangent_line_arc_line():
    segments = [
        {"type": "line", "start": [-100.0, 50.0, 0.0], "end": [0.0, 50.0, 0.0]},
        _arc(50.0, 90.0, 0.0),
        {"type": "line", "start": [50.0, 0.0, 0.0], "end": [50.0, -100.0, 0.0]},
    ]

    validate_centerline_segments(segments)


def test_centerline_rejects_non_tangent_corner_and_sampled_polyline():
    non_tangent = [
        {"type": "line", "start": [0.0, 0.0, 0.0], "end": [10.0, 0.0, 0.0]},
        {"type": "line", "start": [10.0, 0.0, 0.0], "end": [10.0, 10.0, 0.0]},
    ]
    with pytest.raises(ValueError, match="not tangent-continuous"):
        validate_centerline_segments(non_tangent)

    sampled = [{"type": "sampled_polyline", "start": [0, 0, 0], "end": [1, 0, 0]}]
    with pytest.raises(ValueError, match="not a line or true arc"):
        validate_centerline_segments(sampled)

    # Dense line chords can hide a curve beneath a loose tangent tolerance.
    points = [[50.0 * math.cos(math.radians(angle)),
               50.0 * math.sin(math.radians(angle)), 0.0]
              for angle in (0.0, 0.25, 0.5)]
    fine_chords = [{"type": "line", "start": start, "end": end}
                   for start, end in zip(points, points[1:])]
    with pytest.raises(ValueError, match="not tangent-continuous"):
        validate_centerline_segments(fine_chords)


def test_split_arc_pieces_cannot_hide_over_limit_manufacturing_bend(tmp_path: Path):
    segments = [_arc(50.0, 0.0, 60.0), _arc(50.0, 60.0, 120.0)]
    assert physical_bend_angles(segments) == pytest.approx([120.0])

    with pytest.raises(ValueError, match="complete bend angle 120.000.*90.000"):
        create_catia_part(
            _route(segments), tmp_path / "over_limit.CATPart", 4.5, False, False,
            allow_constraint_warnings=True,
        )


def test_export_blocks_legacy_join_hose_without_constraint_report(tmp_path: Path):
    route = _route([{
        "type": "line", "start": [0.0, 0.0, 0.0], "end": [100.0, 0.0, 0.0],
    }])
    route["component_segments"] = [{
        "kind": "hose",
        "spec_id": "hose_8DE3",
        "minimum_bend_radius_mm": 50.0,
        "segments": [_arc(15.0, 0.0, 30.0)],
    }]

    with pytest.raises(ValueError, match="转换.*v3"):
        create_catia_part(
            route, tmp_path / "small_hose_bend.CATPart", 4.5, False, False,
            allow_constraint_warnings=True,
        )


def test_arc_creation_requires_trimmed_circle_readback():
    class Circle:
        def SetLimitation(self, value):
            self.requested = value

        def GetLimitation(self):
            return 1

    with pytest.raises(RuntimeError, match="did not retain trimmed-arc"):
        set_arc_limitation(Circle())


@pytest.mark.parametrize("limit", [float("nan"), float("inf"), 0.0, -1.0, 180.0])
def test_export_rejects_invalid_physical_angle_limit(limit):
    route = _route([_arc(50.0, 0.0, 120.0)])
    route["physical_max_bend_angle_deg"] = limit
    with pytest.raises(ValueError, match="bend-angle limit"):
        validate_catia_route_geometry(route)


@pytest.mark.parametrize("field,value", [
    ("radius", float("nan")), ("angle_deg", float("inf")),
    ("start", [float("nan"), 0.0, 0.0]), ("center", [0.0, float("inf"), 0.0]),
])
def test_export_rejects_non_finite_arc_geometry(field, value):
    arc = _arc(50.0, 0.0, 30.0)
    arc[field] = value
    with pytest.raises(ValueError, match="non-finite"):
        validate_centerline_segments([arc])


def test_legacy_export_checks_metal_saaa_radius_without_report(tmp_path):
    route = {**_route([_arc(1.0, 0.0, 90.0)]), "core_spec": "metal_9"}
    with pytest.raises(ValueError, match="metal bend radius 1.000.*15.000"):
        create_catia_part(route, tmp_path / "small_metal.CATPart", 4.5, False, False,
                          allow_constraint_warnings=True)


def test_export_keeps_configured_metal_minimum_and_requires_arc_spec():
    route = {**_route([_arc(15.0, 0.0, 90.0)]), "core_spec": "metal_9",
             "constraint_report": {"valid": True, "minimum_bend_radius": 20.0}}
    with pytest.raises(ValueError, match="metal bend radius 15.000.*20.000"):
        validate_catia_route_geometry(route)
    with pytest.raises(ValueError, match="known metal pipe spec"):
        validate_catia_route_geometry(_route([_arc(15.0, 0.0, 90.0)]))
    validate_catia_route_geometry(_route([
        {"type": "line", "start": [0.0, 0.0, 0.0], "end": [100.0, 0.0, 0.0]},
    ]))


def _mixed_material_route(last_metal_radius=15.0):
    segments, components = [], []
    for index, (kind, radius, spec_id) in enumerate([
        ("aluminum", 15.0, "metal_9"), ("hose", 50.0, "hose_8DE3"),
        ("aluminum", last_metal_radius, "metal_9"),
    ]):
        arc = _arc(radius, index * 30.0, (index + 1) * 30.0)
        if segments:
            shift = [a-b for a, b in zip(segments[-1]["end"], arc["start"])]
            for key in ("start", "end", "center"):
                arc[key] = [value+offset for value, offset in zip(arc[key], shift)]
        segments.append(arc)
        components.append({"kind": kind, "spec_id": spec_id, "segments": [arc]})
    return {**_route(segments), "component_segments": components}


def test_uniform_radius_spans_all_metal_components_but_excludes_hose():
    with pytest.raises(ValueError, match="转换.*v3"):
        validate_catia_route_geometry(_mixed_material_route())
    with pytest.raises(ValueError, match="metal bend radii are not uniform"):
        validate_catia_route_geometry(_mixed_material_route(last_metal_radius=20.0))


@pytest.mark.parametrize("explicit_minimum", [None, 1.0, 60.0])
def test_legacy_hose_requires_explicit_conversion_regardless_of_old_radius(explicit_minimum):
    arc = _arc(45.0 if explicit_minimum != 60.0 else 50.0, 0.0, 30.0)
    component = {"kind": "hose", "spec_id": "hose_8DE3", "segments": [arc]}
    if explicit_minimum is not None:
        component["minimum_bend_radius_mm"] = explicit_minimum
    route = {**_route([arc]), "component_segments": [component]}
    with pytest.raises(ValueError, match="转换.*v3"):
        validate_catia_route_geometry(route)


@pytest.mark.parametrize("minimum", [float("nan"), float("inf")])
def test_legacy_hose_conversion_gate_does_not_evaluate_obsolete_radius(minimum):
    route = _mixed_material_route()
    route["component_segments"][1]["minimum_bend_radius_mm"] = minimum
    with pytest.raises(ValueError, match="转换.*v3"):
        validate_catia_route_geometry(route)
