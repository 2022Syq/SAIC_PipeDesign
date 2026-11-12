# -*- coding: utf-8 -*-
"""
Create a CATIA CATPart from a main3 engineered pipe route.

The centerline is built from main3's line/arc segments, not a fitted spline.

Example:
    & c:\\envs\\occ_env\\python.exe c:/Users/user/Desktop/PY3/main4.py --case1
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import time
from pathlib import Path

import settings


def load_json(path: Path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def safe_name(value: str) -> str:
    value = re.sub(r"[^0-9A-Za-z_]+", "_", str(value)).strip("_")
    return value or "route"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Create a CATIA CATPart from a main3 engineered pipe route."
    )
    cases = parser.add_mutually_exclusive_group()
    for idx in range(1, 6):
        cases.add_argument(
            f"--case{idx}",
            action="store_const",
            const=idx,
            dest="case_index",
            help=f"Use engineered route {idx}.",
        )
    cases.add_argument("--route-index", type=int, help="1-based engineered route index.")
    cases.add_argument("--route-name", help="Exact engineered route name.")

    parser.add_argument(
        "--input",
        type=Path,
        default=Path(getattr(settings, "ENGINEERING_RESULT_JSON")),
        help="main3 route_engineered.json path.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output CATPart path. Defaults to outputs/catia/<route_name>.CATPart.",
    )
    parser.add_argument(
        "--radius",
        type=float,
        default=None,
        help="Override the core pipe outer radius in mm.",
    )
    parser.add_argument(
        "--visible",
        action="store_true",
        help="Show CATIA window while generating.",
    )
    parser.add_argument(
        "--centerline-only",
        action="store_true",
        help="Only create nodes and line/arc center curve, skip the circular swept pipe.",
    )
    return parser.parse_args()


def select_route(result: dict, args: argparse.Namespace) -> tuple[int, dict]:
    routes = result.get("routes") or []
    if not routes:
        raise ValueError("No routes found in route_engineered.json. Run main3.py first.")

    if args.route_name:
        for idx, route in enumerate(routes, start=1):
            if route.get("name") == args.route_name:
                return idx, route
        names = ", ".join(str(route.get("name")) for route in routes)
        raise ValueError(f"Route name not found: {args.route_name}. Available: {names}")

    index = args.route_index or args.case_index or 1
    if index < 1 or index > len(routes):
        raise ValueError(f"Route index out of range: {index}. Available: 1..{len(routes)}")
    return index, routes[index - 1]


def import_catia_client():
    try:
        import win32com.client
        return win32com.client
    except Exception as exc:
        raise RuntimeError(
            "main4.py requires pywin32 and a local CATIA installation. "
            "Install pywin32 in the Python environment used to run this script."
        ) from exc


def append_shape(part, hybrid_body, shape):
    hybrid_body.AppendHybridShape(shape)
    try:
        part.UpdateObject(shape)
    except Exception:
        pass
    return shape


def try_set_name(obj, name: str) -> None:
    try:
        obj.Name = str(name)
    except Exception:
        pass


def try_set_part_identity(part_doc, part, name: str) -> None:
    try_set_name(part_doc, name)
    try_set_name(part, name)
    try:
        part.PartNumber = str(name)
    except Exception:
        pass


def create_point(factory, part, hybrid_body, point):
    p = factory.AddNewPointCoord(float(point[0]), float(point[1]), float(point[2]))
    return append_shape(part, hybrid_body, p)


def create_line(factory, part, hybrid_body, p1, p2):
    line = factory.AddNewLinePtPt(part.CreateReferenceFromObject(p1), part.CreateReferenceFromObject(p2))
    return append_shape(part, hybrid_body, line)


def vector(a, b):
    return [float(b[i]) - float(a[i]) for i in range(3)]


def point_add(a, b):
    return [float(a[i]) + float(b[i]) for i in range(3)]


def point_scale(a, scale: float):
    return [float(a[i]) * float(scale) for i in range(3)]


def vec_norm(v) -> float:
    return math.sqrt(sum(float(x) * float(x) for x in v))


def vec_unit(v):
    n = vec_norm(v)
    if n < 1e-9:
        raise ValueError("Zero-length vector.")
    return [float(x) / n for x in v]


def vec_cross(a, b):
    return [
        float(a[1]) * float(b[2]) - float(a[2]) * float(b[1]),
        float(a[2]) * float(b[0]) - float(a[0]) * float(b[2]),
        float(a[0]) * float(b[1]) - float(a[1]) * float(b[0]),
    ]


def vec_dot(a, b) -> float:
    return sum(float(a[i]) * float(b[i]) for i in range(3))


def segment_tangents(segment: dict) -> tuple[list[float], list[float]]:
    start, end = segment["start"], segment["end"]
    if segment.get("type") == "line":
        direction = vec_unit(vector(start, end))
        return direction, direction
    center = segment["center"]
    start_radius = vector(center, start)
    end_radius = vector(center, end)
    normal = vec_unit(vec_cross(start_radius, end_radius))
    return (
        vec_unit(vec_cross(normal, start_radius)),
        vec_unit(vec_cross(normal, end_radius)),
    )


def physical_bend_angles(segments: list[dict]) -> list[float]:
    """Sum adjacent arc pieces from one circle into manufacturing bends."""
    bends = []
    for index, segment in enumerate(segments):
        if segment.get("type") != "arc":
            continue
        radius = float(segment["radius"])
        angle = abs(float(segment["angle_deg"]))
        if (bends and bends[-1]["last_segment"] == index - 1
                and vec_norm(vector(bends[-1]["center"], segment["center"])) < 1e-5
                and abs(bends[-1]["radius"] - radius) < 1e-6):
            bends[-1]["last_segment"] = index
            bends[-1]["angle_deg"] += angle
        else:
            bends.append({
                "last_segment": index,
                "center": segment["center"],
                "radius": radius,
                "angle_deg": angle,
            })
    return [bend["angle_deg"] for bend in bends]


def validate_centerline_segments(segments: list[dict], *, route_name: str = "route") -> None:
    """Reject sampled polylines, malformed arcs and non-tangent joins before CATIA."""
    if not segments:
        raise ValueError(f"Route {route_name} has no line/arc segments.")

    tangents = []
    tolerance = 1e-3
    for index, segment in enumerate(segments):
        segment_type = segment.get("type")
        if segment_type not in {"line", "arc"}:
            raise ValueError(f"Route {route_name} segment {index + 1} is not a line or true arc.")
        start, end = segment["start"], segment["end"]
        if any(len(point) != 3 or any(not math.isfinite(float(value)) for value in point)
               for point in (start, end)):
            raise ValueError(f"Route {route_name} segment {index + 1} has non-finite coordinates.")
        length = vec_norm(vector(start, end))
        if not math.isfinite(length) or length <= tolerance:
            raise ValueError(f"Route {route_name} segment {index + 1} has zero length.")
        if segment_type == "arc":
            center = segment["center"]
            if len(center) != 3 or any(not math.isfinite(float(value)) for value in center):
                raise ValueError(f"Route {route_name} arc {index + 1} has non-finite center data.")
            radius = float(segment.get("radius", 0.0))
            declared_angle = float(segment.get("angle_deg", 0.0))
            if not math.isfinite(radius) or not math.isfinite(declared_angle):
                raise ValueError(f"Route {route_name} arc {index + 1} has non-finite radius or angle data.")
            actual_start_radius = vec_norm(vector(center, start))
            actual_end_radius = vec_norm(vector(center, end))
            if (radius <= 0 or not math.isfinite(actual_start_radius) or not math.isfinite(actual_end_radius)
                    or max(abs(actual_start_radius - radius), abs(actual_end_radius - radius)) > tolerance):
                raise ValueError(f"Route {route_name} arc {index + 1} has inconsistent radius data.")
            cos_angle = max(-1.0, min(1.0, vec_dot(
                vec_unit(vector(center, start)), vec_unit(vector(center, end))
            )))
            actual_angle = math.degrees(math.acos(cos_angle))
            declared_angle = abs(declared_angle)
            if not 0.0 < actual_angle < 180.0 or abs(actual_angle - declared_angle) > 1e-3:
                raise ValueError(f"Route {route_name} arc {index + 1} has invalid sweep angle data.")
        tangents.append(segment_tangents(segment))
        if index and vec_norm(vector(segments[index - 1]["end"], start)) > tolerance:
            raise ValueError(f"Route {route_name} segments {index} and {index + 1} do not meet.")

    # Match main3's G1 tolerance; a loose 0.5-degree allowance can accept
    # hundreds of short straight chords as a supposedly smooth bend.
    tangent_cosine = math.cos(math.radians(1e-4))
    for index, (left, right) in enumerate(zip(tangents, tangents[1:]), start=1):
        if vec_dot(left[1], right[0]) < tangent_cosine:
            raise ValueError(f"Route {route_name} segments {index} and {index + 1} are not tangent-continuous.")


def validate_catia_route_geometry(route: dict) -> None:
    """Validate export-critical bend rules independently of historical reports.

    Older route JSON files may omit constraint reports.  Their line/arc geometry
    remains authoritative, so CATPart export must re-check the SAAA radius,
    uniform metal radius, hose radius, and complete-bend angle here.
    """
    route_name = safe_name(route.get("name", "route"))
    segments = route.get("segments") or []
    validate_centerline_segments(segments, route_name=route_name)

    try:
        maximum_angle = float(route.get(
            "physical_max_bend_angle_deg",
            getattr(settings, "ENGINEERING_PHYSICAL_MAX_BEND_ANGLE_DEG", 90.0),
        ))
    except (TypeError, ValueError) as exc:
        raise ValueError("CATPart export requires a finite physical bend-angle limit.") from exc
    if not math.isfinite(maximum_angle) or not 0.0 < maximum_angle < 180.0:
        raise ValueError("CATPart export requires a physical bend-angle limit between 0 and 180 degrees.")
    excessive = [angle for angle in physical_bend_angles(segments) if angle > maximum_angle + 1e-6]
    if excessive:
        raise ValueError(
            f"CATPart export blocked: complete bend angle {max(excessive):.3f}° "
            f"exceeds the {maximum_angle:.3f}° limit."
        )

    components = route.get("component_segments") or []
    metal_groups = [component for component in components if component.get("kind") == "aluminum"] if components else [{"segments": segments}]
    for component in components:
        component_segments = component.get("segments") or []
        if component_segments:
            validate_centerline_segments(component_segments, route_name=f"{route_name} {component.get('kind', 'component')}")

    def required_radius(spec_id, kind, *configured_minima):
        spec = getattr(settings, "PIPE_SPECS", {}).get(str(spec_id))
        if not spec or spec.get("kind") != kind:
            raise ValueError(f"CATPart export requires a known {kind} pipe spec for {route_name} arc geometry.")
        minima = [float(spec["minimum_bend_radius"])]
        minima.extend(float(value) for value in configured_minima if value is not None)
        if any(not math.isfinite(value) or value <= 0 for value in minima):
            raise ValueError(f"CATPart export requires a finite positive {kind} minimum bend radius.")
        return max(minima)

    overrides = route.get("engineering_parameters") or {}
    report = route.get("constraint_report") or {}
    route_metal_spec = route.get("core_spec") or route.get("active_pipe_spec") or route.get("pipe_spec") or report.get("active_spec")
    metal_radii = []
    for component in metal_groups:
        arcs = [segment for segment in component.get("segments", []) if segment.get("type") == "arc"]
        if not arcs:
            continue
        minimum = required_radius(
            component.get("spec_id") or route_metal_spec, "metal",
            component.get("minimum_bend_radius_mm"), report.get("minimum_bend_radius"),
            overrides.get("metal_bend_radius_minimum"),
        )
        radii = [float(segment["radius"]) for segment in arcs]
        metal_radii.extend(radii)
        if min(radii) + 1e-6 < minimum:
            raise ValueError(
                f"CATPart export blocked: metal bend radius {min(radii):.3f} mm is below "
                f"the {minimum:.3f} mm minimum."
            )
    if metal_radii and max(metal_radii) - min(metal_radii) > 1e-6:
        raise ValueError("CATPart export blocked: metal bend radii are not uniform across the route.")

    for component in components:
        if str(component.get("kind")) != "hose":
            continue
        hose_arcs = [segment for segment in (component.get("segments") or []) if segment.get("type") == "arc"]
        if not hose_arcs:
            continue
        hose_spec_id = component.get("spec_id") or route.get("cover_spec")
        minimum = required_radius(hose_spec_id, "hose", component.get("minimum_bend_radius_mm"),
                                  overrides.get("hose_bend_radius_minimum"))
        radii = [float(segment["radius"]) for segment in hose_arcs]
        if min(radii) + 1e-6 < minimum:
            raise ValueError(
                f"CATPart export blocked: hose bend radius {min(radii):.3f} mm is below "
                f"the {minimum:.3f} mm minimum."
            )


def arc_midpoint(segment: dict) -> list[float]:
    center = segment["center"]
    start = segment["start"]
    end = segment["end"]
    radius = float(segment.get("radius", settings.ENGINEERING_BEND_RADIUS))
    u = vec_unit(vector(center, start))
    v = vec_unit(vector(center, end))
    mid_dir = [u[i] + v[i] for i in range(3)]
    if vec_norm(mid_dir) < 1e-9:
        mid_dir = u
    mid_dir = vec_unit(mid_dir)
    return point_add(center, point_scale(mid_dir, radius))


def set_arc_limitation(shape) -> None:
    """Require a trimmed three-point arc; a full circle is not an arc fallback."""
    shape.SetLimitation(2)  # CATIA: 2 = Trimmed.
    limitation = int(shape.GetLimitation())
    if limitation != 2:
        raise RuntimeError(f"CATIA did not retain trimmed-arc limitation (got {limitation}).")


def create_arc_3pt(factory, part, hybrid_body, p_start, p_mid, p_end):
    start_ref = part.CreateReferenceFromObject(p_start)
    mid_ref = part.CreateReferenceFromObject(p_mid)
    end_ref = part.CreateReferenceFromObject(p_end)
    arc = factory.AddNewCircle3Points(start_ref, mid_ref, end_ref)
    set_arc_limitation(arc)
    return append_shape(part, hybrid_body, arc)


def create_segment_curves(factory, part, nodes_body, curve_body, route_name: str, segments: list[dict]):
    curves = []
    point_cache: dict[tuple[float, float, float], object] = {}

    def point_key(point):
        return tuple(round(float(x), 6) for x in point)

    def get_point(point, prefix: str):
        key = point_key(point)
        if key in point_cache:
            return point_cache[key]
        catia_point = create_point(factory, part, nodes_body, point)
        try_set_name(catia_point, f"{prefix}_{len(point_cache) + 1:03d}")
        point_cache[key] = catia_point
        return catia_point

    for idx, segment in enumerate(segments, start=1):
        seg_type = segment.get("type")
        if seg_type == "line":
            p1 = get_point(segment["start"], "P")
            p2 = get_point(segment["end"], "P")
            line = create_line(factory, part, curve_body, p1, p2)
            try_set_name(line, f"{route_name}_L{idx:03d}")
            curves.append(line)
        elif seg_type == "arc":
            p_start = get_point(segment["start"], "P")
            p_end = get_point(segment["end"], "P")
            p_mid = get_point(arc_midpoint(segment), "A_mid")
            arc = create_arc_3pt(factory, part, curve_body, p_start, p_mid, p_end)
            try_set_name(arc, f"{route_name}_A{idx:03d}")
            curves.append(arc)
        else:
            raise ValueError(f"Unsupported segment type: {seg_type}")

    return curves, point_cache


def create_join_centerline(factory, part, hybrid_body, curves):
    if not curves:
        raise ValueError("Cannot create centerline join without segment curves.")
    if len(curves) == 1:
        return curves[0]

    join = factory.AddNewJoin(
        part.CreateReferenceFromObject(curves[0]),
        part.CreateReferenceFromObject(curves[1]),
    )
    for curve in curves[2:]:
        join.AddElement(part.CreateReferenceFromObject(curve))
    # These CATIA Join checkers enforce a single connected, tangent chain.
    join.SetConnex(True)
    join.SetManifold(True)
    join.SetTangencyContinuity(True)
    return append_shape(part, hybrid_body, join)


def try_call(obj, method_name: str, *args) -> bool:
    try:
        getattr(obj, method_name)(*args)
        return True
    except Exception:
        return False


def try_set_attr(obj, attr_name: str, value) -> bool:
    try:
        setattr(obj, attr_name, value)
        return True
    except Exception:
        return False


def set_visual_color(obj, color: str | None) -> None:
    """Best-effort CATIA display color; geometry remains the source of truth."""
    if not color:
        return
    value = str(color).lstrip("#")
    if len(value) != 6:
        return
    try:
        rgb = tuple(int(value[index:index + 2], 16) for index in (0, 2, 4))
        obj.VisProperties.SetRealColor(*rgb, 1)
    except Exception:
        pass


def create_circular_sweep(
    part,
    hybrid_body,
    center_curve,
    radius: float,
    route_name: str,
    color: str | None = None,
):
    factory = part.HybridShapeFactory
    center_ref = part.CreateReferenceFromObject(center_curve)
    sweep = factory.AddNewSweepCircle(center_ref)

    # CATGSMCircularSweep_CenterAndRadius: circular profile from center curve + radius.
    for attr_name, value in (
        ("Mode", 6),
        ("Context", 1),
        ("TrimOption", 1),
        ("SmoothActivity", False),
        ("GuideDeviationActivity", False),
    ):
        if not try_set_attr(sweep, attr_name, value):
            raise RuntimeError(f"CATIA could not set sweep {attr_name}={value}.")
    if not try_call(sweep, "SetRadius", 1, float(radius)):
        raise RuntimeError("CATIA could not set the first circular-sweep radius.")
    if not try_call(sweep, "SetRadius", 2, float(radius)):
        raise RuntimeError("CATIA could not set the second circular-sweep radius.")

    try_set_name(sweep, f"{route_name}_circular_sweep_r{radius:g}")
    set_visual_color(sweep, color)
    set_visual_color(hybrid_body, color)
    return append_shape(part, hybrid_body, sweep)


def normalize_path(path: Path) -> str:
    return str(Path(path).resolve()).lower().replace("/", "\\")


def close_existing_document_for_path(catia, output: Path, current_doc=None) -> None:
    target = normalize_path(output)
    documents = catia.Documents
    to_close = []
    try:
        count = int(documents.Count)
    except Exception:
        return

    for idx in range(1, count + 1):
        try:
            doc = documents.Item(idx)
        except Exception:
            continue
        if current_doc is not None:
            try:
                if doc is current_doc or doc._oleobj_ == current_doc._oleobj_:
                    continue
            except Exception:
                pass
        try:
            full_name = normalize_path(Path(doc.FullName))
        except Exception:
            full_name = ""
        try:
            name = str(doc.Name).lower()
        except Exception:
            name = ""
        if full_name == target:
            if not bool(doc.Saved):
                raise ValueError(f"目标 CATPart 尚有未保存修改，请先保存或关闭：{output}")
            to_close.append(doc)

    for doc in to_close:
        try:
            print(f"[SAVE] closing existing CATIA document: {doc.Name}", flush=True)
            doc.Close()
        except Exception as exc:
            print(f"[WARN] failed to close existing document: {exc}", flush=True)


def save_part_document(catia, part_doc, output: Path) -> Path:
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    close_existing_document_for_path(catia, output, part_doc)

    candidates = [output]
    stamp = time.strftime("%Y%m%d_%H%M%S")
    candidates.append(output.with_name(f"{output.stem}_{stamp}{output.suffix}"))

    last_error = None
    for candidate in candidates:
        try:
            if candidate.exists():
                print(f"[SAVE] removing existing file: {candidate}", flush=True)
                candidate.unlink()
            print(f"[SAVE] writing CATPart: {candidate}", flush=True)
            part_doc.SaveAs(str(candidate))
            print(f"[SAVE] CATPart: {candidate}", flush=True)
            return candidate
        except Exception as exc:
            last_error = exc
            print(f"[WARN] SaveAs failed for {candidate}: {exc}", flush=True)

    raise RuntimeError(f"CATIA SaveAs failed for all output paths: {last_error}")


def create_catia_part(route: dict, output: Path, radius: float, visible: bool, centerline_only: bool,
                      *, allow_constraint_warnings: bool = False) -> Path:
    # Default planner exports require formal acceptance. The manual workbench
    # may explicitly export constraint warnings, while retaining those reports.
    # The engineering UI explicitly permits exporting constraint warnings. Keep
    # the actual reports intact; diagnostics and invalid CAD geometry still fail.
    if route.get("diagnostic_only") or (not allow_constraint_warnings and (
            route.get("formal_valid") is False or route.get("exportable") is False)):
        raise ValueError("diagnostic or non-exportable routes cannot generate CATPart")
    constraint_report = route.get("constraint_report") or {}
    forbidden_failures = constraint_report.get("hard_failures", [])
    if forbidden_failures:
        rules = ", ".join(sorted({str(item["rule"]) for item in forbidden_failures}))
        raise ValueError(f"CATPart export blocked by bend geometry constraints: {rules}")
    route_name = safe_name(route.get("name", "route"))
    segments = route.get("segments") or []
    if route.get("hard_conflicts") or route.get("inter_pipe_conflicts"):
        raise ValueError("routes with hard or inter-pipe conflicts cannot generate CATPart")
    if any(not item.get('valid', False) for item in route.get('double_clamp_reports', [])):
        raise ValueError('routes with invalid double clamps cannot generate CATPart')
    if route.get('protected_waypoint_geometry', {}).get('valid') is False:
        raise ValueError('invalid guardian geometry cannot generate CATPart')
    for key in ("geometry_report", "constraint_report"):
        if key == "constraint_report" and allow_constraint_warnings:
            continue
        report = route.get(key)
        if isinstance(report, dict) and report.get("valid") is False:
            raise ValueError(f"route {key} is invalid; CATPart export is blocked")

    validate_catia_route_geometry(route)
    from pipe_ui.editing import waypoint_report
    if not waypoint_report(route)["valid"]:
        raise ValueError("编辑途径点距离或顺序不符合要求")
    for component in route.get("component_segments", []):
        if component.get("kind") == "hose":
            from pipe_ui.geometry import RouteCurve
            if RouteCurve(component["segments"]).length < 100-1e-6:
                raise ValueError("胶管本体长度不得小于 100 mm")
    win32 = import_catia_client()
    catia = win32.Dispatch("CATIA.Application")
    catia.Visible = bool(visible)
    try_set_attr(catia, "DisplayFileAlerts", False)

    documents = catia.Documents
    part_doc = documents.Add("Part")
    part = part_doc.Part

    hybrid_bodies = part.HybridBodies
    try_set_part_identity(part_doc, part, route_name)
    nodes_body = hybrid_bodies.Add()
    try_set_name(nodes_body, f"{route_name}_nodes")
    curve_body = hybrid_bodies.Add()
    try_set_name(curve_body, f"{route_name}_line_arc_center_curve")

    factory = part.HybridShapeFactory
    print(
        f"[CATIA] route={route.get('name')} "
        f"segments={len(segments)} radius={radius:.2f}"
    )
    components = route.get("component_segments") or []
    if components:
        # main3 clips the original line/arc geometry at exact cumulative
        # distances, so the aluminium core is replaced by three separate
        # sweeps instead of being left as an overlapping full-length tube.
        total_nodes = 0
        for component_index, component in enumerate(components, start=1):
            component_segments = component.get("segments") or []
            if not component_segments:
                continue
            component_kind = safe_name(component.get("kind", "component"))
            component_body = hybrid_bodies.Add()
            body_name = f"{route_name}_{component_kind}_{component_index:02d}"
            try_set_name(component_body, body_name)
            segment_curves, point_cache = create_segment_curves(
                factory,
                part,
                nodes_body,
                component_body,
                body_name,
                component_segments,
            )
            total_nodes += len(point_cache)
            center_curve = create_join_centerline(factory, part, component_body, segment_curves)
            try_set_name(center_curve, f"{body_name}_centerline")
            if not centerline_only:
                create_circular_sweep(
                    part,
                    component_body,
                    center_curve,
                    float(component.get("outer_radius", radius)),
                    body_name,
                    component.get("color"),
                )
            print(
                f"[CATIA] component={component_kind} index={component_index} "
                f"length={float(component.get('length_mm', 0.0)):.2f} mm "
                f"radius={float(component.get('outer_radius', radius)):.2f}"
            )
        print(f"[CATIA] segmented nodes={total_nodes}, components={len(components)}")
        part.Update()
    else:
        segment_curves, point_cache = create_segment_curves(
            factory,
            part,
            nodes_body,
            curve_body,
            route_name,
            segments,
        )
        print(f"[CATIA] nodes={len(point_cache)}, curves={len(segment_curves)}")

        center_curve = create_join_centerline(factory, part, curve_body, segment_curves)
        try_set_name(center_curve, f"{route_name}_line_arc_join")
        print("[CATIA] center curve: joined line + arc segments")

        part.Update()

        if not centerline_only:
            try:
                create_circular_sweep(part, curve_body, center_curve, radius, route_name)
                part.Update()
                print("[CATIA] circular sweep pipe created")
            except Exception as exc:
                raise RuntimeError(
                    f"CATIA circular sweep failed for formally valid route {route_name}; "
                    "the CATPart was not saved"
                ) from exc

    return save_part_document(catia, part_doc, output)


def main() -> None:
    args = parse_args()
    result = load_json(args.input)
    index, route = select_route(result, args)

    output = args.output
    if output is None:
        route_name = safe_name(route.get("name", f"case{index}"))
        output = Path(getattr(settings, "OUTPUT_DIR")) / "catia" / f"{index:02d}_{route_name}.CATPart"

    print("=== Main4: CATIA pipe part export ===")
    print(f"ENGINEERING_RESULT_JSON: {args.input}")
    print(f"selected route: case{index} {route.get('name')}")
    print(f"output: {output}")
    radius = args.radius
    if radius is None:
        radius = float(route.get("core_outer_radius", getattr(settings, "PIPE_RADIUS", 25.0)))
    create_catia_part(route, output, radius, args.visible, args.centerline_only)
    print("=== Done ===")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"[ERROR] {type(exc).__name__}: {exc}", file=sys.stderr)
        raise
