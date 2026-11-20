# -*- coding: utf-8 -*-
"""
Create a CATIA CATPart from a main3 engineered pipe route.

Metal uses exact line/arc geometry; v3 hoses use one native CATIA Connect Curve.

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
    routes = result.get("routes") or ([result] if result.get("segments") else [])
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
    if segment.get("type") == "spline":
        from hose_spline import derivatives
        return vec_unit(derivatives(segment, 0.)[0]), vec_unit(derivatives(segment, 1.)[0])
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
        if segment_type not in {"line", "arc", "spline"}:
            raise ValueError(f"Route {route_name} segment {index + 1} is not a line or true arc.")
        if segment_type == "spline":
            from catia_v3 import native_connect_definition
            native_connect_definition(segment)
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
    if route.get("clamp_segments"):
        from clamp_geometry import clamp_segment_report, has_clamp_materials
        if not has_clamp_materials(route):
            raise ValueError("卡扣缺少最终材料组件和中心线，无法导出 CATPart")
        checked = clamp_segment_report(segments, route["clamp_segments"], route.get("component_segments"))
        if not checked["valid"]:
            raise ValueError("卡扣未按序完整穿过金属直线，无法导出 CATPart")

    try:
        maximum_angle = float(route.get(
            "physical_max_bend_angle_deg",
            getattr(settings, "ENGINEERING_PHYSICAL_MAX_BEND_ANGLE_DEG", 90.0),
        ))
    except (TypeError, ValueError) as exc:
        raise ValueError("CATPart export requires a finite physical bend-angle limit.") from exc
    if not math.isfinite(maximum_angle) or not 0.0 < maximum_angle < 180.0:
        raise ValueError("CATPart export requires a physical bend-angle limit between 0 and 180 degrees.")
    components = route.get("component_segments") or []
    metal_groups = [component for component in components if component.get("kind") == "aluminum"] if components else [{"segments": segments}]
    excessive = [angle for component in metal_groups for angle in physical_bend_angles(component.get("segments", [])) if angle > maximum_angle + 1e-6]
    if excessive:
        raise ValueError(
            f"CATPart export blocked: complete bend angle {max(excessive):.3f}° "
            f"exceeds the {maximum_angle:.3f}° limit."
        )
    metal_minimum_angle = float(route.get("engineering_parameters", {}).get("bend_angle_minimum",
                               getattr(settings, "BEND_ANGLE_MINIMUM_DEG", 5.0)))
    if not math.isfinite(metal_minimum_angle) or metal_minimum_angle < 5.:
        raise ValueError("CATPart export requires a metal bend-angle hard minimum of at least 5 degrees")
    if any(angle < metal_minimum_angle-1e-6 for component in metal_groups
           for angle in physical_bend_angles(component.get("segments", []))):
        raise ValueError(f"CATPart export blocked: metal bend angle is below {metal_minimum_angle:g} degrees")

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
        if route.get("constraint_version") != "v3":
            raise ValueError("旧版胶管必须明确转换并复核为 v3 连接曲线后导出")
    if route.get("constraint_version") == "v3":
        validate_v3_components(route)


def configured_hoses(route: dict) -> list[tuple[dict, float]]:
    """Match hose entries in station order with the length floor of each final hose."""
    from pipe_ui.geometry import RouteCurve
    components = [c for c in route.get("component_segments", []) if c.get("kind") == "hose"]
    entries = list(route.get("pipe_segments") or [])
    if entries and len(entries) != len(components):
        raise ValueError("v3 configured hose entries and final hose components disagree")
    if len(entries) > 1:
        total = RouteCurve(route["segments"]).length
        entries.sort(key=lambda e: float(e.get("position_s_mm", float(e.get("position_ratio", .5))*total)))
    result = []
    for index, component in enumerate(components):
        entry = entries[index] if entries else {}
        floors = [float(component.get("minimum_length_mm", 100.)),
                  float(entry.get("min_length_mm", entry.get("hose_length_requirement_mm", 100.)))]
        if any(not math.isfinite(value) or value <= 0 for value in floors):
            raise ValueError("胶管配置最小长度必须为有效正数")
        result.append((entry, max(100., *floors)))
    return result


def validate_v3_components(route: dict) -> None:
    """Recompute new hard requirements rather than trusting saved valid flags."""
    from catia_v3 import component_dimensions, native_connect_definition
    from hose_spline import validate_spline, hose_length_report
    from pipe_ui.geometry import RouteCurve
    components = route.get("component_segments") or []
    if not components:
        raise ValueError("v3 CATIA export requires final material components")
    flattened = [segment for component in components for segment in component.get("segments", [])]
    validate_centerline_segments(flattened, route_name=str(route.get("name", "route")))
    if flattened != route.get("segments"):
        raise ValueError("v3 route and component centerline geometry disagree")
    for key, actual in (("start", flattened[0]["start"]), ("goal", flattened[-1]["end"])):
        if route.get(key) is not None:
            fixed = route[key]
            if len(fixed) != 3 or any(not math.isfinite(float(value)) for value in fixed) or math.dist(fixed, actual) > 1e-3:
                raise ValueError(f"v3 final centerline does not preserve the finite fixed {key}")
    hoses = iter(configured_hoses(route))
    station = 0.
    for i, component in enumerate(components):
        if component.get("kind") not in {"aluminum", "sleeve", "hose"}:
            raise ValueError("v3 final component has an unknown material kind")
        dimensions = component_dimensions(component, route)
        prefix = "metal" if component.get("kind") == "aluminum" else "hose"
        overrides = route.get("engineering_parameters") or {}
        for key, value in dimensions.items():
            if f"{prefix}_{key}" in overrides:
                configured = float(overrides[f"{prefix}_{key}"])
                if not math.isfinite(configured) or abs(configured-value) > 1e-6:
                    raise ValueError(f"v3 final component {key} disagrees with the finite engineering override")
        pieces = component.get("segments") or []
        actual_length = RouteCurve(pieces).length
        for key, actual in (("length_mm", actual_length), ("start_s", station), ("end_s", station+actual_length)):
            if key in component:
                declared = float(component[key])
                if not math.isfinite(declared) or abs(declared-actual) > 1e-5:
                    raise ValueError(f"v3 component {key} disagrees with its actual geometry")
        station += actual_length
        if component.get("kind") == "sleeve" and (len(pieces) != 1 or pieces[0].get("type") != "line"):
            raise ValueError("铝套必须是单一直线轴线")
        if component.get("kind") != "hose":
            continue
        if len(pieces) != 1 or pieces[0].get("type") != "spline":
            raise ValueError("每段胶管必须使用可精确生成单条 CATIA 连接曲线的样条几何")
        segment = pieces[0]
        entry, minimum_length = next(hoses)
        if entry.get("cover_spec") is not None and entry["cover_spec"] != component.get("spec_id"):
            raise ValueError("v3 configured hose spec and final component disagree")
        native_connect_definition(segment)
        report = validate_spline(segment, dimensions["outer_diameter"])
        if not report["valid"]:
            raise ValueError(f"CATIA hose validation failed: {report.get('failure_reason')}")
        if not hose_length_report(segment, minimum_length)["valid"]:
            raise ValueError(f"胶管本体真实弧长须严格大于 100 mm 且达到配置下限 {minimum_length:g} mm")
        hose_export_tolerance(route, segment)
        if i == 0 or i + 1 == len(components) or any(components[j].get("kind") != "sleeve" for j in (i-1, i+1)):
            raise ValueError("胶管两端必须各有一只直铝套")
        plane = report["plane"]
        sleeve_length = float(entry.get("sleeve_length_mm", getattr(settings, "DEFAULT_ALUMINUM_SLEEVE_LENGTH_MM", 30.)))
        if not math.isfinite(sleeve_length) or sleeve_length <= 0:
            raise ValueError("铝套配置长度必须为有效正数")
        for sleeve in (components[i-1], components[i+1]):
            if abs(RouteCurve(sleeve["segments"]).length-sleeve_length) > 1e-5:
                raise ValueError("直铝套实际长度与配置长度不一致")
            if component_dimensions(sleeve, route) != dimensions:
                raise ValueError("铝套的外径、内径和壁厚须与相邻胶管相同")
            for piece in sleeve["segments"]:
                for point in (piece["start"], piece["end"]):
                    if abs(vec_dot(vector(plane["origin"], point), plane["normal"])) > 1e-6:
                        raise ValueError("两只铝套与整条胶管必须共面")
    sleeve_back_reports(route)


def sleeve_back_reports(route: dict) -> list[dict]:
    """Measure actual final metal geometry; never trust saved back-length values."""
    from pipe_ui.geometry import RouteCurve
    from v3_geometry import sleeve_checks
    components = []
    station = 0.
    for component in route.get("component_segments", []):
        length = RouteCurve(component["segments"]).length
        components.append({**component, "start_s": station, "end_s": station+length})
        station += length
    core_spec = route.get("core_spec") or route.get("active_pipe_spec") or next(
        (c.get("spec_id") for c in components if c.get("kind") == "aluminum"), None)
    overrides = route.get("engineering_parameters") or {}
    reports = []
    for measured in sleeve_checks(components, core_spec):
        defaults = getattr(settings, "ALUMINUM_SLEEVE_BACK_LENGTHS", {}).get(measured["spec"])
        if defaults is None:
            raise ValueError(f"铝套背长缺少对应 SAAA 极限：{measured['spec']}")
        recommended = float(overrides.get("sleeve_back_recommended", defaults[0]))
        minimum = float(overrides.get("sleeve_back_minimum", defaults[1]))
        if not all(math.isfinite(v) for v in (minimum, recommended)) or not 0 < minimum <= recommended:
            raise ValueError("铝套背长极限/推荐值必须为有限正数，且推荐值不低于极限")
        actual = measured["back_length"]
        status = "hard_failure" if actual+1e-6 < minimum else "warning" if actual+1e-6 < recommended else "passed"
        reports.append({**measured, "minimum_mm": minimum, "recommended_mm": recommended,
                        "status": status, "method": "final_component_collinear_metal_length"})
        if status == "hard_failure":
            raise ValueError(f"铝套背部实际直线 {actual:.6g} mm 小于极限 {minimum:g} mm")
    return reports


def hose_export_tolerance(route: dict, segment: dict) -> float:
    value = float(route.get("engineering_parameters", {}).get("hose_fit_tolerance_mm",
                  segment.get("fit_report", {}).get("tolerance_mm", 1.)))
    if not math.isfinite(value) or not .1 <= value <= 2.:
        raise ValueError("胶管形状偏好参考值须在 0.1–2 mm 内")
    return value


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
        elif seg_type == "spline":
            raise ValueError("胶管连接曲线须在两条实际铝套轴线创建后构造")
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


def try_set_attr(obj, attr_name: str, value) -> bool:
    try:
        setattr(obj, attr_name, value)
        return True
    except Exception:
        return False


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
    if route.get("constraint_version") != "v3":
        raise ValueError("旧版工程须明确转换并完成 v3 复核后才能正式生成 CATPart")
    if route.get("constraint_version") == "v3" and not (
            route.get("ui_environment_checked") is True or route.get("environment_checked") is True):
        raise ValueError("v3 CATIA export requires completed final-geometry environment validation")
    from pipe_ui.editing import waypoint_report
    if not waypoint_report(route)["valid"]:
        raise ValueError("编辑途径点距离或顺序不符合要求")
    win32 = import_catia_client()
    catia = win32.Dispatch("CATIA.Application")
    catia.Visible = bool(visible)
    try_set_attr(catia, "DisplayFileAlerts", False)

    documents = catia.Documents
    part_doc = documents.Add("Part")
    part = part_doc.Part

    from catia_v3 import (audit_native_readback, component_dimensions, curvature_with_control_uncertainty,
                          create_hollow_rib, measure_hollow_body, create_native_connect,
                          validate_native_connect)
    hybrid_bodies = part.HybridBodies
    try_set_part_identity(part_doc, part, route_name)
    nodes_body = hybrid_bodies.Add()
    try_set_name(nodes_body, f"{route_name}_nodes")
    curve_body = hybrid_bodies.Add()
    try_set_name(curve_body, f"{route_name}_center_curves")

    factory = part.HybridShapeFactory
    print(
        f"[CATIA] route={route.get('name')} "
        f"segments={len(segments)} radius={radius:.2f}"
    )
    components = route.get("component_segments") or [{"kind": "aluminum", "segments": segments,
                                                       "spec_id": route.get("core_spec"), "outer_radius": radius}]
    built, named_connects = [], []
    for component_index, component in enumerate(components, start=1):
        component_segments = component.get("segments") or []
        if not component_segments:
            raise ValueError("Cannot export an empty material component")
        body_name = f"{route_name}_{safe_name(component.get('kind', 'component'))}_{component_index:02d}"
        component_body = hybrid_bodies.Add()
        component_body.Name = body_name
        center_curve = None
        if component.get("kind") != "hose":
            curves, _ = create_segment_curves(factory, part, nodes_body, component_body,
                                              body_name, component_segments)
            center_curve = create_join_centerline(factory, part, component_body, curves)
            center_curve.Name = f"{body_name}_centerline"
        built.append((component, body_name, center_curve, component_body))
    # Both real sleeve axes must exist before creating their associative Connect.
    connect_features = {}
    for i, (component, body_name, center_curve, component_body) in enumerate(built):
        if component.get("kind") != "hose":
            continue
        center_curve = create_native_connect(factory, part, nodes_body, component_body,
            component["segments"][0], f"{body_name}_ConnectCurve", built[i-1][2], built[i+1][2])
        built[i] = (component, body_name, center_curve, component_body)
        name = str(center_curve.Name)
        named_connects.append((name, component["segments"][0]))
        connect_features[name] = validate_native_connect(part, center_curve, built[i-1][2], built[i+1][2])
    part.Update()

    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    audit = {"status": "in_progress", "constraint_version": route.get("constraint_version", "legacy"),
             "engineer_acceptance": "pending", "native_connects": [], "hollow_components": [],
             "sleeve_back_checks": sleeve_back_reports(route)}
    output.with_suffix(".v3_audit.json").write_text(json.dumps(audit, ensure_ascii=False, indent=2), encoding="utf-8")
    try:
        config = catia.SystemConfiguration
        audit["catia_environment"] = {"version": int(config.Version), "release": int(config.Release),
                                      "service_pack": int(config.ServicePack), "operating_system": str(config.OperatingSystem),
                                      "authorized_products": {name: bool(config.IsProductAuthorized(name))
                                                              for name in ("GSD.prd", "GSO.prd", "PDG.prd", "SPA.prd", "MD2.slt")},
                                      "required_feature_execution": "native_Connect_G1_and_PartDesign_Rib"}
    except Exception as exc:
        audit["catia_environment"] = {"status": "unknown", "reason": str(exc)}
    if named_connects:
        iges_path = output.with_suffix(".centerlines.igs")
        part_doc.ExportData(str(iges_path), "igs")
        audit["native_connects"] = audit_native_readback(iges_path, named_connects)
        from hose_spline import make_segment, validate_spline, deviation_report, hose_length_report
        for (name, segment), report, (_, minimum) in zip(named_connects, audit["native_connects"], configured_hoses(route)):
            report.update(connect_features[name])
            component = next(item[0] for item in built if str(item[2].Name) == name)
            readback = make_segment(report["readback_control_points"], plane=segment.get("plane"))
            geometry_report = validate_spline(readback, component_dimensions(component, route)["outer_diameter"],
                                              plane_tolerance=2e-5)
            rounding = report["serialization_rounding_bound_mm"]
            length = hose_length_report(readback, minimum, control_error_mm=rounding)
            curvature = curvature_with_control_uncertainty(readback,
                component_dimensions(component, route)["outer_diameter"], rounding)
            reference = segment.get("reference_segments")
            if reference:
                tolerance = hose_export_tolerance(route, segment)
                fit_report = deviation_report([readback], reference, tolerance)
                fit_report["max_deviation_upper_mm"] += rounding
                fit_report["measurement_error_mm"] += rounding
                fit_report.pop("valid")
                fit_report["within_shape_preference"] = fit_report["max_deviation_upper_mm"] <= tolerance
                report["final_deviation"] = fit_report
            report.update(geometry=geometry_report, curvature=curvature, final_length=length,
                          nominal_is_straight=validate_spline(segment, component_dimensions(component, route)["outer_diameter"])["is_straight"])
            if not geometry_report["valid"] or not curvature["valid"] or not length["valid"]:
                raise RuntimeError(f"CATIA Connect Curve readback failed final constraints: {name}")
    bodies = []
    if not centerline_only:
        for component, body_name, center_curve, component_body in built:
            dimensions = component_dimensions(component, route)
            first = component["segments"][0]
            body, rib, sketch = create_hollow_rib(part, center_curve, first["start"],
                                                  segment_tangents(first)[0], dimensions, body_name)
            report = measure_hollow_body(part_doc, part, body, center_curve, dimensions)
            audit["hollow_components"].append(report)
            bodies.append((body.Name, center_curve.Name, component_body.Name, dimensions))
            selection = part_doc.Selection
            selection.Clear()
            selection.Add(sketch)
            selection.Add(component_body)
            selection.VisProperties.SetShow(1)
            selection.Clear()
            color = str(component.get("color") or "").lstrip("#")
            if len(color) == 6:
                selection.Add(body)
                selection.VisProperties.SetRealColor(*(int(color[j:j+2],16) for j in (0,2,4)), 1)
                selection.Clear()
    part.Update()
    connect_groups = {name: str(next(item[3].Name for item in built if str(item[2].Name) == name))
                      for name, _ in named_connects}
    connect_axes = {str(curve.Name): [(str(built[j][3].Name), str(built[j][2].Name)) for j in (i-1, i+1)]
                    for i, (component, _, curve, _) in enumerate(built) if component.get("kind") == "hose"}
    saved = save_part_document(catia, part_doc, output)
    # Reopen only our generated document; never close or save unrelated models.
    part_doc.Close()
    reopened = documents.Open(str(saved))
    reopened.Part.Update()
    for body_name, curve_name, group_name, dimensions in bodies:
        body = reopened.Part.Bodies.Item(body_name)
        curve = reopened.Part.HybridBodies.Item(group_name).HybridShapes.Item(curve_name)
        measure_hollow_body(reopened, reopened.Part, body, curve, dimensions)
    for name, axis_names in connect_axes.items():
        curve = reopened.Part.HybridBodies.Item(connect_groups[name]).HybridShapes.Item(name)
        axes = [reopened.Part.HybridBodies.Item(group).HybridShapes.Item(axis) for group, axis in axis_names]
        checked = validate_native_connect(reopened.Part, curve, *axes)
        report = next(r for r in audit["native_connects"] if r["feature"] == name)
        report["saved_reopened_feature"] = checked
    if named_connects:
        selection = reopened.Selection
        selection.Clear()
        for body_name, _, _, _ in bodies:
            selection.Add(reopened.Part.Bodies.Item(body_name))
        if bodies:
            selection.VisProperties.SetShow(1)
        selection.Clear()
        for group_name in connect_groups.values():
            selection.Add(reopened.Part.HybridBodies.Item(group_name))
        for name, _ in named_connects:
            selection.Add(reopened.Part.HybridBodies.Item(connect_groups[name]).HybridShapes.Item(name))
        selection.VisProperties.SetShow(0)
        selection.Clear()
        reopened_iges = saved.with_suffix(".reopened_centerlines.igs")
        reopened.ExportData(str(reopened_iges), "igs")
        reopened_reports = audit_native_readback(reopened_iges, named_connects)
        for original, check in zip(audit["native_connects"], reopened_reports):
            if original["readback_control_points"] != check["readback_control_points"]:
                raise RuntimeError("Connect Curve control net changed during CATPart save/reopen")
            original["saved_reopened_control_net_identical"] = True
        for group_name in connect_groups.values():
            selection.Add(reopened.Part.HybridBodies.Item(group_name))
        selection.VisProperties.SetShow(1)
        selection.Clear()
        for body_name, _, _, _ in bodies:
            selection.Add(reopened.Part.Bodies.Item(body_name))
        if bodies:
            selection.VisProperties.SetShow(0)
        selection.Clear()
        reopened.Save()
    audit.update(status="passed", saved_reopened=True, saved_path=str(saved))
    saved.with_suffix(".v3_audit.json").write_text(json.dumps(audit, ensure_ascii=False, indent=2), encoding="utf-8")
    return saved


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
