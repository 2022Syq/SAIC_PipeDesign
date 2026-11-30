"""Shared v3 component construction and input checks for planner and workbench."""
from __future__ import annotations

import copy
import math

import numpy as np

import settings


def effective_specs(core_id, cover_id, overrides=None):
    overrides = overrides or {}
    for key, lower in (("bend_angle_minimum", 5.), ("bend_angle_recommended", 10.)):
        value = float(overrides.get(key, lower))
        if not math.isfinite(value) or value < lower:
            raise ValueError(f"{key} 不能低于 SAAA 规定的 {lower:g}°")
    # Editable engineering limits may tighten SAAA hard limits, never lower them.
    hard_floors = {"weld_spacing_minimum": 25., "valve_straight_minimum": 5.,
                   "sleeve_axis_clearance_minimum": 65.}
    back_id = core_id if core_id == "metal_19_05" else cover_id
    if back_id in settings.ALUMINUM_SLEEVE_BACK_LENGTHS:
        hard_floors["sleeve_back_minimum"] = settings.ALUMINUM_SLEEVE_BACK_LENGTHS[back_id][1]
    for key, lower in hard_floors.items():
        if key in overrides and (not math.isfinite(float(overrides[key])) or float(overrides[key]) < lower):
            raise ValueError(f"{key} 不能低于 SAAA 规定下限 {lower:g} mm")
    specs = copy.deepcopy(settings.PIPE_SPECS)
    for spec_id, prefix in ((core_id, "metal"), (cover_id, "hose")):
        if not spec_id:
            continue
        spec = specs[spec_id]
        for key in ("material", "outer_diameter", "inner_diameter", "wall_thickness"):
            if prefix + "_" + key in overrides:
                spec[key] = overrides[prefix + "_" + key]
        try:
            od, inner, wall = (float(spec[k]) for k in
                               ("outer_diameter", "inner_diameter", "wall_thickness"))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"{spec_id} 缺少有效外径、内径或壁厚，不能生成空心管") from exc
        if not all(math.isfinite(v) for v in (od, inner, wall)) or not od > inner > 0 or wall <= 0:
            raise ValueError(f"{spec_id} 要求外径 > 内径 > 0，且壁厚 > 0")
        if abs(od-inner-2*wall) > 1e-6:
            raise ValueError(f"{spec_id} 外径、内径与壁厚矛盾，请修正后生成")
        spec.update(outer_diameter=od, inner_diameter=inner, wall_thickness=wall)
        if prefix == "hose":
            spec.update(minimum_bend_radius=3*od, recommended_bend_radius=3*od)
    tolerance = float(overrides.get("hose_fit_tolerance_mm", 1.0))
    if not math.isfinite(tolerance) or not .1 <= tolerance <= 2.0:
        raise ValueError("胶管形状偏好参考值须在 0.1–2 mm 内")
    return specs


def preflight_config(config):
    from pipe_ui.engineering import COVERS
    for pipe in config.pipes:
        try:
            entries = list(pipe.pipe_segments)
            effective_specs(pipe.pipe_spec, entries[0].get("cover_spec") if entries else COVERS[pipe.pipe_spec],
                            pipe.engineering_parameters)
            for entry in entries:
                configured = float(entry.get("min_length_mm", entry.get("hose_length_requirement_mm", 100)))
                if not math.isfinite(configured) or configured <= 0.:
                    raise ValueError("胶管最小长度设置须为有限正数")
                minimum = max(100., configured)
                length = float(entry.get("hose_length_mm", minimum))
                sleeve = float(entry.get("sleeve_length_mm", 30))
                if not all(math.isfinite(v) for v in (minimum, length, sleeve)) or length + 1e-6 < minimum or sleeve <= 0:
                    raise ValueError("胶管搜索起始长度须达到 100 mm 及配置下限，铝套长度须大于 0")
        except (ValueError, KeyError, TypeError) as exc:
            raise ValueError(f"{pipe.pipe_id}：{exc}") from exc


def _straight_axis(pieces):
    from hose_spline import is_exact_spline
    if not pieces or any(p["type"] != "line" and not is_exact_spline(p) for p in pieces):
        raise ValueError("铝套所在区间不是直线，请调整胶管位置或重新规划")
    start, end = np.asarray(pieces[0]["start"]), np.asarray(pieces[-1]["end"])
    vector = end-start
    length = float(np.linalg.norm(vector))
    if length <= 1e-7:
        raise ValueError("铝套轴线长度为零")
    direction = vector/length
    for piece in pieces:
        if piece["type"] == "spline":
            if any(np.linalg.norm(np.cross(np.asarray(p)-start, direction)) > 1e-8
                   for p in piece["control_points"]):
                raise ValueError("铝套所在样条区间发生弯曲")
            if any(np.dot(np.asarray(b)-a, direction) < -1e-10
                   for a, b in zip(piece["control_points"], piece["control_points"][1:])):
                raise ValueError("共线样条含反向控制段，不能作为直铝套")
        if np.linalg.norm(np.cross(np.asarray(piece["end"])-start, direction)) > 1e-6:
            raise ValueError("铝套所在区间不共线")
        if np.dot(np.asarray(piece["end"])-piece["start"], direction) <= 0:
            raise ValueError("铝套轴线发生反向")
    return {"type": "line", "start": start.tolist(), "end": end.tolist()}


def construct_layout(source_segments, layout, specs, tolerance=1.0, *, unit_tensions=False):
    """Replace only hose curves; preserve fixed metal geometry and immutable fit references."""
    from pipe_ui.geometry import RouteCurve
    from hose_spline import fit_planar_hose
    result = copy.deepcopy(layout)
    source = RouteCurve(source_segments)
    # Reject impossible sleeve intervals before running the more expensive
    # continuous curve fitting/certificates for the hose between them.
    for item in result.get("components", []):
        if item["kind"] == "sleeve":
            _straight_axis(source.clip(item["start_s"], item["end_s"]))
    components, final_segments = [], []
    station = 0.
    for index, raw in enumerate(result.get("components", [])):
        item = copy.deepcopy(raw)
        pieces = source.clip(item["start_s"], item["end_s"])
        spec = specs[item["spec_id"]]
        if item["kind"] == "sleeve":
            pieces = [_straight_axis(pieces)]
        elif item["kind"] == "aluminum":
            pieces = [_straight_axis([p]) if p["type"] == "spline" else p for p in pieces]
        elif item["kind"] == "hose":
            spline, report = fit_planar_hose(pieces, spec["outer_diameter"], tolerance,
                minimum_length=max(100., float(item.get("minimum_length_mm", 100.))), unit_tensions=unit_tensions)
            pieces = [spline]
            item["spline_report"] = report
        length = RouteCurve(pieces).length
        item.update(component_id=item.get("component_id", f"{item['kind']}_{index:02d}"),
                    start_s=station, end_s=station+length, length_mm=length, segments=pieces,
                    outer_radius=spec["outer_diameter"]/2, outer_diameter=spec["outer_diameter"],
                    inner_diameter=spec["inner_diameter"], wall_thickness=spec["wall_thickness"])
        if item["kind"] == "hose":
            item["minimum_bend_radius"] = 3*spec["outer_diameter"]
        components.append(item)
        final_segments.extend(pieces)
        station += length
    # Endpoint tangency of the fitted hose and straight neighbouring sleeves
    # establishes their common plane; check full sleeve endpoints as well.
    from hose_spline import evaluate
    for i, item in enumerate(components):
        if item["kind"] != "hose":
            continue
        if i == 0 or i+1 >= len(components) or any(components[j]["kind"] != "sleeve" for j in (i-1, i+1)):
            raise ValueError("胶管两端必须各有一只直铝套")
        spline = item["segments"][0]
        from hose_spline import derivatives
        for at_end, sleeve_index in ((False, i-1), (True, i+1)):
            axis = components[sleeve_index]["segments"][0]
            direction = np.asarray(axis["end"])-axis["start"]
            tangent = derivatives(spline, 1. if at_end else 0.)[0]
            direction, tangent = direction/np.linalg.norm(direction), tangent/np.linalg.norm(tangent)
            error_deg = math.degrees(math.atan2(np.linalg.norm(np.cross(direction, tangent)), np.dot(direction, tangent)))
            endpoint = axis["start"] if at_end else axis["end"]
            if error_deg > 1e-4 or np.linalg.norm(evaluate(spline, float(at_end))-endpoint) > 1e-5:
                raise ValueError("胶管与铝套端点或切向不连续")
        points = np.asarray([components[i-1]["segments"][0]["start"],
                             components[i-1]["segments"][0]["end"],
                             *[evaluate(spline, t) for t in (.25, .5, .75)],
                             components[i+1]["segments"][0]["start"],
                             components[i+1]["segments"][0]["end"]])
        # Check sleeve endpoints against the same plane whose convex hull
        # continuously encloses the Spline, not a best-fit plane through samples.
        plane = item["spline_report"]["plane"]
        normal = np.asarray(plane["normal"])
        error = float(np.max(np.abs(np.sum((points-np.asarray(plane["origin"]))*normal, axis=1))))
        if error > 1e-6:
            raise ValueError("两只铝套与胶管不能整体共面，固定接口未移动")
        item["spline_report"]["assembly_plane_error_mm"] = error
    result.update(components=components, engineered_segments=final_segments,
                  path_length_mm=station, constraint_version="v3")
    # The fitted curve, not old arc radii, determines hose acceptance.
    result["hard_failures"] = [x for x in result.get("hard_failures", []) if x.get("rule") != "hose_bend_radius"]
    result["valid"] = not result["hard_failures"]
    hose = next((c for c in components if c["kind"] == "hose"), None)
    if hose:
        center = (hose["start_s"]+hose["end_s"])/2
        result.update(position_s_mm=center, position_ratio=center/station,
                      hose_start_s_mm=hose["start_s"], hose_end_s_mm=hose["end_s"])
    return result


def bend_counts(components):
    from main3 import physical_bends
    from hose_spline import derivatives
    metal, hose = 0, 0
    for component in components:
        if component["kind"] == "aluminum":
            metal += len(physical_bends(component["segments"]))
        elif component["kind"] == "hose":
            report = component.get("spline_report", {})
            if "is_straight" in report:
                hose += not report["is_straight"]
            else:
                # Legacy display only: count the component once if it bends.
                hose += any(s["type"] == "arc" or s["type"] == "spline" and
                            np.linalg.norm(np.cross(*derivatives(s, .5))) > 1e-8
                            for s in component["segments"])
    return dict(metal_bend_count=metal, hose_bend_count=int(hose), total_bend_count=metal+int(hose))


def sleeve_checks(components, core_spec):
    """Measure straight metal behind each sleeve, away from its attached hose.

    The sleeve's own length is never counted. Missing adjacent metal is a known
    zero available back length. Stop at the first arc, gap or non-collinear line.
    """
    reports = []
    for index, sleeve in enumerate(components):
        if sleeve.get("kind") != "sleeve":
            continue
        back_length = 0.
        previous_hose = index > 0 and components[index-1].get("kind") == "hose"
        next_hose = index+1 < len(components) and components[index+1].get("kind") == "hose"
        neighbour_index = index+1 if previous_hose else index-1 if next_hose else -1
        axes = sleeve.get("segments") or []
        if (previous_hose != next_hose and len(axes) == 1 and axes[0].get("type") == "line"
                and 0 <= neighbour_index < len(components)
                and components[neighbour_index].get("kind") == "aluminum"):
            axis = axes[0]
            start, end = np.asarray(axis["start"], float), np.asarray(axis["end"], float)
            vector = end-start
            length = float(np.linalg.norm(vector))
            if length > 1e-8:
                direction = vector/length
                boundary = end if previous_hose else start
                pieces = components[neighbour_index].get("segments") or []
                for segment in pieces if previous_hose else reversed(pieces):
                    if segment.get("type") != "line":
                        break
                    a, b = np.asarray(segment["start"], float), np.asarray(segment["end"], float)
                    contact = a if previous_hose else b
                    if (np.linalg.norm(contact-boundary) > 1e-6
                            or np.linalg.norm(np.cross(a-start, direction)) > 1e-6
                            or np.linalg.norm(np.cross(b-start, direction)) > 1e-6
                            or np.dot(b-a, direction) <= 0.):
                        break
                    back_length += float(np.linalg.norm(b-a))
                    boundary = b if previous_hose else a
        reports.append({"spec": core_spec if core_spec == "metal_19_05" else sleeve.get("spec_id"),
                        "start_s": float(sleeve["start_s"]), "end_s": float(sleeve["end_s"]),
                        "back_length": back_length})
    return reports
