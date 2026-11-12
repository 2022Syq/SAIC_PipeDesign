"""Persistent positional waypoints and bounded local, manufacturing-aware repair."""
from __future__ import annotations

import copy
import json
import math
import uuid

import numpy as np

from .geometry import RouteCurve, deformation, fit_deformation, point_distance, unit

DEFAULTS = {"tolerance_mm": 0.1, "influence_mm": 200.0, "max_deviation_mm": 10.0}


def edit_settings(values=None):
    result = {**DEFAULTS, **(values or {})}
    for key in DEFAULTS:
        value = float(result[key])
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} 必须为正的有限数")
        result[key] = value
    if not 30 <= result["influence_mm"] <= 2000:
        raise ValueError("局部影响范围必须在 30–2000 mm 内")
    return {key: result[key] for key in DEFAULTS}


def project_exact(curve, point):
    """Nearest station on analytic lines/arcs, not the display polyline."""
    point = np.asarray(point, dtype=float)
    best = (float("inf"), 0.0)
    for i, p in enumerate(curve.pieces):
        if p.kind == "line":
            s = float(np.clip(np.dot(point-p.start, p.direction), 0, p.length))
        elif p.kind == "arc":
            v = point-p.center
            angle = math.atan2(np.dot(v, p.v), np.dot(v, p.u)) % (2*math.pi)
            s = float(np.clip(angle, 0, p.angle)*p.radius)
        elif p.kind == "spline":
            from hose_spline import project_point, arc_length
            error, parameter = project_point(p.segment, point)
            item = (error, float(curve.marks[i]+arc_length(p.segment, 0., parameter)))
            if item < best:
                best = item
            continue
        else:
            raise ValueError("编辑途径点需要真实直线/圆弧")
        for distance in (0., s, p.length):
            item = (float(np.linalg.norm(point-p.at(distance)[0])), float(curve.marks[i]+distance))
            if item < best:
                best = item
    return best


def waypoint_report(route):
    curve = RouteCurve(route["segments"])
    tolerance = edit_settings(route.get("edit_settings"))["tolerance_mm"]
    rows = []
    previous = -1.
    for item in route.get("editor_waypoints", []):
        error, station = project_exact(curve, item["point"])
        rows.append({"id": item["id"], "distance_mm": error, "station": station,
                     "valid": error <= tolerance+1e-7 and station > previous+1e-6})
        previous = station
    return {"valid": all(r["valid"] for r in rows), "tolerance_mm": tolerance, "points": rows}


def merged_intervals(intervals):
    result = []
    for low, high in sorted(intervals):
        if result and low <= result[-1][1]+1e-7:
            result[-1][1] = max(high, result[-1][1])
        else:
            result.append([low, high])
    return result


def kernel(s, center, low, high):
    if s <= low or s >= high:
        return 0., 0.
    span = center-low if s <= center else high-center
    t = abs(s-center)/span
    return 1-10*t**3+15*t**4-6*t**5, -30*t*t*(1-t)**2*(-1 if s <= center else 1)/span


def apply_waypoints(route, pipe, edit):
    from .engineering import fixed_intervals
    result = copy.deepcopy(route)
    options = edit_settings(edit.get("settings", route.get("edit_settings")))
    curve = RouteCurve(route["segments"], fixed_intervals(route, pipe))
    existing = {item["id"]: copy.deepcopy(item) for item in route.get("editor_waypoints", [])}
    removed = set(edit.get("remove_ids", []))
    if removed-set(existing):
        raise ValueError("要删除的途径点不存在")
    for key in removed:
        del existing[key]
    targets = []
    for raw in edit.get("points", []):
        key = str(raw.get("id") or uuid.uuid4().hex)
        station = float(raw["station"])
        point = np.asarray(raw["point"], dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all() or not math.isfinite(station):
            raise ValueError("途径点坐标与位置必须为有限 XYZ 数值")
        if not 0 < station < curve.length:
            raise ValueError("途径点超出路线")
        if np.linalg.norm(point-curve.at(station)[0]) > 500:
            raise ValueError("本轮单点位移不得超过 500 mm")
        low, high, _ = deformation(curve, station, [0,0,0], options["influence_mm"])
        existing[key] = {"id": key, "point": point.tolist(), "station": station}
        targets.append((key, station, low, high))
    regions = merged_intervals([(a,b) for _,_,a,b in targets])
    # Preserve earlier positional points inside the new deformation too. Unlike
    # GUADIAN they impose no fixed straight bridge or tangent direction.
    active = {key for key, *_ in targets}
    for key, item in existing.items():
        if key in active:
            continue
        _, station = project_exact(curve, item["point"])
        item["station"] = station
        if any(a < station < b for a,b in regions):
            low, high, _ = deformation(curve, station, [0,0,0], options["influence_mm"])
            region = next((a,b) for a,b in regions if a < station < b)
            targets.append((key, station, max(low,region[0]), min(high,region[1])))
    segments = []
    rebuilt_regions = []
    cursor = 0.
    for low, high in regions:
        local = [t for t in targets if low < t[1] < high]
        marks = [t[1] for t in local]
        if any(b-a < .01 for a,b in zip(sorted(marks), sorted(marks)[1:])):
            raise ValueError("两个编辑途径点过近，请移动已有点而非重复新增")
        matrix = np.array([[kernel(s, center, a, b)[0] for _,center,a,b in local] for s in marks])
        offsets = np.array([np.array(existing[key]["point"])-curve.at(s)[0] for key,s,_,_ in local])
        if np.linalg.cond(matrix) > 1e10:
            raise ValueError("途径点过密，请合并相邻点或缩小影响范围")
        weights = np.linalg.solve(matrix, offsets)

        def evaluate(s):
            values = np.array([kernel(s,center,a,b) for _,center,a,b in local])
            p,t = curve.at(s)
            return p+values[:,0]@weights, unit(t+values[:,1]@weights)

        fitted, _ = fit_deformation(curve, low, high, evaluate, marks, tolerance=min(.1, options["tolerance_mm"]/4))
        local_curve = RouteCurve(fitted)
        prefix_length = sum(p.length for p in RouteCurve(curve.clip(0,low)).pieces) if low else 0.
        suffix_length = curve.length-high
        segments.extend(curve.clip(cursor, low))
        local_segments = local_curve.clip(prefix_length, local_curve.length-suffix_length)
        rebuilt_low = RouteCurve(segments).length if segments else 0.
        segments.extend(local_segments)
        rebuilt_regions.append([rebuilt_low, rebuilt_low+RouteCurve(local_segments).length])
        cursor = high
    if regions:
        segments.extend(curve.clip(cursor, curve.length))
        result["segments"] = segments
    result["editor_waypoints"] = sorted(existing.values(), key=lambda p:p["station"])
    result["edit_settings"] = options
    result.pop("optimization_report", None)
    report = waypoint_report(result)
    if not report["valid"]:
        raise ValueError("局部重建未满足途径点容差或顺序，原路线已保留")
    for point, check in zip(result["editor_waypoints"], report["points"]):
        point["station"] = check["station"]
    result["editor_waypoint_report"] = report
    if regions:
        result["editor_edit"] = {"method": "batch_positional_waypoints", "source_intervals_mm": regions,
                                 "intervals_mm": rebuilt_regions, "influence_mm": options["influence_mm"]}
    return result


def bounded_deviation(candidate, original, limit):
    """Conservative symmetric distance bound using 1-Lipschitz distance.

    An interval is accepted only when endpoint/midpoint distances plus the
    remaining arc length certify the bound. Borderline intervals are rejected.
    """
    maximum = 0.
    for source, target in ((candidate,original),(original,candidate)):
        for piece in source.pieces:
            stack = [(0.,piece.length)]
            while stack:
                a,b = stack.pop()
                errors = [point_distance(piece.at(s)[0], target.pieces) for s in (a,(a+b)/2,b)]
                maximum = max(maximum,max(errors))
                if max(errors) > limit+1e-8:
                    return False, maximum
                if max(errors)+(b-a)/4 <= limit+1e-8:
                    continue
                if b-a < .01:
                    return False, maximum
                stack.extend([(a,(a+b)/2),((a+b)/2,b)])
    return True, maximum


PATH_WARNING_RULES = {
    "bend_radius", "uniform_bend_radius", "bend_angle", "bend_angle_maximum", "bend_spacing",
    "weld_point_projection", "weld_spacing", "valve_seat_projection",
    "valve_straight", "aluminum_sleeve_back_length", "aluminum_sleeve_axis_clearance",
    "hose_bend_radius", "hose_position_auto_shifted",
}


def _path_warnings(route):
    return [item for item in route.get("constraint_report", {}).get("warnings", [])
            if item.get("rule") in PATH_WARNING_RULES]


def _path_hard_failures(route):
    return [item for item in route.get("constraint_report", {}).get("hard_failures", [])
            if item.get("rule") in PATH_WARNING_RULES]


def _path_issues(route):
    return _path_hard_failures(route)+_path_warnings(route)


def _warning_penalty(route):
    """Prefer candidate geometry closer to recommendations when counts tie."""
    penalty = 0.
    for item in route.get("constraint_report", {}).get("warnings", []):
        if item.get("rule") not in PATH_WARNING_RULES:
            continue
        for actual_key, recommended_key in (("actual_deg", "recommended_deg"),
                                             ("actual_mm", "recommended_mm")):
            actual, recommended = item.get(actual_key), item.get(recommended_key)
            if actual is not None and recommended is not None:
                scale = max(abs(float(recommended)), 1.)
                penalty += max(0., float(recommended)-float(actual))/scale
                break
    return penalty


def _optimization_bounds(curve, station, influence, fixed):
    left, right = curve.limits()
    low, high = max(left, station-influence), min(right, station+influence)
    if not station-low > 5 or not high-station > 5:
        raise ValueError("途径点过于靠近端点或固定区域")
    for start, end in fixed:
        if start-1e-6 <= station <= end+1e-6:
            raise ValueError("途径点落在 GUADIAN 固定区内")
        if end < station:
            low = max(low, end)
        elif start > station:
            high = min(high, start)
    for index, piece in enumerate(curve.pieces):
        if piece.kind != "spline":
            continue
        start, end = float(curve.marks[index]), float(curve.marks[index+1])
        if start-1e-6 <= station <= end+1e-6:
            raise ValueError("途径点落在不可重建的样条段内")
        if end < station:
            low = max(low, end)
        elif start > station:
            high = min(high, start)
    if station-low <= 5 or high-station <= 5:
        raise ValueError("途径点过于靠近端点或固定区域")
    return low, high


def _optimization_stages(requested, route_length):
    """Try engineer settings first, then bounded relaxations of those preferences."""
    levels = [
        (requested["tolerance_mm"], requested["max_deviation_mm"], requested["influence_mm"]),
        (max(requested["tolerance_mm"], 0.5), max(requested["max_deviation_mm"], 15.),
         min(route_length, max(requested["influence_mm"], 400.))),
        (max(requested["tolerance_mm"], 1.), max(requested["max_deviation_mm"], 25.),
         min(route_length, max(requested["influence_mm"], 800.))),
        (max(requested["tolerance_mm"], 2.), max(requested["max_deviation_mm"], 40.),
         max(requested["influence_mm"], route_length)),
        (max(requested["tolerance_mm"], 5.), max(requested["max_deviation_mm"], 40.),
         max(requested["influence_mm"], route_length)),
    ]
    result = []
    seen = set()
    for tolerance, deviation, influence in levels:
        values = {"tolerance_mm": float(tolerance), "max_deviation_mm": float(deviation),
                  "influence_mm": float(influence)}
        identity = tuple(values[key] for key in ("tolerance_mm", "max_deviation_mm", "influence_mm"))
        if identity not in seen:
            seen.add(identity)
            result.append(values)
    return result


def optimize_route(route, pipe, model, all_routes, config, options, cancelled, progress):
    """Search local geometry first, then widen engineer-set preferences if warnings remain."""
    from main3 import build_line_arc_route, physical_bends, rdp, active_constraint_profile
    from .engineering import fixed_intervals, refresh_route, hose_entry, check_pairs, warnings_for
    if model is None:
        raise ValueError("缺少环境校核数据，请打开包含规划空间的完整工程")
    requested = edit_settings(options)
    if not route.get("editor_waypoints"):
        raise ValueError("请先应用微调，生成编辑途径点")
    fixed = fixed_intervals(route, pipe)
    source = RouteCurve(route["segments"], fixed)
    stages = _optimization_stages(requested, source.length)
    profile = active_constraint_profile(pipe.pipe_spec, pipe.planning_radius, route.get("pipe_segments"),
                                        pipe.engineering_parameters)
    baseline_warning_count = len(warnings_for(route))
    best = None
    attempts = 0
    reasons = []

    for stage_index, stage in enumerate(stages):
        if cancelled():
            raise ValueError("已取消局部优化，原路线与草稿保留")
        bounds = []
        try:
            for point in route["editor_waypoints"]:
                _, station = project_exact(source, point["point"])
                low, high = _optimization_bounds(source, station, stage["influence_mm"], fixed)
                previous = route.get("editor_edit", {})
                if stage_index == 0 and previous.get("influence_mm") == requested["influence_mm"]:
                    prior = next((interval for interval in previous.get("intervals_mm", [])
                                  if interval[0] < station < interval[1]), None)
                    if prior:
                        low, high = prior
                bounds.append([low, high])
            bounds = merged_intervals(bounds)
            outside = [segment for a, b in zip([0.]+[b for a, b in bounds],
                                               [a for a, b in bounds]+[source.length])
                       for segment in source.clip(a, b)]
            outside_radii = [segment["radius"] for segment in outside if segment["type"] == "arc"]
            radius = float(outside_radii[0] if outside_radii else profile["minimum_bend_radius"])
            if any(abs(value-radius) > 1e-4 for value in outside_radii):
                reasons.append("局部范围外已存在不统一的弯曲半径")
                continue
        except ValueError as exc:
            reasons.append(str(exc))
            continue

        beams = [([], 0., 0)]
        stage_attempts = 0
        for region_index, (low, high) in enumerate(bounds):
            original = RouteCurve(source.clip(low, high))
            start, tangent_start = source.at(low)
            end, tangent_end = source.at(high)
            targets = [point for point in route["editor_waypoints"]
                       if low < project_exact(source, point["point"])[1] < high]
            samples = np.array([source.at(station)[0]
                                for station in np.linspace(low, high, max(5, math.ceil((high-low)/10)+1))])
            candidates, seen = [], set()
            for simplify in (1., 3., 6., 10., 20.):
                guide = rdp(samples, simplify)
                for anchor in (max(15., radius*2), max(25., (high-low)*.15), (high-low)*.35):
                    shifts = [np.zeros(3), *[np.eye(3)[axis]*sign*stage["max_deviation_mm"]*.5
                                             for axis in range(3) for sign in (-1, 1)]]
                    for shift in shifts:
                        if cancelled():
                            raise ValueError("已取消局部优化，原路线与草稿保留")
                        attempts += 1
                        stage_attempts += 1
                        progress(f"局部优化：偏好方案 {stage_index+1}/{len(stages)}，区域 {region_index+1}/{len(bounds)}，已检查 {stage_attempts} 个候选")
                        controls = np.vstack([start, start+tangent_start*anchor, guide[1:-1]+shift,
                                              end-tangent_end*anchor, end])
                        try:
                            built = build_line_arc_route(controls, radius, 90., 4.,
                                180.-profile["bend_angle_maximum"], minimum_straight_mm=profile["straight_minimum"])
                            if not built["corner_angle_valid"]:
                                continue
                            local = RouteCurve(built["segments"])
                            if any(point_distance(np.asarray(point["point"]), local.pieces) > stage["tolerance_mm"]
                                   for point in targets):
                                continue
                            within_limit, deviation = bounded_deviation(local, original, stage["max_deviation_mm"])
                            if not within_limit:
                                continue
                            identity = json.dumps(built["segments"], sort_keys=True)
                            if identity not in seen:
                                seen.add(identity)
                                candidates.append((deviation, len(physical_bends(built["segments"])),
                                                   local.length, built["segments"]))
                        except (ValueError, RuntimeError):
                            continue
            if not candidates:
                reasons.append(f"偏好方案 {stage_index+1} 的区域 {region_index+1} 未找到满足途径点与制造约束的候选")
                beams = []
                break
            candidates.sort(key=lambda item: (item[1], item[0], item[2]))
            combined = []
            for prefix, score, bends in beams:
                for deviation, count, _, segments in candidates[:16]:
                    combined.append((prefix+[(low, high, segments)], max(score, deviation), bends+count))
            beams = sorted(combined, key=lambda item: (item[2], item[1]))[:24]

        stage_best = None
        for replacements, deviation, bends in beams:
            if cancelled():
                raise ValueError("已取消局部优化，原路线与草稿保留")
            segments, cursor = [], 0.
            for low, high, local in replacements:
                segments.extend(source.clip(cursor, low))
                segments.extend(local)
                cursor = high
            segments.extend(source.clip(cursor, source.length))
            candidate = copy.deepcopy(route)
            candidate.update(segments=segments,
                             edit_settings={**requested, "tolerance_mm": stage["tolerance_mm"],
                                            "max_deviation_mm": stage["max_deviation_mm"]})
            candidate["editor_waypoint_report"] = waypoint_report(candidate)
            try:
                candidate = refresh_route(candidate, pipe, hose_entry(route, pipe), model)
            except ValueError as exc:
                reasons.append(str(exc))
                continue
            paired = [candidate if item["pipe_id"] == pipe.pipe_id else copy.deepcopy(item) for item in all_routes]
            check_pairs(paired, config)
            candidate = next(item for item in paired if item["pipe_id"] == pipe.pipe_id)
            if candidate["formal_valid"] and candidate["exportable"] and candidate["editor_waypoint_report"]["valid"]:
                bounded, final_deviation = bounded_deviation(RouteCurve(candidate["segments"]), source,
                                                             stage["max_deviation_mm"])
                if not bounded:
                    reasons.append("最终胶管替换后超出本轮优化偏移范围")
                    continue
                deviation = final_deviation
                all_warning_count = len(warnings_for(candidate))
                if all_warning_count > baseline_warning_count:
                    continue
                rank = (len(_path_issues(candidate)), all_warning_count, _warning_penalty(candidate),
                        stage_index, deviation, bends, RouteCurve(segments).length)
                if stage_best is None or rank < stage_best[0]:
                    stage_best = (rank, candidate, candidate["segments"], bounds, radius, deviation, stage)
                continue
            reasons.extend(str(item.get("rule")) for item in candidate.get("constraint_report", {}).get("hard_failures", []))
            if candidate.get("hard_conflicts") or candidate.get("inter_pipe_conflicts"):
                reasons.append("环境或管间冲突")
        if stage_best:
            if best is None or stage_best[0] < best[0]:
                best = stage_best
            # Further relaxation cannot improve on zero geometry-related issues.
            if stage_best[0][0] == 0:
                break

    if best is None:
        raise ValueError("局部候选未通过整根校核："+"、".join(sorted(set(reasons))+["原路线保留，请调整点或范围"]))

    _, candidate, segments, bounds, radius, deviation, effective = best
    for point, check in zip(candidate["editor_waypoints"], candidate["editor_waypoint_report"]["points"]):
        point["station"] = check["station"]
    before_all = warnings_for(route)
    after_all = warnings_for(candidate)
    before_rules = route.get("constraint_report", {}).get("warnings", [])
    after_rules = candidate.get("constraint_report", {}).get("warnings", [])
    before_path = _path_warnings(route)
    after_path = _path_warnings(candidate)
    before_path_hard = _path_hard_failures(route)
    after_path_hard = _path_hard_failures(candidate)
    waypoint_error = max((item["distance_mm"] for item in candidate["editor_waypoint_report"]["points"]), default=0.)
    candidate["optimization_report"] = {
        "method": "bounded_local_uniform_radius", "source_intervals_mm": bounds,
        "requested_settings": requested,
        "effective_settings": {"tolerance_mm": effective["tolerance_mm"],
                               "max_deviation_mm": effective["max_deviation_mm"],
                               "influence_mm": effective["influence_mm"]},
        "settings_relaxed": {key: {"requested": requested[key], "effective": effective[key]}
                              for key in requested if requested[key] != effective[key]},
        "waypoint_max_error_mm": waypoint_error,
        "max_observed_deviation_mm": deviation, "candidates_checked": attempts, "radius_mm": radius,
        "before_length_mm": source.length, "after_length_mm": RouteCurve(segments).length,
        "before_bends": len(physical_bends(route["segments"])),
        "after_bends": len(physical_bends(segments)),
        "warnings_before": before_all, "warnings_after": after_all,
        "all_warnings_before_count": len(before_all), "all_warnings_after_count": len(after_all),
        "path_issues_before": len(before_path)+len(before_path_hard),
        "path_issues_after": len(after_path)+len(after_path_hard),
        "path_warnings_before": len(before_path), "path_warnings_after": len(after_path),
        "path_hard_failures_before": len(before_path_hard),
        "path_hard_failures_after": len(after_path_hard),
        "path_warning_penalty_before": _warning_penalty(route),
        "path_warning_penalty_after": _warning_penalty(candidate),
        "constraint_warnings_before": len(route.get("constraint_report", {}).get("warnings", [])) +
                                      len(route.get("constraint_report", {}).get("hard_failures", [])),
        "constraint_warnings_after": len(candidate.get("constraint_report", {}).get("warnings", [])) +
                                     len(candidate.get("constraint_report", {}).get("hard_failures", [])),
    }
    return candidate
