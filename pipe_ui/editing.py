"""Persistent positional waypoints and whole-route replanning."""
from __future__ import annotations

import copy
import math
import uuid

import numpy as np
from clamp_geometry import clamp_segment_report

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


def ordered_waypoint_report(segments, points, tolerance):
    curve = RouteCurve(segments)
    rows = []
    previous = -1.
    for item in points:
        error, station = project_exact(curve, item["point"])
        limit = 1e-5 if item.get("source") == "hanger" else tolerance+1e-7
        rows.append({"id": item["id"], "distance_mm": error, "station": station,
                     "valid": error <= limit and station > previous+1e-6})
        previous = station
    return {"valid": all(r["valid"] for r in rows), "tolerance_mm": tolerance, "points": rows}


def waypoint_report(route):
    points = route.get("ordered_waypoints", route.get("editor_waypoints", []))
    tolerance = .1 if "ordered_waypoints" in route else edit_settings(route.get("edit_settings"))["tolerance_mm"]
    report = ordered_waypoint_report(route["segments"], points, tolerance)
    targets = [p for p in points if p.get("hose_role")]
    if targets:
        checked = hose_material_report(route, targets)
        report["hose"] = checked
        report["valid"] = report["valid"] and checked["valid"]
    return report


def hose_material_report(route, points):
    from hose_replanning import hose_target_report
    hose = next(c for c in route["component_segments"] if c["kind"] == "hose")
    return hose_target_report(hose["segments"][0], [
        {"role": row["hose_role"], "point": row["point"]} for row in points])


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
    result.pop("ordered_waypoints", None)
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


def collect_replan_waypoints(route, pipe, draft):
    """Merge the draft without deforming the previous route."""
    curve = RouteCurve(route["segments"])
    points = {row["id"]: copy.deepcopy(row) for row in route.get("editor_waypoints", [])}
    for key in draft.get("remove_ids", []):
        if key not in points:
            raise ValueError("要删除的途径点不存在")
        del points[key]
    for row in draft.get("points", []):
        point, station = np.asarray(row["point"], dtype=float), float(row["station"])
        if point.shape != (3,) or not np.isfinite(point).all() or not 0 < station < curve.length:
            raise ValueError("途径点需要有限 XYZ 坐标及有效的沿线位置")
        key = str(row.get("id") or uuid.uuid4().hex)
        role = points.get(key, {}).get("hose_role") or row.get("hose_role")
        if role and role not in {"start", "body", "end"}:
            raise ValueError("胶管途径点须指定管身或起末接口")
        points[key] = {"id": key, "station": station, "point": point.tolist(), "source": "editor",
                       **({"hose_role": role} if role else {})}
    editors = sorted(({**row, "source": "editor"} for row in points.values()), key=lambda row: row["station"])
    hangers = []
    previous = -1.
    for hanger in pipe.required_hangers:
        error, station = project_exact(curve, hanger.point)
        if error > 1e-5 or station <= previous:
            raise ValueError(f"原路线上的固定挂点 {hanger.name} 不符合配置顺序，无法确定本次搜索顺序")
        hangers.append(dict(id=hanger.name, source="hanger", station=station, point=list(hanger.point)))
        previous = station
    if pipe.clamp_segments:
        report = clamp_segment_report(route["segments"], pipe.clamp_segments, route.get("component_segments"))
        if not report["valid"]:
            raise ValueError("原路线没有依次通过卡扣的金属直段，请重新生成规划")
        for clamp, check in zip(pipe.clamp_segments, report["segments"]):
            for side in ("entry", "exit"):
                hangers.append({"id": f"{clamp.id}:{side}", "source": "clamp",
                                "point": list(getattr(clamp, side)), "station": check[f"{side}_s"]})
    ordered = sorted([*hangers, *editors], key=lambda row: row["station"])
    return editors, ordered


def hose_layout_request(draft):
    if not draft or draft.get("kind") != "hose" or "center" not in draft:
        return None
    center, length = float(draft["center"]), float(draft["length"])
    if not np.isfinite([center, length]).all() or length <= 0:
        raise ValueError("胶管指定范围需要有效中心和正长度")
    handle = draft.get("handle", "center")
    if handle not in ("start", "center", "end"):
        raise ValueError("未知的胶管手柄")
    return {"center": center, "length": length, "handle": handle}


def hose_handle_target(curve, layout):
    role = layout["handle"]
    start, end = layout["center"]-layout["length"]/2, layout["center"]+layout["length"]/2
    if not 0 <= start < end <= curve.length:
        raise ValueError("指定胶管范围超出原路线")
    station = {"start": start, "center": layout["center"], "end": end}[role]
    return {"id": "current_hose_handle", "source": "editor", "station": station,
            "hose_role": role, "point": curve.at(station)[0].tolist()}


def merge_handle_target(editors, curve, layout):
    points = [row for row in editors if row.get("hose_role")]
    if layout:
        handle = hose_handle_target(curve, layout)
        if not any(p["hose_role"] == handle["hose_role"] and np.linalg.norm(
                np.asarray(p["point"])-handle["point"]) < 1e-6 for p in points):
            points = sorted([*points, handle], key=lambda row: row["station"])
    return points


def measured_hose(route):
    from hose_spline import hose_length_report, is_exact_spline
    parts = route.get("component_segments") or route.get("hose_layout", {}).get("components", [])
    hose = next((item for item in parts if item["kind"] == "hose"), None)
    if hose is None:
        return None
    pieces = hose.get("segments", [])
    if len(pieces) == 1 and is_exact_spline(pieces[0]):
        return hose_length_report(pieces[0])
    if pieces:
        curve = RouteCurve(pieces)
        length = curve.length
        chord = float(np.linalg.norm(curve.pieces[-1].end-curve.pieces[0].start))
    else:
        length = float(hose["end_s"])-float(hose["start_s"])
        chord = None
    return {"length_mm": length, "chord_mm": chord,
            "slack_mm": None if chord is None else length-chord, "valid": length > 100.+1e-8}


def _slide_spans(layout, route_length, minimum):
    yield layout
    if not layout or layout["handle"] != "center":
        return
    # The move handle supplies the old hose length. Try that length first,
    # then move the two sleeves farther apart around the same spatial target.
    limit = 2 * min(layout["center"], route_length - layout["center"])
    span = max(layout["length"], minimum)
    while span < limit - 1e-6:
        span = min(limit, span * 1.25)
        yield {**layout, "length": span}


def replan_hose(route, pipe, space, model, all_routes, config, draft, cancelled, progress):
    import settings
    from .progress import report as report_progress
    from hose_replanning import iter_hose_candidates
    from main3 import active_constraint_profile, _sleeve_axis_distance
    from .engineering import check_pairs, fixed_intervals, hose_entry, refresh_route, valid_after_edit, warnings_for
    editors, ordered = collect_replan_waypoints(route, pipe, draft)
    targets = [{"role": p["hose_role"], "point": p["point"]} for p in editors if p.get("hose_role")]
    layout = hose_layout_request(draft)
    if not targets and not layout and not draft.get("remove_ids"):
        raise ValueError("请拖动胶管手柄或设置胶管空间途径点")
    curve = RouteCurve(route["segments"])
    intervals = fixed_intervals(route, pipe)
    entry = hose_entry(route, pipe)
    source = dict(route, ordered_waypoints=ordered, engineering_parameters=dict(pipe.engineering_parameters),
                  local_fixed_stations=sorted({
        *curve.limits(), *(s for bounds in intervals for s in bounds),
        *(p["station"] for p in ordered if not p.get("hose_role"))}))
    checked_targets = merge_handle_target(editors, curve, layout)
    before = measured_hose(route)
    clearance = active_constraint_profile(pipe.pipe_spec, pipe.planning_radius, [entry],
                                         pipe.engineering_parameters)["sleeve_axis_clearance_minimum"]
    def axis_allowed(point):
        distance, _ = _sleeve_axis_distance(point, model, stop_at_minimum=clearance)
        return distance >= clearance
    preferred = pipe.engineering_parameters.get("hose_slack_preferred", False)
    failure, best = "", None
    if cancelled():
        raise ValueError("已取消局部重规划，原路线和草稿保留")
    progress("正在用原铝套轴线及相邻固定点之间的空间搜索胶管")
    minimum = float(entry.get("min_length_mm", 100.))
    def trials():
        for span in _slide_spans(layout, curve.length, minimum):
            yield from iter_hose_candidates(source, targets=targets, layout=span, minimum_length=minimum,
                tolerance=float(pipe.engineering_parameters.get("hose_fit_tolerance_mm", 1.)),
                cancelled=cancelled, axis_allowed=axis_allowed, local_edit=True)
    candidates = trials()
    for index, candidate in enumerate(candidates, 1):
        if cancelled():
            raise ValueError("已取消局部重规划，原路线和草稿保留")
        phase = "保留套轴" if candidate.get("hose_replan_stage") == "fixed_axes" else "重建相邻金属"
        report_progress(f"{phase} · 正在校核第 {index} 个局部候选", 48 if phase == "保留套轴" else 68)
        candidate.pop("local_fixed_stations", None)
        candidate.pop("legacy_hose_length_mm", None)
        candidate.update(editor_waypoints=copy.deepcopy(editors), ordered_waypoints=copy.deepcopy(ordered))
        try:
            candidate = refresh_route(candidate, pipe, hose_entry(candidate, pipe), model)
            material = hose_material_report(candidate, checked_targets) if checked_targets else {"valid": True, "max_error_mm": 0.}
            if not material["valid"]:
                failure = "实际胶管没有按顺序通过指定管身或端口目标"
                continue
            paired = [candidate if r["pipe_id"] == pipe.pipe_id else copy.deepcopy(r) for r in all_routes]
            check_pairs(paired, config)
            rejected = [r for r in paired if not valid_after_edit(r, pipe.pipe_id)]
            if rejected:
                failure = "；".join(w for r in rejected for w in warnings_for(r)) or "整管或胶管途径点未通过"
                continue
        except ValueError as exc:
            failure = str(exc)
            continue
        after = measured_hose(candidate)
        if layout:
            candidate["requested_hose_layout"] = hose_entry(candidate, pipe)
        stage = "固定铝套轴线" if candidate.get("hose_replan_stage") == "fixed_axes" else "重建相邻铝管"
        route_error = max((p["distance_mm"] for p in candidate["editor_waypoint_report"]["points"]), default=0.)
        candidate["optimization_report"] = {"method": "local_hose_replan", "stage": stage,
            "before_hose": before, "after_hose": after, "warnings_after": warnings_for(candidate),
            "slack_preferred": preferred,
            "waypoint_max_error_mm": max(material["max_error_mm"], route_error)}
        candidate["optimization_hose_targets"] = checked_targets
        if not preferred or after["slack_mm"] >= settings.HOSE_SLACK_RECOMMENDED_MM:
            return candidate
        if best is None or after["slack_mm"] > best["optimization_report"]["after_hose"]["slack_mm"]:
            best = candidate
    if best is not None:
        return best
    detail = failure or "套口方向、受保护金属段及障碍空间内未找到满足几何要求的连接"
    raise ValueError(f"胶管局部重规划未找到可行候选。{detail}。原路线和草稿已保留，可选择全线重新规划。")


def replan_route(route, pipe, space, model, all_routes, config, draft, cancelled, progress):
    """Rebuild around the edit, compare quick guides and use wider grids on failure."""
    from dataclasses import replace
    from time import perf_counter
    from .progress import report as report_progress

    import settings
    from multi_pipeline import finished_route_rank
    from main2 import DualSectionModel, build_joint_route, make_profiles, norm
    from main3 import engineer_pipe_route, endpoint_hose_candidates, physical_bends, SleeveLayoutSearchError
    from .engineering import check_pairs, hose_entry, refresh_route, valid_after_edit, warnings_for

    def check_cancel():
        if cancelled():
            raise ValueError("已取消全线重新规划，原路线和草稿保留")

    check_cancel()
    started = perf_counter()
    editors, ordered = collect_replan_waypoints(route, pipe, draft or {})
    if not editors and not draft:
        raise ValueError("请先添加编辑途径点")
    source = RouteCurve(route["segments"])
    entry = hose_entry(route, pipe)
    ratio = entry.pop("position_s_mm", source.length*.5)/source.length
    # Measured spline length/stations in a saved result include fitting
    # differences. Plan against the requested dimensions and fixed station.
    request = route.get("requested_hose_layout") or next(iter(pipe.pipe_segments), {})
    entry.update({key: request[key] for key in ("position_s_mm", "position_ratio", "hose_length_mm",
                                                "min_length_mm", "sleeve_length_mm") if key in request})
    layout = hose_layout_request(draft)
    if layout:
        entry.update(hose_length_mm=layout["length"])
        entry.pop("position_s_mm", None)
        entry.pop("position_ratio", None)
    checked_targets = merge_handle_target(editors, source, layout)
    hose_targets = [{"role": row["hose_role"], "point": row["point"]} for row in checked_targets]
    search_points = sorted([*ordered, *(r for r in checked_targets if r["id"] == "current_hose_handle")],
                           key=lambda row: row["station"])
    planning_pipe = replace(pipe, pipe_segments=(entry,), allow_hard_conflicts=False)
    pipes = {item.pipe_id: item for item in config.pipes}
    reserved = [(pipes[r["pipe_id"]], r) for r in all_routes if r["pipe_id"] != pipe.pipe_id]
    search_model = model
    if reserved:
        search_model = DualSectionModel(model.x_sections, model.y_sections, reserved_routes=reserved,
            pipe_radius=pipe.planning_radius,
            required_clearance=max([pipe.required_clearance, *(p.required_clearance for p, _ in reserved)]))
        # Only the environment point cache is independent of reserved routes.
        search_model._point_status_cache = model._point_status_cache
    start, goal = np.asarray(pipe.start), np.asarray(pipe.goal)
    start_dir, goal_dir = norm(np.asarray(pipe.start_dir)-start), norm(np.asarray(pipe.goal_dir)-goal)
    balanced, few_bends, shortest, axis_aligned, soft = make_profiles()
    dz = float(settings.JOINT_GRID_DZ)
    stages = [
        ("尝试直连途径点", balanced, {"direct": True}),
        ("快速少弯搜索", few_bends, {"weight": 3., "max_nodes": 8000}),
        ("快速短线搜索", shortest, {"weight": 3., "max_nodes": 12000}),
        ("扩展搜索", balanced, {"weight": 1.25, "max_nodes": 50000, "connector_radius": 4}),
        ("扩展轴向搜索", axis_aligned, {"weight": 2., "max_nodes": 50000, "connector_radius": 4,
                                    "keep_connectors": True}),
        ("细网格搜索", balanced, {"weight": 2., "max_nodes": None, "grid_dz": dz/2,
                                    "connector_radius": 5, "connector_count": 48}),
        ("软边界搜索", soft, {"weight": 2., "max_nodes": None, "grid_dz": dz/2,
                               "connector_radius": 5, "connector_count": 48}),
    ]
    attempts = []
    guides = set()
    sleeve_guides = []
    best = best_rank = None
    preferred = pipe.engineering_parameters.get("hose_slack_preferred", False)

    # A saved center station belongs to the old assembly. Its spatial position
    # remains mandatory after a rebuild even if the new upstream metal changes length.
    if layout and layout["handle"] == "center":
        label = "按原路线重设胶管中心"
        progress(f"全线重新规划：{label}")
        trial = {"stage": label}
        attempts.append(trial)
        try:
            local = replan_hose(route, pipe, space, model, all_routes, config, draft, cancelled, progress)
        except ValueError as exc:
            check_cancel()
            trial["reason"] = str(exc)
        else:
            report = local["optimization_report"]
            before_warnings = warnings_for(route)
            report.update(method="ordered_whole_route_replan", stage=label, attempts=attempts,
                          before_length_mm=source.length, after_length_mm=local["engineered_length"],
                          before_bends=route.get("metal_bend_count", 0), after_bends=local["metal_bend_count"],
                          before_hose_ratio=ratio,
                          after_hose_ratio=hose_entry(local, pipe)["position_s_mm"]/local["engineered_length"],
                          warnings_before=before_warnings, all_warnings_before_count=len(before_warnings),
                          all_warnings_after_count=len(report["warnings_after"]),
                          elapsed_seconds=perf_counter()-started)
            return local

    def guide_trials():
        for stage_index, (label, profile, options) in enumerate(stages):
            check_cancel()
            if stage_index >= 3 and best is not None:
                return
            progress(f"全线重新规划：{label}")
            report_progress(f"全线搜索方案 {stage_index+1}/{len(stages)} · {label}",
                   25+50*stage_index/len(stages))
            trial = {"stage": label, "profile": profile.name, "options": options}
            attempts.append(trial)
            phase = perf_counter()
            try:
                guide = build_joint_route(profile, space, search_model, start, goal, start_dir, goal_dir,
                    hard_waypoints=[p.point for p in pipe.required_hangers],
                    hard_waypoint_names=[p.name for p in pipe.required_hangers],
                    clamp_segments=pipe.clamp_segments,
                    route_waypoints=[row["point"] for row in search_points], cancelled=cancelled,
                    search_options={**options, "progress": lambda expanded, reached:
                        progress(f"{label}：已搜索 {expanded} 个状态，途径点 {reached}/{len(ordered)}")})
            except RuntimeError as exc:
                check_cancel()
                trial.update(search_seconds=perf_counter()-phase, reason=str(exc))
                continue
            trial.update(search_seconds=perf_counter()-phase, expanded_nodes=guide["search"]["expanded_nodes"])
            signature = (tuple(map(tuple, guide["path"])), profile.allow_soft)
            if signature in guides:
                trial["reason"] = "导线与已校核候选相同"
                continue
            guides.add(signature)
            yield trial, guide, False
        if best is not None:
            return
        for source_trial, guide in sleeve_guides:
            trial = {"stage": source_trial["stage"]+"（胶管与铝套重建）", "profile": source_trial["profile"]}
            attempts.append(trial)
            yield trial, guide, True

    replan = {"ordered_waypoints": search_points, "hose_targets": hose_targets,
              "replan_hose_ratio": ratio, "cancelled": cancelled, "clamp_companions": reserved}

    def engineered_trials():
        for trial, guide, recover_sleeves in guide_trials():
            check_cancel()
            label = trial["stage"]
            progress(f"{label}：正在校核真实圆弧、胶管及铝套")
            phase = perf_counter()
            try:
                candidate = engineer_pipe_route(guide, planning_pipe, route.get("route_color", "#2563eb"),
                    collision_model=search_model, recover_sleeves=recover_sleeves,
                    **({"reserved_hose_routes": reserved} if recover_sleeves and reserved else {}),
                    replan=replan)
            except (RuntimeError, ValueError) as exc:
                check_cancel()
                if isinstance(exc, SleeveLayoutSearchError) and not recover_sleeves:
                    sleeve_guides.append((trial, guide))
                trial.update(engineering_seconds=perf_counter()-phase, reason=str(exc))
                continue
            trial["engineering_seconds"] = perf_counter()-phase
            yield trial, candidate, recover_sleeves
            if not recover_sleeves and not hose_targets:
                for variant in endpoint_hose_candidates(guide, candidate, planning_pipe, search_model, replan=replan):
                    check_cancel()
                    alternative = {"stage": label+"（端部胶管承弯）", "profile": trial["profile"]}
                    attempts.append(alternative)
                    yield alternative, variant, False

    for trial, candidate, recover_sleeves in engineered_trials():
        label = trial["stage"]
        search_result = candidate.get("hose_layout", {}).get("position_search")
        candidate.update(editor_waypoints=copy.deepcopy(editors), ordered_waypoints=copy.deepcopy(ordered),
                         edit_settings=edit_settings({"tolerance_mm": .1}))
        if layout:
            candidate["requested_hose_layout"] = hose_entry(candidate, pipe)
        elif route.get("requested_hose_layout"):
            candidate["requested_hose_layout"] = copy.deepcopy(route["requested_hose_layout"])
        if checked_targets:
            candidate["optimization_hose_targets"] = checked_targets
        check_cancel()
        phase = perf_counter()
        progress("全线重新规划：正在复核整管和管间约束")
        try:
            # Retain the measured hose position selected by the engineering search.
            candidate = refresh_route(candidate, pipe, hose_entry(candidate, pipe), model)
            if hose_targets:
                from hose_replanning import hose_target_report
                hose = next(c for c in candidate["component_segments"] if c["kind"] == "hose")
                if not hose_target_report(hose["segments"][0], hose_targets)["valid"]:
                    raise ValueError("全线候选未按指定胶管管身或接口通过空间目标")
            paired = [candidate if r["pipe_id"] == pipe.pipe_id else copy.deepcopy(r) for r in all_routes]
            check_pairs(paired, config)
        except ValueError as exc:
            trial.update(validation_seconds=perf_counter()-phase, reason=str(exc))
            continue
        trial["validation_seconds"] = perf_counter()-phase
        check_cancel()
        rejected = [r for r in paired if not valid_after_edit(r, pipe.pipe_id)]
        if rejected:
            failures = [message for r in rejected for message in warnings_for(r)]
            trial["reason"] = "；".join(failures) or "整管几何、途径点或导出硬约束未通过"
            continue
        if search_result:
            candidate["hose_layout"]["position_search"] = search_result
        rank = finished_route_rank(candidate, preferred)
        if best_rank is not None and rank >= best_rank:
            continue
        best_rank, best = rank, candidate
        before, after = warnings_for(route), warnings_for(candidate)
        report = candidate["editor_waypoint_report"]
        new_ratio = hose_entry(candidate, pipe)["position_s_mm"]/candidate["engineered_length"]
        candidate["optimization_report"] = {
            "method": "ordered_whole_route_replan", "stage": label,
            "attempts": attempts, "elapsed_seconds": perf_counter()-started,
            "before_length_mm": source.length, "after_length_mm": candidate["engineered_length"],
            "before_bends": route.get("metal_bend_count", len(physical_bends(route["segments"]))),
            "after_bends": candidate["metal_bend_count"],
            "waypoint_max_error_mm": max((row["distance_mm"] for row in report["points"]), default=0.),
            "before_hose_ratio": ratio, "after_hose_ratio": new_ratio,
            "before_hose": measured_hose(route), "after_hose": measured_hose(candidate),
            "warnings_before": before, "warnings_after": after,
            "all_warnings_before_count": len(before), "all_warnings_after_count": len(after),
        }
        if hose_targets or recover_sleeves or (
            candidate["metal_bend_count"] == 0 and candidate.get("hose_bend_count") == 0
            and not rank[0] and rank[1] == 0.
        ):
            break
    if best is not None:
        best["optimization_report"]["elapsed_seconds"] = perf_counter()-started
        return best
    reasons = "；".join(f"{item['stage']}：{item['reason']}" for item in attempts if item.get("reason"))
    raise ValueError(f"本次网格和工程候选已试完，未找到通过整根硬约束的路线。{reasons}。原路线和草稿保留。")
