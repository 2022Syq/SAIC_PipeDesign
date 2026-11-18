"""Persistent positional waypoints and whole-route replanning."""
from __future__ import annotations

import copy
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
    return ordered_waypoint_report(route["segments"], points, tolerance)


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
        points[key] = {"id": key, "station": station, "point": point.tolist(), "source": "editor"}
    editors = sorted(({**row, "source": "editor"} for row in points.values()), key=lambda row: row["station"])
    hangers = []
    previous = -1.
    for hanger in pipe.required_hangers:
        error, station = project_exact(curve, hanger.point)
        if error > 1e-5 or station <= previous:
            raise ValueError(f"原路线上的固定挂点 {hanger.name} 不符合配置顺序，无法确定本次搜索顺序")
        hangers.append(dict(id=hanger.name, source="hanger", station=station, point=list(hanger.point)))
        previous = station
    ordered = sorted([*hangers, *editors], key=lambda row: row["station"])
    return editors, ordered


def replan_route(route, pipe, space, model, all_routes, config, draft, cancelled, progress):
    """Search fresh guides and return the first completely verified route."""
    from dataclasses import replace
    from time import perf_counter

    import settings
    from main2 import DualSectionModel, build_joint_route, make_profiles, norm
    from main3 import engineer_pipe_route, physical_bends
    from .engineering import check_pairs, hose_entry, refresh_route, warnings_for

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
    for label, profile, options in stages:
        check_cancel()
        progress(f"全线重新规划：{label}")
        trial = {"stage": label, "profile": profile.name, "options": options}
        attempts.append(trial)
        phase = perf_counter()
        try:
            guide = build_joint_route(profile, space, search_model, start, goal, start_dir, goal_dir,
                hard_waypoints=[p.point for p in pipe.required_hangers],
                hard_waypoint_names=[p.name for p in pipe.required_hangers],
                route_waypoints=[row["point"] for row in ordered], cancelled=cancelled,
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
        check_cancel()
        progress(f"{label}：正在校核真实圆弧、胶管及铝套")
        phase = perf_counter()
        try:
            candidate = engineer_pipe_route(guide, planning_pipe, route.get("route_color", "#2563eb"),
                collision_model=search_model, replan={"ordered_waypoints": ordered,
                    "replan_hose_ratio": ratio, "cancelled": cancelled})
        except (RuntimeError, ValueError) as exc:
            check_cancel()
            trial.update(engineering_seconds=perf_counter()-phase, reason=str(exc))
            continue
        trial["engineering_seconds"] = perf_counter()-phase
        candidate.update(editor_waypoints=copy.deepcopy(editors), ordered_waypoints=copy.deepcopy(ordered),
                         edit_settings=edit_settings({"tolerance_mm": .1}))
        check_cancel()
        phase = perf_counter()
        progress("全线重新规划：正在复核整管和管间约束")
        try:
            # Retain the measured hose position selected by the engineering search.
            candidate = refresh_route(candidate, pipe, hose_entry(candidate, pipe), model)
            paired = [candidate if r["pipe_id"] == pipe.pipe_id else copy.deepcopy(r) for r in all_routes]
            check_pairs(paired, config)
        except ValueError as exc:
            trial.update(validation_seconds=perf_counter()-phase, reason=str(exc))
            continue
        trial["validation_seconds"] = perf_counter()-phase
        check_cancel()
        if not all(r.get("formal_valid") and r.get("exportable") for r in paired):
            failures = [message for r in paired if not (r.get("formal_valid") and r.get("exportable"))
                        for message in warnings_for(r)]
            trial["reason"] = "；".join(failures) or "整管几何、途径点或导出硬约束未通过"
            continue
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
            "warnings_before": before, "warnings_after": after,
            "all_warnings_before_count": len(before), "all_warnings_after_count": len(after),
        }
        return candidate
    reasons = "；".join(f"{item['stage']}：{item['reason']}" for item in attempts if item.get("reason"))
    raise ValueError(f"本次网格和工程候选已试完，未找到通过整根硬约束的路线。{reasons}。原路线和草稿保留。")
