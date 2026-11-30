"""工作台的工程数据边界：沿用现有规范、精确曲线及真实校核报告。"""
from __future__ import annotations

import copy
from dataclasses import asdict
import math

import numpy as np

import settings
from clamp_geometry import clamp_records, clamp_segment_report, has_clamp_materials
from common_space import ensure_shapely
from hose_segments import build_hose_layout, arc_radius_intervals, _hose_radius_report
from pipe_config import RunConfig
from .geometry import RouteCurve, rebuild_local

ensure_shapely()

COVERS = {"metal_9": "hose_8DE3", "metal_12": "hose_11DE3",
          "metal_16": "hose_15DE3", "metal_19_05": "hose_15DE3"}
# Source: doc/SAAA工艺要求-20260706.xlsx, Sheet1. The workbook is a local input;
# retaining the transcribed cells makes a delivered workbench independent of it.
TEETH = {"metal_9": 4.5, "metal_12": 7.2, "metal_16": 11.2, "metal_19_05": 11.2}
SADDLES = [
    ["SKC-9AA", 9, 9, 15.4, 16.75, 21.25],
    ["SKC-9AC", 9.53, 12.7, 17.2, 23, 30],
    ["SKC-12AA", 12, 12, 17.4, 21.6, 27.6],
    ["SKC-16AA", 16, 12, 23, 21.6, 27.6],
    ["SKC-16AC", 16, 16, 25, 27.6, 31.6],
    ["SKC-19AF", 19.05, 16, 26, 27.6, 31.6],
    ["SKC-19AB", 19.05, 19.05, 28, 33.025, 38.025],
]

# Keys exposed by the inspector.  Values not used by the current geometry
# engine are still persisted so an engineer can keep the complete process card
# with the project and review it on the next visit.
EDITABLE_PARAMETER_KEYS = {
    "metal_material", "metal_outer_diameter", "metal_wall_thickness", "metal_inner_diameter",
    "metal_bend_radius_recommended", "metal_bend_radius_minimum",
    "straight_recommended", "straight_minimum", "teeth_min_inner_diameter",
    "hose_material", "hose_outer_diameter", "hose_inner_diameter", "hose_wall_thickness", "hose_slack_preferred",
    "bend_angle_recommended", "bend_angle_minimum", "bend_angle_maximum",
    "display_sample_step_mm", "collision_sample_step_mm",
    "weld_spacing_recommended", "weld_spacing_minimum", "valve_straight_recommended",
    "valve_straight_minimum", "teeth_insert_length_recommended", "teeth_insert_length_minimum",
    "sleeve_back_recommended", "sleeve_back_minimum", "sleeve_axis_clearance_recommended",
    "sleeve_axis_clearance_minimum", "required_clearance", "hose_length_minimum",
}


def default_hose(spec):
    return {"core_spec": spec, "cover_spec": COVERS[spec], "min_length_mm": 100.,
            "hose_length_mm": 101., "sleeve_length_mm": 30.}


def config_payload(config):
    return {**dict(config.metadata), "pipes": [asdict(p) for p in config.pipes],
            "double_clamps": [asdict(c) for c in config.double_clamps]}


def with_specs(config, selections, parameter_edits=None):
    """Only configured specifications change; measured constraints remain intact."""
    payload = config_payload(config)
    if set(selections) != {p.pipe_id for p in config.pipes}:
        raise ValueError("规格列表与已识别管路不一致")
    parameter_edits = parameter_edits or {}
    if set(parameter_edits) - set(selections):
        raise ValueError("参数列表与已识别管路不一致")
    for pipe in payload["pipes"]:
        spec = selections[pipe["pipe_id"]]
        if spec not in COVERS:
            raise ValueError("请选择工艺表中的金属管规格")
        edits = dict(pipe.get("engineering_parameters") or {})
        requested_edits = dict(parameter_edits.get(pipe["pipe_id"], {}))
        # Earlier projects can echo this retired, purely cosmetic fit setting.
        requested_edits.pop("hose_fit_tolerance_mm", None)
        edits.update(requested_edits)
        edits.pop("hose_bend_radius_minimum", None)
        edits.pop("hose_bend_radius_recommended", None)
        edits.pop("hose_fit_tolerance_mm", None)
        for key, spec_id in (("metal_bend_radius_minimum", spec),):
            if key in edits and edits[key] is not None:
                try:
                    minimum = float(edits[key])
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"{key} 必须为数字") from exc
                source_minimum = float(settings.PIPE_SPECS[spec_id]["minimum_bend_radius"])
                if minimum + 1e-9 < source_minimum:
                    raise ValueError(f"{key} 不能低于 SAAA 规定下限 {source_minimum:g} mm")
        for key, bounds in {
            "bend_angle_maximum": (0.0, 180.0),
            "display_sample_step_mm": (3.0, 20.0),
            "collision_sample_step_mm": (2.0, 8.0),
        }.items():
            if key in edits and edits[key] is not None:
                try:
                    numeric = float(edits[key])
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"{key} 必须为数字") from exc
                if key == "bend_angle_maximum":
                    if not math.isfinite(numeric) or not 0.0 < numeric < 180.0:
                        raise ValueError("bend_angle_maximum 必须大于 0 且小于 180°")
                elif not math.isfinite(numeric) or numeric < bounds[0] or numeric > bounds[1]:
                    raise ValueError(f"{key} 必须在 {bounds[0]:g}–{bounds[1]:g} 范围内")
        pipe["pipe_spec"] = spec
        entries = pipe["pipe_segments"]
        if len(entries) > 1:
            raise ValueError("首版每根管仅支持一段胶管，当前配置包含多段")
        entry = dict(entries[0]) if entries else default_hose(spec)
        entry.update(core_spec=spec, cover_spec=COVERS[spec])
        entry.pop("minimum_bend_radius_mm", None)
        pipe["pipe_segments"] = [entry]
        for key, value in requested_edits.items():
            if key not in EDITABLE_PARAMETER_KEYS:
                raise ValueError(f"不支持的工程参数：{key}")
            if key == "hose_slack_preferred":
                if type(value) is not bool:
                    raise ValueError("胶管安装余量推荐必须为开或关")
                edits[key] = value
                continue
            if isinstance(value, bool) and key not in {"metal_material", "hose_material"}:
                raise ValueError(f"工程参数必须为数字而非布尔值：{key}")
            if value is not None and not isinstance(value, (str, int, float, bool)):
                raise ValueError(f"工程参数格式无效：{key}")
            if value is not None and key not in {"metal_material", "hose_material"}:
                try:
                    numeric = float(value)
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"工程参数必须为数字：{key}") from exc
                if not math.isfinite(numeric) or numeric < 0:
                    raise ValueError(f"工程参数必须为非负有限数：{key}")
            if value is None:
                edits.pop(key, None)
            else:
                edits[key] = value
        if "required_clearance" in edits:
            edits["required_clearance"] = float(edits["required_clearance"] or 0.0)
            pipe["required_clearance"] = edits["required_clearance"]
        if "hose_length_minimum" in edits:
            minimum = float(edits["hose_length_minimum"])
            if minimum < 100:
                raise ValueError("胶管长度下限不得小于 100 mm")
            entry = pipe["pipe_segments"][0]
            entry["min_length_mm"] = minimum
            entry["length_options_mm"] = [minimum]
            entry["hose_length_mm"] = max(float(entry.get("hose_length_mm", minimum)), minimum)
        pipe["engineering_parameters"] = edits
        from v3_geometry import effective_specs
        effective_specs(spec, COVERS[spec], edits)
    return RunConfig.from_dict(payload)


def fixed_intervals(route, pipe):
    """Protect exactly the fitted length of each physical clip."""
    if pipe.clamp_segments:
        report = clamp_segment_report(route["segments"], pipe.clamp_segments, route.get("component_segments"))
        if not report["valid"]:
            raise ValueError(f"{pipe.pipe_id} 的路线未依次通过固定卡扣的金属直段")
        return [[row["entry_s"], row["exit_s"]] for row in report["segments"]]
    curve = RouteCurve(route["segments"])
    result = []
    for guardian in pipe.required_hangers:
        point = np.asarray(guardian.point)
        stations = [float(curve.marks[i]) for i, p in enumerate(curve.pieces)
                    if np.linalg.norm(p.start-point) < 1e-5]
        if not stations:
            raise ValueError(f"{pipe.pipe_id} 缺少挂点 {guardian.name} 的精确曲线节点")
        s = stations[0]
        result.append([max(0., s-15.), min(curve.length, s+15.)])
    return result


def require_single_hose(route, pipe):
    components = route.get("component_segments", [])
    layout_components = route.get("hose_layout", {}).get("components", [])
    if (len(pipe.pipe_segments) > 1 or len(route.get("pipe_segments") or []) > 1
            or any(sum(c["kind"] == "hose" for c in group) > 1 for group in (components, layout_components))):
        raise ValueError(f"{pipe.pipe_id} 包含多段胶管；当前工作台仅支持每根管一段胶管，原工程已保留")


def hose_entry(route, pipe):
    require_single_hose(route, pipe)
    entries = route.get("pipe_segments") or list(pipe.pipe_segments) or [default_hose(pipe.pipe_spec)]
    entry = copy.deepcopy(entries[0])
    components = route.get("hose_layout", {}).get("components", [])
    hose = next((c for c in components if c["kind"] == "hose"), None)
    sleeve = next((c for c in components if c["kind"] == "sleeve"), None)
    if hose:
        entry.update(position_s_mm=(hose["start_s"]+hose["end_s"])/2,
                     hose_length_mm=hose["end_s"]-hose["start_s"])
    if sleeve:
        entry["sleeve_length_mm"] = sleeve["end_s"]-sleeve["start_s"]
    entry.pop("position_ratio", None)
    return entry


def ui_exportable(route):
    """Bend geometry failures cannot use the workbench's warning export path."""
    return bool(route.get("constraint_version") == "v3" and "legacy_hose_length_mm" not in route
        and route.get("ui_environment_checked")
        and route.get("geometry_report", {}).get("valid")
        and route.get("protected_waypoint_geometry", {}).get("valid")
        and has_clamp_materials(route)
        and route.get("clamp_segment_report", {}).get("valid", not route.get("clamp_segments"))
        and not route.get("diagnostic_only")
        and route.get("segments")
        and all(segment.get("type") in {"line", "arc", "spline"} for segment in route["segments"])
        and not route.get("constraint_report", {}).get("hard_failures")
        and not route.get("hard_conflicts") and not route.get("inter_pipe_conflicts")
        and not any(not r.get("valid") for r in route.get("double_clamp_reports", []))
        and route.get("editor_waypoint_report", {}).get("valid", True))


def valid_after_edit(route, edited_pipe_id):
    if not has_clamp_materials(route):
        return False
    if route.get("formal_valid") and route.get("exportable"):
        return True
    if edited_pipe_id is None or route["pipe_id"] == edited_pipe_id or "legacy_hose_length_mm" not in route:
        return False
    # An unchanged neighbour can retain its historical length while its pair
    # clearance and clamps must still pass for the newly edited geometry.
    return bool(route.get("geometry_report", {}).get("valid") and
                route.get("protected_waypoint_geometry", {}).get("valid") and
                route.get("clamp_segment_report", {}).get("valid", not route.get("clamp_segments")) and
                route.get("constraint_report", {}).get("valid") and
                route.get("editor_waypoint_report", {}).get("valid", True) and
                route.get("ui_environment_checked") and not route.get("hard_conflicts") and
                not route.get("inter_pipe_conflicts") and
                all(r.get("valid") for r in route.get("double_clamp_reports", [])))


def refresh_route(route, pipe, entry, model=None):
    """Refresh all geometry-dependent fields, without replacing failures by success."""
    from main3 import (active_constraint_profile, validate_engineered_geometry,
                       validate_hard_waypoint_geometry, validate_route_constraints,
                       make_engineering_params, physical_bends, _hose_local_clearance_report)
    if pipe.clamp_segments and not has_clamp_materials({**route, "clamp_segments": pipe.clamp_segments}):
        raise ValueError("卡扣缺少最终材料组件和中心线，无法接受或重新校核此工程路线")
    curve = RouteCurve(route["segments"])
    sample_step = float(getattr(pipe, "engineering_parameters", {}).get("collision_sample_step_mm", 8.0))
    overrides = getattr(pipe, "engineering_parameters", {})
    cover_id = str(entry.get("cover_spec", COVERS[pipe.pipe_spec]))
    from v3_geometry import effective_specs, construct_layout, bend_counts, sleeve_checks
    specs = effective_specs(pipe.pipe_spec, cover_id, overrides)
    entry = copy.deepcopy(entry)
    # Material boundaries follow their exact geometry after an upstream edit;
    # old cumulative stations would cut the preserved Spline into a sleeve.
    if route.get("constraint_version") == "v3" and not route.get("_hose_layout_changed"):
        splines = [(i, p) for i, p in enumerate(curve.pieces) if p.kind == "spline"]
        if len(splines) == 1:
            i, piece = splines[0]
            entry.update(position_s_mm=float(curve.marks[i]+piece.length/2), hose_length_mm=piece.length)
        elif route.get("component_segments"):
            previous = next((c for c in route["component_segments"] if c["kind"] == "hose"), None)
            if previous:
                from .editing import project_exact
                _, start = project_exact(curve, previous["segments"][0]["start"])
                _, end = project_exact(curve, previous["segments"][-1]["end"])
                if end > start:
                    entry.update(position_s_mm=(start+end)/2, hose_length_mm=end-start)
    layout = build_hose_layout(curve.length, [entry], specs,
                               route["segments"], allow_constraint_warnings=True)
    layout = construct_layout(route["segments"], layout, specs, float(overrides.get("hose_fit_tolerance_mm", 1.)))
    route = copy.deepcopy(route)
    route["segments"] = layout["engineered_segments"]
    curve = RouteCurve(route["segments"])
    sampled, marks = curve.sample(step=sample_step, arc_step_deg=2.0)
    local = _hose_local_clearance_report(sampled, layout, model, pipe.planning_radius, route["segments"])
    layout["local_clearance"] = local
    if model is not None and not local["valid"]:
        layout["hard_failures"].append({"rule": "hose_local_clearance", "actual_mm": local["minimum_margin_mm"]})
        layout["valid"] = False
    profile = active_constraint_profile(pipe.pipe_spec, pipe.planning_radius, [entry],
                                        getattr(pipe, "engineering_parameters", None))
    params = make_engineering_params(pipe)
    geometry = validate_engineered_geometry(route["segments"], pipe.start, pipe.goal,
        np.asarray(pipe.start_dir)-pipe.start, np.asarray(pipe.goal_dir)-pipe.goal)
    protected = validate_hard_waypoint_geometry(route["segments"],
        [g.point for g in pipe.required_hangers], 15.,
        tangent_directions=params["hard_waypoint_tangent_directions"],
        tangent_tolerance_deg=params["hard_waypoint_tangent_tolerance_deg"])
    # Exact component curves are authoritative for display and CATIA. Use exact
    # curve stations rather than sampled chord lengths to avoid sleeve drift.
    components = []
    from hose_segments import COMPONENT_COLORS
    for item in layout["components"]:
        pieces = item["segments"]
        if pieces:
            components.append({**item, "color": COMPONENT_COLORS[item["kind"]],
                               "segments": pieces,
                               "path": RouteCurve(pieces).sample(step=sample_step, arc_step_deg=2.0)[0].tolist(),
                               "length_mm": item["end_s"]-item["start_s"]})
    report = validate_route_constraints(sampled, route, profile, model, layout,
        metal_segment_groups=[c["segments"] for c in components if c["kind"] == "aluminum"],
        sleeve_specs=sleeve_checks(components, pipe.pipe_spec))
    clamps = clamp_segment_report(route["segments"], pipe.clamp_segments, components)
    bends = physical_bends(route["segments"])
    result = copy.deepcopy(route)
    result.pop("_hose_layout_changed", None)
    result.pop("legacy_hose_length_mm", None)
    # These old meshes/reports must not leak into saved results after an edit.
    for key in ("tube_mesh", "component_meshes", "hard_conflicts", "inter_pipe_conflicts",
                "hard_conflict_components", "collision_report", "double_clamp_reports", "channel_report"):
        result.pop(key, None)
    hose = next(c for c in components if c["kind"] == "hose")
    entry = {**entry, "position_s_mm": (hose["start_s"]+hose["end_s"])/2,
             "hose_length_mm": hose["length_mm"]}
    result.update(pipe_id=pipe.pipe_id, pipe_segments=[entry], constraint_version="v3",
        engineering_parameters=dict(overrides),
        **bend_counts(components),
        core_spec=pipe.pipe_spec, active_pipe_spec=pipe.pipe_spec,
        cover_spec=entry["cover_spec"], core_outer_radius=pipe.planning_radius,
        engineered_path=sampled.tolist(), collision_path=sampled.tolist(), engineered_length=curve.length,
        collision_sample_step_mm=sample_step,
        component_segments=components, hose_layout=layout, constraint_report=report,
        geometry_report=geometry, protected_waypoint_geometry=protected,
        clamp_segments=clamp_records(pipe.clamp_segments), clamp_segment_report=clamps,
        arc_count=sum(p.kind == "arc" for p in curve.pieces), turn_count=len(bends),
        main_turn_count=len(bends), max_turn_angle_deg=max((b["angle_deg"] for b in bends), default=0.),
        physical_max_bend_angle_deg=profile["bend_angle_maximum"],
        bend_radius=min((b["radius"] for b in bends), default=None),
        ui_environment_checked=model is not None)
    if model is not None:
        from main2 import joint_validate_path, hard_conflict_report
        from multi_pipeline import _channel_width_report
        if all(hasattr(model, field) for field in ("x_sections", "y_sections", "x_values", "y_values", "_nearest_index")):
            result["channel_report"] = _channel_width_report(model, result["engineered_path"], pipe)
        result["collision_report"] = joint_validate_path(model, sampled, sample_step=sample_step)
        conflicts = hard_conflict_report(model, sampled, sample_step=sample_step)
        result["hard_conflicts"] = conflicts["segments"]
        result["hard_conflict_components"] = conflicts["components"]
    result["formal_valid"] = bool(geometry["valid"] and protected["valid"] and clamps["valid"] and report["valid"]
                                  and model is not None and not result.get("hard_conflicts"))
    from .editing import waypoint_report
    result["editor_waypoint_report"] = waypoint_report(result)
    if "ordered_waypoints" in result:
        pairs = zip(result["ordered_waypoints"], result["editor_waypoint_report"]["points"])
        editor_stations = {}
        for point, check in pairs:
            point["station"] = check["station"]
            if point["source"] == "editor":
                editor_stations[point["id"]] = check["station"]
        for point in result.get("editor_waypoints", []):
            point["station"] = editor_stations[point["id"]]
    else:
        for point, check in zip(result.get("editor_waypoints", []), result["editor_waypoint_report"]["points"]):
            point["station"] = check["station"]
    result["formal_valid"] = result["formal_valid"] and result["editor_waypoint_report"]["valid"]
    result["exportable"] = ui_exportable(result)
    result["ui_export_policy"] = "constraint_warnings_allowed"
    return result


def edit_route(route, pipe, edit, model=None):
    entry = hose_entry(route, pipe)
    candidate = copy.deepcopy(route)
    if edit["kind"] == "hose":
        # Sleeve length is intentionally not accepted from the browser.
        entry.update(position_s_mm=float(edit["center"]), hose_length_mm=float(edit["length"]))
        candidate["requested_hose_layout"] = copy.deepcopy(entry)
        candidate["_hose_layout_changed"] = True
    elif edit["kind"] == "batch":
        from .editing import apply_waypoints
        candidate = apply_waypoints(candidate, pipe, edit)
    elif edit["kind"] == "route":
        segments, report = rebuild_local(route["segments"], float(edit["station"]),
            edit["delta"], float(edit.get("influence", 200)), fixed_intervals=fixed_intervals(route, pipe))
        candidate["segments"] = segments
        candidate["editor_edit"] = report
    else:
        raise ValueError("未知的编辑操作")
    candidate = refresh_route(candidate, pipe, entry, model)
    # This returns a candidate only. The application checks every pipe before
    # atomically accepting it; geometry diagnostics also feed local optimization.
    if not candidate["clamp_segment_report"]["valid"]:
        raise ValueError("此次修改破坏固定卡扣的金属直段，原路线已保留")
    if not candidate["geometry_report"]["valid"] or not candidate["protected_waypoint_geometry"]["valid"]:
        raise ValueError("此次修改破坏固定端点、挂点或连续性，原路线已保留")
    return candidate


def check_pairs(routes, config):
    from route_clearance import check_pipe_clearance
    from multi_pipeline import _double_clamp_reports
    pipes = {p.pipe_id: p for p in config.pipes}
    collision_routes = {route["pipe_id"]: {
        **route, "engineered_path": route.get("collision_path", route.get("engineered_path"))
    } for route in routes}
    for route in routes:
        route["inter_pipe_conflicts"] = []
        route["ui_pair_reports"] = []
        route["exportable"] = ui_exportable(route)
        route["formal_valid"] = bool("legacy_hose_length_mm" not in route and route.get("geometry_report", {}).get("valid")
            and has_clamp_materials(route)
            and route.get("protected_waypoint_geometry", {}).get("valid")
            and route.get("clamp_segment_report", {}).get("valid", not route.get("clamp_segments"))
            and route.get("constraint_report", {}).get("valid")
            and route.get("ui_environment_checked") and not route.get("hard_conflicts")
            and route.get("editor_waypoint_report", {}).get("valid", True))
    for i, left in enumerate(routes):
        for right in routes[i+1:]:
            report = check_pipe_clearance(pipes[left["pipe_id"]], collision_routes[left["pipe_id"]],
                                          pipes[right["pipe_id"]], collision_routes[right["pipe_id"]])
            for route in (left, right):
                route["ui_pair_reports"].append(report)
                if not report["valid"]:
                    route["inter_pipe_conflicts"].append(report)
                    route["formal_valid"] = False
    reports = _double_clamp_reports(config, pipes, collision_routes)
    for route in routes:
        route["double_clamp_reports"] = [r for r in reports if route["pipe_id"] in (r["pipe_id_a"], r["pipe_id_b"])]
        if any(not r["valid"] for r in route["double_clamp_reports"]):
            route["formal_valid"] = False
        route["exportable"] = ui_exportable(route)


RULE_NAMES = {
    "hose_spline": "胶管连接曲线未通过几何校核",
    "bend_radius": "金属弯曲半径不足", "uniform_bend_radius": "同一管路存在不同弯曲半径",
    "bend_angle": "弯管角度不足", "bend_angle_maximum": "完整弯曲角度超过上限",
    "bend_spacing": "弯间直线段不足", "hose_bend_radius": "胶管弯曲半径不足",
    "hose_length": "胶管长度须严格大于 100 mm，并满足配置下限", "hose_local_clearance": "胶管或铝套与环境干涉",
    "hose_slack": "胶管安装余量低于推荐值",
    "hose_reference_coverage": "指定的胶管区间未完整覆盖弯曲段",
    "hose_position_out_of_bounds": "指定胶管位置超出能容纳两只铝套的路线范围",
    "hose_total_span": "路线长度不足以容纳胶管和两只铝套",
    "hose_segment_overlap": "胶管或铝套区间相互重叠",
    "weld_spacing": "相邻焊点距离不足", "valve_straight": "阀座至弯管距离不足",
    "aluminum_sleeve_axis_clearance": "铝套轴线周边操作空间不足",
    "aluminum_sleeve_back_length": "铝套背部直线不足",
    "aluminum_sleeve_back_length_missing": "铝套背部直线尺寸未提供，无法判定",
    "aluminum_sleeve_clearance_unchecked": "铝套轴线周边操作空间未校核",
    "hose_position_auto_shifted": "自动规划已调整胶管初始位置",
}


def warnings_for(route):
    result = []
    if "legacy_hose_length_mm" in route:
        result.append(f"旧胶管真实弧长 {route['legacy_hose_length_mm']:.3f} mm；重新规划至严格大于 100 mm 后可导出")
    report = route.get("constraint_report", {})
    for level in ("hard_failures", "warnings"):
        for item in report.get(level, []):
            name = RULE_NAMES.get(item.get("rule"), item.get("rule", "工艺检查"))
            detail = []
            for key, label in (("actual_mm", "实际"), ("actual_deg", "实际角度"),
                               ("minimum_mm", "下限"), ("minimum_deg", "角度下限"),
                               ("maximum_deg", "角度上限"),
                               ("minimum_actual_radius_mm", "实际半径"),
                               ("recommended_mm", "推荐"), ("recommended_deg", "推荐角度")):
                if item.get(key) is not None:
                    detail.append(f"{label} {float(item[key]):.2f}")
            result.append(name+("："+" / ".join(detail) if detail else ""))
            if item.get("reason"):
                result[-1] += "："+str(item["reason"])
    if not route.get("ui_environment_checked"):
        result.append("环境碰撞未重新校核：缺少当前模型的规划空间数据")
    if route.get("hard_conflicts"):
        result.append(f"与环境部件存在干涉（{len(route['hard_conflicts'])} 处）")
    for item in route.get("inter_pipe_conflicts", []):
        result.append(f"{item['pipe_id_a']} / {item['pipe_id_b']} 管间净距 {item['minimum_clearance']:.2f} mm，小于要求 {item['required_clearance']:.2f} mm")
    for item in route.get("double_clamp_reports", []):
        if not item["valid"]:
            result.append(f"双管夹 {item['name']} 不满足约束")
    for item in route.get("clamp_segment_report", {}).get("segments", []):
        if not item["valid"]:
            result.append(f"{item['name']} 的金属直段未按序完整穿过前后挂点")
    if route.get("diagnostic_only"):
        result.append("未生成可建模的工程路线，不能导出")
    return list(dict.fromkeys(result))


def parameter_rows(pipe, route=None):
    """Return the full engineering card with explicit editable targets."""
    from main3 import physical_bends, engineered_segment_length
    spec = settings.PIPE_SPECS[pipe.pipe_spec]
    cover_id = COVERS[pipe.pipe_spec]
    cover = settings.PIPE_SPECS[cover_id]
    overrides = getattr(pipe, "engineering_parameters", {})
    max_bend_angle = float(overrides.get("bend_angle_maximum",
        getattr(settings, "ENGINEERING_PHYSICAL_MAX_BEND_ANGLE_DEG", 90.0)))
    rowno = list(COVERS).index(pipe.pipe_spec)+2
    rows = []

    def value(key, default):
        return overrides.get(key, default)

    def row(label, actual=None, recommended=None, minimum=None, cell="", unit="mm", status=None,
            actual_key=None, recommended_key=None, minimum_key=None, input_type="number",
            input_min=None, input_max=None):
        if status is None:
            status = "unknown" if actual is None else "normal"
            if isinstance(actual, (int, float)):
                if minimum is not None and actual + 1e-6 < minimum:
                    status = "warning"
                elif recommended is not None and actual + 1e-6 < recommended:
                    status = "advisory"
        rows.append(dict(label=label, actual=actual, recommended=recommended, minimum=minimum,
                         source=f"Sheet1!{cell}" if cell else "当前路线 / 配置", unit=unit, status=status,
                         actual_key=actual_key, recommended_key=recommended_key,
                         minimum_key=minimum_key, input_type=input_type,
                         input_min=input_min, input_max=input_max))

    for key, name, col, unit, edit_key in (("material", "金属牌号", "A", "", "metal_material"),
        ("outer_diameter", "金属外径", "B", "mm", "metal_outer_diameter"),
        ("wall_thickness", "金属壁厚", "C", "mm", "metal_wall_thickness"),
        ("inner_diameter", "金属内径", "D", "mm", "metal_inner_diameter")):
        row(name, value(edit_key, spec[key]), cell=f"{col}{rowno}", unit=unit,
            actual_key=None if route else edit_key, input_type="text" if not unit else "number")
    segments = route.get("segments", []) if route else []
    groups = [c["segments"] for c in (route or {}).get("component_segments", []) if c["kind"] == "aluminum"]
    grouped = [(g, physical_bends(g)) for g in groups]
    bends = [b for _,items in grouped for b in items]
    radius = min((b["radius"] for b in bends), default=None)
    straight = [sum(engineered_segment_length(s) for s in group[a["last_segment"]+1:b["first_segment"]]
                    if s["type"] == "line") for group,items in grouped for a,b in zip(items, items[1:])]
    row("金属最小弯曲半径", "直线段" if route and not bends else radius,
        recommended=value("metal_bend_radius_recommended", spec["recommended_bend_radius"]),
        minimum=value("metal_bend_radius_minimum", spec["minimum_bend_radius"]), cell=f"E{rowno}",
        recommended_key="metal_bend_radius_recommended", minimum_key="metal_bend_radius_minimum")
    if spec["minimum_bend_radius"] != spec["recommended_bend_radius"]:
        row("规划执行半径下限（含 1.5D）", value("metal_bend_radius_minimum", spec["minimum_bend_radius"]), unit="mm")
    row("最短弯间直线段", min(straight, default=None), value("straight_recommended", spec["straight_recommended"]),
        value("straight_minimum", spec["straight_minimum"]), f"F{rowno}",
        recommended_key="straight_recommended", minimum_key="straight_minimum")
    row("齿形最小内径", minimum=value("teeth_min_inner_diameter", TEETH[pipe.pipe_spec]), cell=f"G{min(rowno,4)}",
        minimum_key="teeth_min_inner_diameter")
    for key, name, col, unit, edit_key in (("material", "胶管型号", "H", "", "hose_material"),
        ("outer_diameter", "胶管外径", "I", "mm", "hose_outer_diameter"),
        ("wall_thickness", "胶管壁厚", "J", "mm", "hose_wall_thickness"),
        ("inner_diameter", "胶管内径", "", "mm", "hose_inner_diameter")):
        row(name, value(edit_key, cover[key]), cell=f"{col}{min(rowno,4)}" if col else "", unit=unit,
            actual_key=None if route else edit_key, input_type="text" if not unit else "number")
    hose = next((c for c in (route or {}).get("hose_layout", {}).get("components", []) if c["kind"] == "hose"), None)
    hose_radius = hose.get("spline_report") if hose else None
    actual = hose_radius.get("minimum_radius_lower_bound_mm") if hose_radius else None
    threshold = 3*float(value("hose_outer_diameter", cover["outer_diameter"]))
    row("胶管最小曲率半径（保守下界）", "直线，半径无限大" if hose_radius and hose_radius.get("is_straight") else actual,
        status="normal" if hose_radius and hose_radius.get("valid") else "unknown")
    row("胶管曲率要求（严格大于3倍外径）", f"> {threshold:g}", unit="mm")
    prefer_slack = value("hose_slack_preferred", False)
    row("优先预留 35 mm 胶管安装余量", prefer_slack, unit="",
        actual_key="hose_slack_preferred", input_type="checkbox")
    if hose_radius:
        row("胶管与原中心线偏差上界（参考）", hose_radius.get("max_deviation_upper_mm"))
        row("胶管长度变化", hose_radius.get("length_change_mm"))
        row("胶管与铝套共面误差", hose_radius.get("assembly_plane_error_mm", hose_radius.get("plane_max_error_mm")))
        row("胶管曲率校核方法", hose_radius.get("method"), unit="")
        row("胶管曲率校核状态", "通过" if hose_radius.get("valid") else "未通过", unit="")
    elif route:
        row("胶管规则版本", "旧工程，尚未完成 v3 样条复核", unit="", status="unknown")
    row("最小弯管角度", min((b["angle_deg"] for b in bends), default=None),
        value("bend_angle_recommended", 10.), value("bend_angle_minimum", 5.), "L2", "°",
        recommended_key="bend_angle_recommended", minimum_key="bend_angle_minimum")
    observed_max_angle = max((b["angle_deg"] for b in physical_bends(segments)), default=None)
    max_angle_status = "unknown" if observed_max_angle is None else (
        "warning" if observed_max_angle > max_bend_angle + 1e-6 else "normal")
    row("最大完整弯曲角度", observed_max_angle if route else max_bend_angle,
        minimum=max_bend_angle, unit="°", status=max_angle_status,
        actual_key=None if route else "bend_angle_maximum", input_min=0.1, input_max=179.9)
    row("工程显示采样间距", float(overrides.get("display_sample_step_mm", 8.0)), unit="mm",
        actual_key=None if route else "display_sample_step_mm", input_min=3.0, input_max=20.0)
    row("工程化校核采样间距", float(overrides.get("collision_sample_step_mm", 8.0)), unit="mm",
        actual_key=None if route else "collision_sample_step_mm", input_min=2.0, input_max=8.0)
    row("相邻焊点距离", recommended=value("weld_spacing_recommended", 30.), minimum=value("weld_spacing_minimum", 25.),
        cell="M2", recommended_key="weld_spacing_recommended", minimum_key="weld_spacing_minimum")
    row("阀座到弯管距离", recommended=value("valve_straight_recommended", 25.), minimum=value("valve_straight_minimum", 5.),
        cell="O2", recommended_key="valve_straight_recommended", minimum_key="valve_straight_minimum")
    row("齿形插入胶管长度", recommended=value("teeth_insert_length_recommended", 35.), minimum=value("teeth_insert_length_minimum", 35.),
        cell="Q2", recommended_key="teeth_insert_length_recommended", minimum_key="teeth_insert_length_minimum")
    back = settings.ALUMINUM_SLEEVE_BACK_LENGTHS[pipe.pipe_spec if rowno == 5 else cover_id]
    back_values = (route or {}).get("constraint_report", {}).get("aluminum_sleeve_back_lengths", [])
    row("铝套背部直线段", min((s["actual_mm"] for s in back_values), default=None),
        recommended=value("sleeve_back_recommended", back[0]), minimum=value("sleeve_back_minimum", back[1]),
        cell=f"R{rowno}", recommended_key="sleeve_back_recommended", minimum_key="sleeve_back_minimum")
    row("铝套轴线周边操作空间（最小净距）", (route or {}).get("constraint_report", {}).get("aluminum_sleeve_axis_clearance_actual"),
        recommended=value("sleeve_axis_clearance_recommended", 80.), minimum=value("sleeve_axis_clearance_minimum", 65.), cell="T2",
        recommended_key="sleeve_axis_clearance_recommended", minimum_key="sleeve_axis_clearance_minimum")
    rows[-1]["source"] += "；沿直铝套轴线取样，到环境硬障碍截线的最小距离，未扣铝套外半径。默认低于65 mm硬失败，65至不足80 mm为推荐警告；不是铝套长度或共面误差。"
    row("马鞍型号 / 实际尺寸", cell="C8:J13", unit="")
    if route:
        row("总长度", RouteCurve(segments).length)
        from v3_geometry import bend_counts
        row("弯曲数量（含胶管）", bend_counts(route.get("component_segments", []))["total_bend_count"], unit="处")
        row("起点直线段", route.get("geometry_report", {}).get("start_straight_length_mm"))
        row("终点直线段", route.get("geometry_report", {}).get("goal_straight_length_mm"))
    if hose:
        length = hose["length_mm"] if "length_mm" in hose else hose["end_s"]-hose["start_s"]
        minimum = value("hose_length_minimum", hose_entry(route, pipe).get("min_length_mm", 100))
        chord = (hose_radius or {}).get("chord_mm")
        if chord is None and hose.get("segments"):
            chord = math.dist(hose["segments"][0]["start"], hose["segments"][-1]["end"])
        row("胶管长度", length, minimum=minimum, minimum_key="hose_length_minimum",
            status="warning" if length <= 100.+1e-10 or length+1e-6 < minimum else "normal")
        row("两套口直线距离", chord)
        slack = max(0., length-chord) if chord is not None else None
        row("胶管安装余量 L − d", slack, recommended=settings.HOSE_SLACK_RECOMMENDED_MM if prefer_slack else None)
        if prefer_slack and slack is not None and slack < settings.HOSE_SLACK_RECOMMENDED_MM:
            row("距离推荐余量还差", settings.HOSE_SLACK_RECOMMENDED_MM-slack, status="advisory")
        row("胶管中心距起点（沿线）", (hose["start_s"]+hose["end_s"])/2)
        row("每端铝套长度", hose_entry(route, pipe)["sleeve_length_mm"])
    elif route is None:
        entries = getattr(pipe, "pipe_segments", ())
        entry = entries[0] if entries else default_hose(pipe.pipe_spec)
        row("胶管长度下限（本体须严格大于 100 mm）", minimum=value("hose_length_minimum", entry.get("min_length_mm", 100)),
            minimum_key="hose_length_minimum", input_min=100)
    row("实体外缘净距要求", value("required_clearance", pipe.required_clearance), actual_key="required_clearance")
    row("固定卡扣", " → ".join(c.name for c in getattr(pipe, "clamp_segments", ())) or "无", unit="")
    return rows


def route_view(route, pipe):
    curve = RouteCurve(route["segments"])
    overrides = getattr(pipe, "engineering_parameters", {})
    display_step = float(overrides.get("display_sample_step_mm", 8.0))
    entry = hose_entry(route, pipe)
    components = []
    for component in route.get("component_segments", []):
        local = RouteCurve(component["segments"])
        components.append({"kind": component["kind"], "color": component["color"],
                           "radius": component["outer_radius"],
                           "path": local.sample(step=display_step, arc_step_deg=4.0)[0].tolist(),
                           "start_s": component["start_s"], "end_s": component["end_s"]})
    return {"pipe_id": pipe.pipe_id, "color": "#c7b79d", "radius": pipe.planning_radius,
            "constraint_version": route.get("constraint_version"),
            "editor_waypoints": route.get("editor_waypoints", []),
            "edit_settings": route.get("edit_settings", {}),
            "route_version": route.get("route_version", ""),
            **curve.display(step=display_step, arc_step_deg=4.0), "fixedIntervals": fixed_intervals(route, pipe),
            "components": components, "hose": entry, "warnings": warnings_for(route),
            "parameters": parameter_rows(pipe, route), "exportable": route.get("exportable", False)}
