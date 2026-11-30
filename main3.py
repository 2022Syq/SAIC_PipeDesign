# -*- coding: utf-8 -*-
"""
Engineering pipe reconstruction from the main2 guide routes.

Outputs:
- outputs/route_engineered.json
- outputs/route_engineered.html
"""

from __future__ import annotations

import itertools
import json
import math
import time
from pathlib import Path

import numpy as np

import settings
from clamp_geometry import clamp_records, clamp_segment_report
from common_space import html_aspect_ratio, html_x_range, load_json, load_step_meshes_for_html, save_json
from hanger_utils import hard_waypoint_report, hanger_distance_report, settings_hanger_points
from hose_segments import COMPONENT_COLORS as DEFAULT_COMPONENT_COLORS, build_hose_layout
from main2 import (
    DualSectionModel,
    hard_conflict_report,
    joint_segment_allowed,
    joint_validate_path,
    section_polygons,
)


ROUTE_COLORS = ["#ef2929", "#111827", "#2563eb", "#16a34a", "#f97316"]
COMPONENT_COLORS = dict(getattr(settings, "ENGINEERING_COMPONENT_COLORS", DEFAULT_COMPONENT_COLORS))


class RouteEngineeringError(RuntimeError):
    def __init__(self, message, hose_candidate_rejections=None):
        super().__init__(message)
        self.hose_candidate_rejections = dict(hose_candidate_rejections or {})


class SleeveLayoutSearchError(RouteEngineeringError):
    """A sleeve check rejected at least one otherwise reconstructible candidate."""


def norm(v):
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    return v if n < 1e-9 else v / n


def dist(a, b) -> float:
    return float(np.linalg.norm(np.asarray(a, dtype=float) - np.asarray(b, dtype=float)))


def path_length(path: np.ndarray) -> float:
    return float(sum(dist(a, b) for a, b in zip(path[:-1], path[1:])))


def cumulative_lengths(path: np.ndarray) -> np.ndarray:
    path = np.asarray(path, dtype=float)
    if len(path) == 0:
        return np.asarray([], dtype=float)
    values = [0.0]
    for a, b in zip(path[:-1], path[1:]):
        values.append(values[-1] + dist(a, b))
    return np.asarray(values, dtype=float)


def _path_point_at_distance(path: np.ndarray, cumulative: np.ndarray, distance_s: float) -> np.ndarray:
    """Interpolate one centerline point at an arc-length position."""
    if len(path) == 0:
        return np.asarray([], dtype=float)
    if len(path) == 1:
        return np.asarray(path[0], dtype=float)
    target = min(max(float(distance_s), 0.0), float(cumulative[-1]))
    index = int(np.searchsorted(cumulative, target, side="right") - 1)
    index = min(max(index, 0), len(path) - 2)
    start = np.asarray(path[index], dtype=float)
    end = np.asarray(path[index + 1], dtype=float)
    span = float(cumulative[index + 1] - cumulative[index])
    ratio = 0.0 if span <= 1e-9 else (target - float(cumulative[index])) / span
    return start + ratio * (end - start)


def _section_boundary_distance(model: DualSectionModel, point: np.ndarray) -> float:
    """Return the smallest free-region boundary distance at one path point."""
    from shapely.geometry import Point

    distances = []
    for sections, axis_index, planar_indices in (
        (model.x_sections, 0, (1, 2)),
        (model.y_sections, 1, (0, 2)),
    ):
        values = model.x_values if axis_index == 0 else model.y_values
        section_index = int(np.argmin(np.abs(values - float(point[axis_index]))))
        section = sections[section_index]
        planar = Point(float(point[planar_indices[0]]), float(point[planar_indices[1]]))
        local = [
            float(planar.distance(polygon.boundary))
            for polygon in section.get("polys", [])
            if polygon.contains(planar) or polygon.touches(planar)
        ]
        distances.append(min(local) if local else 0.0)
    return min(distances) if distances else 0.0


def _hose_local_clearance_report(
    sampled_path: np.ndarray,
    layout: dict,
    collision_model: DualSectionModel | None,
    core_radius: float,
    engineered_segments: list[dict] | None = None,
) -> dict:
    """Check only local hose/sleeve intervals against the core free space.

    The section polygons already reserve ``core_radius``.  A component with a
    larger radius therefore needs only the additional radial margin here.
    This keeps the rest of the route planned as the 9 mm metal tube.
    """
    if collision_model is None or not layout.get("enabled"):
        return {"valid": True, "components": [], "minimum_margin_mm": None}
    path = np.asarray(sampled_path, dtype=float)
    cumulative = cumulative_lengths(path)
    reports = []
    for index, component in enumerate(layout.get("components", [])):
        if component.get("kind") not in {"hose", "sleeve"}:
            continue
        start_s = float(component.get("start_s", 0.0))
        end_s = float(component.get("end_s", start_s))
        sample_count = max(3, int(math.ceil(max(0.0, end_s - start_s) / 5.0)) + 1)
        sample_s = np.linspace(start_s, end_s, sample_count)
        from route_clearance import sample_engineered_envelope
        local_segments = component.get("segments") or (
            clip_engineered_segments(engineered_segments, start_s, end_s) if engineered_segments else [])
        if local_segments:
            envelope = sample_engineered_envelope(local_segments, step=5.)
            local_path = np.asarray(envelope["path"])
            envelope_error = float(envelope["collision_envelope_error_mm"])
        else:
            local_path = np.asarray([_path_point_at_distance(path, cumulative, value) for value in sample_s])
            envelope_error = 0.
        physical_radius = float(component.get("outer_radius", core_radius))
        collision_radius = physical_radius+envelope_error
        required_extra = max(0.0, collision_radius-float(core_radius))
        margins = [
            _section_boundary_distance(collision_model, point)
            - required_extra
            for point in local_path
        ]
        # The local larger components must also clear already reserved pipes;
        # static obstacle sections alone cannot detect hose-to-hose overlap.
        from route_clearance import check_route_clearance
        pipe_reports = [check_route_clearance(
            local_path.tolist(), collision_radius,
            reserved['path'], reserved['radius'], collision_model.required_clearance,
        ) for reserved in collision_model.reserved_routes]
        margins.extend(item['minimum_clearance'] - item['required_clearance'] for item in pipe_reports)
        reports.append({
            "index": index,
            "kind": component.get("kind"),
            "start_s_mm": start_s,
            "end_s_mm": end_s,
            "required_extra_radius_mm": required_extra,
            "physical_radius_mm": physical_radius,
            "collision_radius_mm": collision_radius,
            "collision_envelope_error_mm": envelope_error,
            "sampling_method": "bernstein_spline_chord_envelope" if envelope_error else "existing_line_arc_sampling",
            "environment_method": "existing_dual_section_samples_with_spline_envelope",
            "minimum_margin_mm": float(min(margins) if margins else 0.0),
            "valid": bool(margins and min(margins) >= -1e-6),
        })
    minimum_margin = min((item["minimum_margin_mm"] for item in reports), default=None)
    return {
        "valid": all(item["valid"] for item in reports),
        "components": reports,
        "minimum_margin_mm": minimum_margin,
    }


def _choose_hose_shape(layout, profile, params, model):
    """Choose among locally rebuilt material assemblies before publishing the engineered route."""
    from hose_replanning import iter_hose_candidates, hose_target_report
    from v3_geometry import sleeve_checks
    from pipe_ui.editing import ordered_waypoint_report

    targets = params.get("hose_targets", ())
    prefer = profile["hose_slack_preferred"]
    required = settings.HOSE_SLACK_RECOMMENDED_MM
    overrides = params.get("engineering_parameters") or {}
    ordered = params.get("ordered_waypoints", ())
    indices = [i for i, c in enumerate(layout["components"]) if c["kind"] == "hose"]
    for index in indices:
        base = layout["components"][index]
        original_valid = hose_target_report(base["segments"][0], targets)["valid"]
        best = layout if original_valid else None
        best_slack = base["spline_report"]["slack_mm"] if original_valid else -1.0
        if original_valid and (not prefer or best_slack >= required):
            continue
        segments = layout["engineered_segments"]
        route = {
            "segments": segments,
            "component_segments": layout["components"],
            "hose_layout": layout,
            "core_spec": profile["core_spec"],
            "engineering_parameters": overrides,
            "bend_radius": next(
                (
                    s["radius"]
                    for c in layout["components"]
                    if c["kind"] == "aluminum"
                    for s in c["segments"]
                    if s["type"] == "arc"
                ),
                profile["preferred_bend_radius"],
            ),
            "hard_waypoints": params.get("hard_waypoints", ()),
            "clamp_segments": params.get("clamp_segments", ()),
            "ordered_waypoints": ordered,
        }
        assignment = profile["pipe_segments"][base.get("entry_index", 0)]
        if not targets:
            route["fixed_hose_station"] = {
                key: assignment[key]
                for key in ("position_s_mm", "position_ratio")
                if assignment.get(key) is not None
            }
        for option in iter_hose_candidates(
            route,
            targets=targets,
            hose_index=index,
            tolerance=overrides.get("hose_fit_tolerance_mm", 1.0),
            cancelled=params.get("cancelled"),
            axis_allowed=(
                lambda point: _sleeve_axis_distance(
                    point, model, stop_at_minimum=profile["sleeve_axis_clearance_minimum"]
                )[0]
                >= profile["sleeve_axis_clearance_minimum"]
            )
            if model is not None
            else None,
        ):
            trial = option["hose_layout"]
            slack = trial["components"][index]["spline_report"]["slack_mm"]
            if best is not None and slack <= best_slack + 1e-8:
                continue
            segs = option["segments"]
            if not clamp_segment_report(segs, params.get("clamp_segments"), trial["components"])["valid"]:
                continue
            if ordered and not ordered_waypoint_report(segs, ordered, 0.1)["valid"]:
                continue
            protected = validate_hard_waypoint_geometry(
                segs,
                params.get("hard_waypoints", ()),
                params.get("hard_waypoint_min_straight_mm", 15.0),
                tangent_directions=params.get("hard_waypoint_tangent_directions"),
                tangent_tolerance_deg=params.get("hard_waypoint_tangent_tolerance_deg", 5.0),
            )
            if not protected["valid"]:
                continue
            sampled = np.asarray(option["engineered_path"])
            if model is not None:
                if not clearance_valid_path(model, sampled, params.get("hose_allow_soft", False)):
                    continue
                if not _hose_local_clearance_report(sampled, trial, model, params["pipe_radius"], segs)[
                    "valid"
                ]:
                    continue
            checked = validate_route_constraints(
                sampled,
                option,
                profile,
                model,
                trial,
                metal_segment_groups=[c["segments"] for c in trial["components"] if c["kind"] == "aluminum"],
                sleeve_specs=sleeve_checks(trial["components"], profile["core_spec"]),
            )
            if not checked["valid"]:
                continue
            best, best_slack = trial, slack
            if not prefer or slack >= required:
                break
        if best is None:
            return {**layout,"valid":False,"hard_failures":[*layout["hard_failures"],
                    {"rule":"hose_targets","reason":"胶管或对应接口无法按序经过指定点"}]}
        layout = best
    return layout


def _build_hose_layout_for_route(
    sampled_path: np.ndarray,
    pipe_segments,
    specs,
    engineered_segments,
    params: dict,
    collision_model: DualSectionModel | None,
) -> dict:
    """Build a local hose layout and slide it if the default center is tight."""
    # Material stations use the exact centerline arc length, never chord length.
    length = sum(engineered_segment_length(segment) for segment in engineered_segments)
    defaults = {
        "default_hose_length_options_mm": tuple(getattr(settings, "HOSE_LENGTH_OPTIONS_MM", (100.0,))),
        "default_hose_length_mm": float(getattr(settings, "DEFAULT_HOSE_LENGTH_MM", 100.0)),
        "default_sleeve_length_mm": float(getattr(settings, "DEFAULT_ALUMINUM_SLEEVE_LENGTH_MM", 30.0)),
        "default_sleeve_radial_clearance_mm": float(getattr(settings, "DEFAULT_SLEEVE_RADIAL_CLEARANCE_MM", 0.0)),
    }
    entries = [dict(item) for item in (pipe_segments or [])]
    # 100 mm in a saved configuration is a search seed. The newly generated
    # body must be strictly longer, including in narrow sleeve-placement windows.
    for item in entries:
        target = float(item.get("hose_length_mm", item.get("min_length_mm", defaults["default_hose_length_mm"])))
        if abs(target-100.) <= 1e-7:
            item["hose_length_mm"] = 100.00001
    overrides = dict(params.get("engineering_parameters") or {})
    core_spec = str(entries[0].get("core_spec", params.get("constraint_profile", {}).get("core_spec", ""))) if entries else ""
    cover_spec = str(entries[0].get("cover_spec", "")) if entries else ""
    from v3_geometry import effective_specs as resolve_specs, construct_layout, sleeve_checks, _straight_axis
    effective_specs = resolve_specs(core_spec, cover_spec, overrides) if entries else specs
    profile = params.get("constraint_profile") or (
        active_constraint_profile(core_spec, pipe_segments=entries, overrides=overrides) if entries else None)
    source_curve = None
    cancelled = params.get("cancelled", lambda: False)
    ordered = params.get("ordered_waypoints", [])
    preferred_ratio = params.get("replan_hose_ratio")
    preferred_center = length * (preferred_ratio if preferred_ratio is not None else .5)

    reference_intervals = params.get("hose_reference_intervals") or {}
    clamp_spans = clamp_segment_report(engineered_segments, params.get("clamp_segments"))["segments"]

    def build_at(centers=None, lengths=None, *, fit_slack=True, unit_tensions=False) -> dict:
        nonlocal source_curve
        if cancelled():
            raise RuntimeError("已取消全线重新规划")
        configured = [dict(item) for item in entries]
        for index, center in (centers or {}).items():
            configured[index]["position_s_mm"] = float(center)
        for index, body_length in (lengths or {}).items():
            configured[index]["hose_length_mm"] = float(body_length)
        layout = build_hose_layout(
            length,
            configured,
            effective_specs,
            engineered_segments,
            **defaults,
        )
        if layout.get("enabled") and any(
            item["kind"] != "aluminum" and span["valid"]
            and min(span["exit_s"], item["end_s"]) > max(span["entry_s"], item["start_s"]) + 1e-7
            for span in clamp_spans for item in layout["components"]
        ):
            layout["valid"] = False
            layout["hard_failures"].append({"rule": "clamp_segment", "reason": "胶管或铝套覆盖卡扣金属直线"})
            return layout
        if reference_intervals:
            hoses = {c["entry_index"]: c for c in layout["components"] if c["kind"] == "hose"}
            for index, (low, high) in reference_intervals.items():
                component = hoses.get(index)
                if not component or component["start_s"] > low+1e-7 or component["end_s"] < high-1e-7:
                    layout["valid"] = False
                    layout["hard_failures"].append({"rule": "hose_reference_coverage", "index": index,
                                                    "source_interval_mm": [low, high]})
                    return layout
        if layout.get("enabled"):
            try:
                # These fixed sleeve axes and their adjacent metal do not
                # change when only the hose is fitted. A witnessed hard failure
                # can reject this position before expensive Spline certificates;
                # every surviving position still receives the full final checks.
                from pipe_ui.geometry import RouteCurve
                if source_curve is None:
                    source_curve = RouteCurve(engineered_segments)
                temporary = []
                for component in layout.get("components", []):
                    pieces = source_curve.clip(component["start_s"], component["end_s"])
                    if component["kind"] == "sleeve":
                        pieces = [_straight_axis(pieces)]
                    elif component["kind"] == "aluminum":
                        pieces = [_straight_axis([piece]) if piece["type"] == "spline" else piece for piece in pieces]
                    temporary.append({**component, "segments": pieces})
                prechecks = sleeve_checks(temporary, core_spec)
                failure = None
                for sleeve in prechecks:
                    limits = _sleeve_back_length_limits(profile, sleeve["spec"])
                    if limits and sleeve["back_length"] + 1e-6 < float(limits[1]):
                        failure = {"rule": "aluminum_sleeve_back_length", "actual_mm": sleeve["back_length"],
                                   "minimum_mm": float(limits[1]), "spec": sleeve["spec"]}
                        break
                if failure is None and collision_model is not None:
                    minimum = float(profile.get("sleeve_axis_clearance_minimum",
                                                getattr(settings, "ALUMINUM_SLEEVE_AXIS_CLEARANCE_MINIMUM", 65.)))
                    for component in temporary:
                        if component["kind"] != "sleeve":
                            continue
                        for point in sample_engineered_segments(component["segments"], step=5., arc_step_deg=2.):
                            distance, name = _sleeve_axis_distance(point, collision_model, stop_at_minimum=minimum)
                            if distance < minimum:
                                failure = {"rule": "aluminum_sleeve_axis_clearance", "actual_mm": distance,
                                           "minimum_mm": minimum, "component": name,
                                           "measurement": "first_hard_failure_witness"}
                                break
                        if failure is not None:
                            break
                if failure is not None:
                    layout["valid"] = False
                    layout.setdefault("hard_failures", []).append({**failure, "stage": "sleeve_prefilter"})
                    return layout
                layout = construct_layout(engineered_segments, layout, effective_specs,
                    float(overrides.get("hose_fit_tolerance_mm", 1.0)), unit_tensions=unit_tensions)
            except ValueError as exc:
                layout["valid"] = False
                layout.setdefault("hard_failures", []).append({"rule": "hose_spline", "reason": str(exc)})
                return layout
        if (layout.get("valid") and layout.get("enabled") and params.get("search_hose_shapes")
                and (params.get("hose_targets") or fit_slack and profile["hose_slack_preferred"])):
            layout = _choose_hose_shape(layout, profile, params, collision_model)
        final_segments = layout.get("engineered_segments", engineered_segments)
        final_path = sample_engineered_segments(final_segments, step=5.0, arc_step_deg=2.0)
        local = _hose_local_clearance_report(
            final_path,
            layout,
            collision_model,
            float(params.get("pipe_radius", 0.0)),
            final_segments,
        )
        layout["local_clearance"] = local
        if not local["valid"]:
            layout['valid'] = False
            layout.setdefault("hard_failures", []).append({
                "rule": "hose_local_clearance",
                "minimum_margin_mm": local["minimum_margin_mm"],
                "action": "search_position_or_reject",
            })
        if layout.get("enabled") and layout.get("engineered_segments"):
            # A position is not feasible until its actual straight sleeves
            # satisfy operating-space limits; otherwise keep searching positions.
            sleeves = sleeve_checks(layout["components"], core_spec)
            checked = validate_route_constraints(final_path, {"segments": final_segments}, profile,
                collision_model, None, metal_segment_groups=[c["segments"] for c in layout["components"]
                if c["kind"] == "aluminum"], sleeve_specs=sleeves)
            failures = checked["hard_failures"]
            if not clamp_segment_report(final_segments, params.get("clamp_segments"), layout["components"])["valid"]:
                failures.append({"rule": "clamp_segment", "reason": "胶管成形后卡扣金属直线不完整"})
            protected = validate_hard_waypoint_geometry(final_segments, params.get("hard_waypoints", []),
                float(params.get("hard_waypoint_min_straight_mm", 15.)),
                tangent_directions=params.get("hard_waypoint_tangent_directions"),
                tangent_tolerance_deg=float(params.get("hard_waypoint_tangent_tolerance_deg", 5.)))
            if not protected["valid"]:
                failures.append({"rule": "hose_protected_waypoint", "reason": "胶管布局覆盖固定挂点直线区"})
            if ordered:
                from pipe_ui.editing import ordered_waypoint_report
                if not ordered_waypoint_report(final_segments, ordered, .1)["valid"]:
                    failures.append({"rule": "hose_editor_waypoint", "reason": "胶管成形后途径点超出 0.1 mm 或顺序改变"})
            if lengths and collision_model is not None and not failures:
                # Replacing multiple bends can cross the obstacle between two
                # clear supports. Test the final path before choosing this span.
                step = float(params.get("collision_sample_step_mm", 8.))
                path = sample_engineered_segments(final_segments, step=step, arc_step_deg=2.)
                clearance = joint_validate_path(collision_model, path, sample_step=step)
                if (clearance["hard_bad_segments"] or clearance["inter_pipe_bad_segments"]
                        or clearance["soft_bad_segments"] and not params.get("hose_allow_soft", False)):
                    failures.append({"rule": "hose_route_clearance"})
            layout["hard_failures"].extend(failures)
            layout["valid"] = layout["valid"] and not failures
        return layout

    if not entries:
        return build_at()
    automatic = [i for i, item in enumerate(entries)
                 if item.get("position_s_mm") is None and item.get("position_ratio") is None]
    initial_centers = {i: preferred_center for i in automatic} if preferred_ratio is not None else {}
    initial = build_at(initial_centers, fit_slack=False)
    if not initial.get("enabled") or not initial.get("components"):
        return initial

    from hose_stations import straight_runs, center_intervals, center_choices, clearance_runs, natural_bend_stations
    from pipe_ui.geometry import RouteCurve
    if source_curve is None:
        source_curve = RouteCurve(engineered_segments)
    runs = straight_runs(source_curve)
    sleeves = {c["entry_index"]: c for c in initial["components"] if c["kind"] == "sleeve"}
    hoses = {c["entry_index"]: c for c in initial["components"] if c["kind"] == "hose"}
    spans, backs, ranges, refined_ranges = {}, {}, {}, {}
    axis_cache = {}
    minimum = float(profile.get("sleeve_axis_clearance_minimum", settings.ALUMINUM_SLEEVE_AXIS_CLEARANCE_MINIMUM))
    axis_step = min(5., max(.5, min(c["length_mm"] for c in sleeves.values())))

    def axis_windows(index):
        if index not in axis_cache:
            start, end = runs[index][:2]
            if cancelled():
                raise RuntimeError("已取消全线重新规划")
            axis_cache[index] = [(start, end)] if collision_model is None else clearance_runs(source_curve, start, end,
                lambda point: _sleeve_axis_distance(point, collision_model, stop_at_minimum=minimum)[0],
                minimum, axis_step)
        return axis_cache[index]

    for i, item in enumerate(entries):
        sleeve = sleeves[i]["length_mm"]
        # Material lengths already validated by build_hose_layout. A fitted
        # Connect, if present on a failed layout, may have a different length.
        hose = float(item.get("hose_length_mm", item.get("min_length_mm", item.get(
            "hose_length_requirement_mm", defaults["default_hose_length_mm"]))))
        spans[i] = hose/2.+sleeve
        back_spec = core_spec if core_spec == "metal_19_05" else item["cover_spec"]
        limits = _sleeve_back_length_limits(profile, back_spec)
        backs[i] = float(limits[1]) if limits else 0.
    fixed = {i: hoses[i]["position_s_mm"] for i in hoses if i not in automatic}
    bends = [(source_curve.marks[b["first_segment"]], source_curve.marks[b["last_segment"]+1], b["angle_deg"])
             for b in physical_bends(engineered_segments)] if params.get("search_hose_shapes") else []
    # First try the original turning portions. Only explicit slack or drag
    # requests may subsequently change adjacent metal to create a different bend.
    natural = None
    natural_rank = None
    terminal_side = (params.get("endpoint_hose_support") or {}).get("side")
    tested_natural = 0
    if bends and not params.get("hose_targets"):
        choices = {}
        for i in range(len(entries)):
            sleeve = sleeves[i]["length_mm"]
            choices[i] = natural_bend_stations(source_curve, runs, bends, 2*(spans[i]-sleeve),
                sleeve, backs[i], preferred_center, axis_windows=axis_windows, reference=reference_intervals.get(i),
                fixed_center=fixed.get(i), prefer_slack=settings.HOSE_SLACK_RECOMMENDED_MM
                if profile["hose_slack_preferred"] else 0., terminal_side=terminal_side)
        # Start at the best natural station for each hose. Also allow other
        # assignments to stay where they are when only one can take a bend.
        defaults_at = {i: (None, hoses[i]["position_s_mm"], 2*(spans[i]-sleeves[i]["length_mm"]), 0, 0.)
                       for i in choices}
        sets = [tuple(items[0] if items else defaults_at[i] for i, items in choices.items())]
        for i, items in choices.items():
            sets.extend(tuple(option if i == j else defaults_at[j] for j in choices) for option in items)
        seen_natural = set()
        for selection, unit_tensions in itertools.product(sets, (False, True) if terminal_side else (False,)):
            key = tuple((round(s[1], 6), round(s[2], 6)) for s in selection)
            key = (key, unit_tensions)
            if key in seen_natural or not any(s[3] for s in selection):
                continue
            seen_natural.add(key)
            centers = {i: s[1] for i, s in enumerate(selection) if i in automatic}
            lengths = {i: s[2] for i, s in enumerate(selection)}
            candidate = build_at(centers, lengths, fit_slack=False, unit_tensions=unit_tensions)
            tested_natural += 1
            if not candidate["valid"]:
                continue
            bodies = [c for c in candidate["components"] if c["kind"] == "hose"]
            if any(c["spline_report"]["is_straight"] for c in bodies if selection[c["entry_index"]][3]):
                continue
            # Preserve explicitly selected final material stations. Source
            # arclength can shorten slightly after the native curve is fitted.
            requested = {i: (entries[i]["position_s_mm"] if entries[i].get("position_s_mm") is not None else
                             candidate["path_length_mm"]*entries[i]["position_ratio"]) for i in fixed}
            if any(abs(requested[c["entry_index"]]-(c["start_s"]+c["end_s"])/2) > .1
                   for c in bodies if c["entry_index"] in fixed):
                continue
            slack = min(c["spline_report"]["slack_mm"] for c in bodies)
            rank = (-slack,)
            if terminal_side:
                # Only compare alternate spans around this same terminal turn.
                # The curvature cost is in mm and is bounded by one required
                # bend radius. Extending a hose with the same peak earns nothing.
                report = bodies[0]["spline_report"]
                radius_cost = report["minimum_mm"]**2 / report["minimum_radius_lower_bound_mm"]
                rank = (max(0., settings.HOSE_SLACK_RECOMMENDED_MM-slack) if profile["hose_slack_preferred"] else 0.,
                        candidate["path_length_mm"] + radius_cost, report["max_deviation_upper_mm"])
            if natural_rank is None or rank < natural_rank:
                natural = (slack, candidate, selection, centers, lengths)
                natural_rank = rank
            if not terminal_side and (not profile["hose_slack_preferred"] or slack >= settings.HOSE_SLACK_RECOMMENDED_MM):
                break
        if natural:
            slack, selected, selection, centers, lengths = natural
            if profile["hose_slack_preferred"] and slack < settings.HOSE_SLACK_RECOMMENDED_MM:
                shaped = build_at(centers, lengths)
                if shaped["valid"]:
                    selected = shaped
            changed_metal = sum(len(physical_bends(c["segments"])) for c in selected["components"]
                                if c["kind"] == "aluminum") > len(bends)-sum(s[3] for s in selection)
            selected["position_search"] = {"termination": "slack_reshape" if changed_metal else "natural_bend",
                "positions_tested": tested_natural+1, "source_bends_replaced": sum(s[3] for s in selection),
                "source_bend_angle_deg": sum(s[4] for s in selection),
                "source_length_mm": sum(s[2] for s in selection if s[3])}
            for component in selected["components"]:
                if component.get("entry_index") in automatic:
                    component["position_mode"] = "auto_search"
            return selected

    if profile["hose_slack_preferred"] and initial.get("valid") and params.get("search_hose_shapes"):
        initial = build_at(initial_centers)
    if not automatic or initial.get("valid"):
        initial["position_search"] = {"positions_tested": tested_natural+1,
            "termination": "accepted" if initial.get("valid") else "fixed_or_unavailable_layout"}
        return initial

    for i in range(len(entries)):
        sleeve = sleeves[i]["length_mm"]
        hose = 2*(spans[i]-sleeve)
        ranges[i] = center_intervals(runs, hose, sleeve, backs[i], reference_intervals.get(i))
        if collision_model is not None and i in automatic:
            refined_ranges[i] = center_intervals(runs, hose, sleeve, backs[i], reference_intervals.get(i), axis_windows)

    def placements(remaining, chosen, options):
        if cancelled():
            raise RuntimeError("已取消全线重新规划")
        if not remaining:
            yield {i: chosen[i] for i in automatic}
            return
        index, *rest = remaining
        windows = options[index]
        for span in clamp_spans:
            if span["valid"]:
                windows = [(a, b) for lo, hi in windows
                           for a, b in ((lo, min(hi, span["entry_s"]-spans[index])),
                                        (max(lo, span["exit_s"]+spans[index]), hi)) if a <= b]
        for other, center in chosen.items():
            # Both sleeves may measure the same intervening straight metal.
            distance = spans[index]+spans[other]+max(backs[index], backs[other])
            windows = [(a, b) for lo, hi in windows
                       for a, b in ((lo, min(hi, center-distance)), (max(lo, center+distance), hi))
                       if a <= b]
        for center in center_choices(windows, preferred_center, spans[index], length):
            yield from placements(rest, {**chosen, index: center}, options)

    def layout_score(layout):
        hose_radius_failures = [
            item for item in layout.get("hard_failures", [])
            if item.get("rule") == "hose_bend_radius"
        ]
        radius_margin = min((
            float(item.get("minimum_actual_radius_mm", 0.0)) - float(item.get("minimum_mm", 0.0))
            for item in hose_radius_failures
        ), default=float("inf"))
        margin = layout.get("local_clearance", {}).get("minimum_margin_mm")
        local_margin = float(margin) if margin is not None else float("inf")
        return (int(bool(layout.get("valid"))), -len(layout.get("hard_failures", [])), radius_margin, local_margin)

    best_centers, best_layout = {}, initial
    rejected, count = {}, tested_natural

    def record(tested):
        nonlocal count
        count += 1
        for failure in tested.get("hard_failures", []):
            rule = failure.get("rule", "unknown")
            rejected[rule] = rejected.get(rule, 0)+1

    record(initial)
    seen = {tuple(preferred_center for _ in automatic)}
    for options in ([refined_ranges, ranges] if refined_ranges else [ranges]):
        for centers in placements(automatic, fixed, options):
            key = tuple(centers[i] for i in automatic)
            if key in seen:
                continue
            seen.add(key)
            candidate = build_at(centers)
            record(candidate)
            if layout_score(candidate) > layout_score(best_layout):
                best_centers, best_layout = centers, candidate
            if candidate.get("valid"):
                break
        if best_layout.get("valid"):
            break
    best_layout["position_search"] = {"positions_tested": count,
        "rejection_counts": rejected,
        "termination": "accepted" if best_layout.get("valid") else "positions_exhausted"}
    for index, best_center in best_centers.items():
        if abs(best_center-preferred_center) <= 1e-6:
            continue
        best_layout.setdefault("warnings", []).append({
            "rule": "hose_position_auto_shifted",
            "index": index, "requested_center_s_mm": preferred_center,
            "selected_center_s_mm": best_center,
            "action": "shifted_for_bend_radius_and_clearance",
        })
        for component in best_layout.get("components", []):
            if component.get("entry_index") == index and component.get("position_mode") == "manual_s":
                component["position_mode"] = "auto_search"
    return best_layout


def active_constraint_profile(spec_id: str | None = None, envelope_radius: float | None = None,
                              pipe_segments=None, overrides=None) -> dict:
    """Resolve the selected air-conditioning pipe rules for this run.

    Segment assignments are applied along the generated metal-core route.
    Local hose and sleeve envelopes are carried by the component geometry and
    do not replace the continuous metal-core planning radius.
    """
    spec_id = str(spec_id or getattr(settings, "ACTIVE_PIPE_SPEC", ""))
    specs = getattr(settings, "PIPE_SPECS", {})
    if spec_id not in specs:
        raise ValueError(f"ACTIVE_PIPE_SPEC is not defined: {spec_id}")
    overrides = dict(overrides or {})
    spec = dict(specs[spec_id])
    if spec.get("kind") != "metal":
        raise ValueError("ACTIVE_PIPE_SPEC must identify the continuous metal core")
    source_pipe_segments = list(getattr(settings, "PIPE_SEGMENTS", []) if pipe_segments is None else pipe_segments)
    if pipe_segments is None:
        spec_ids = sorted(getattr(settings, "selected_pipe_spec_ids", lambda: {spec_id})())
    else:
        spec_ids = {spec_id}
        for segment in pipe_segments:
            spec_ids.add(str(segment.get("core_spec", spec_id)))
            if segment.get("cover_spec"):
                spec_ids.add(str(segment["cover_spec"]))
        unknown = spec_ids.difference(specs)
        if unknown:
            raise ValueError(f"Unknown pipe specs: {sorted(unknown)}")
        spec_ids = sorted(spec_ids)
    # 当前运行按一个主动金属规格工程化；局部胶管规格由 hose_layout
    # 应用到对应的中心线区间，中心线路径仍按连续金属芯规划。
    # SAAA 金属半径是最低要求。工程师可提高此下限，但不能低于规格表值。
    # preferred 不限制最终半径上限，大转角搜索可以选用更大的统一半径。
    spec_radius_min = float(spec.get("minimum_bend_radius", 0.0))
    hard_min = max(spec_radius_min, float(overrides.get("metal_bend_radius_minimum", spec_radius_min)))
    preferred = max(float(overrides.get("metal_bend_radius_recommended", spec.get("recommended_bend_radius", 0.0))), hard_min)
    spec_straight_min = float(spec.get("straight_minimum") or 0.0)
    straight_minimum = max(spec_straight_min, float(overrides.get("straight_minimum", spec_straight_min)))
    straight_recommended = max(
        straight_minimum,
        float(overrides.get("straight_recommended", spec.get("straight_recommended") or 0.0)),
    )
    bend_angle_maximum = float(overrides.get(
        "bend_angle_maximum",
        getattr(settings, "ENGINEERING_PHYSICAL_MAX_BEND_ANGLE_DEG", 90.0),
    ))
    if not math.isfinite(bend_angle_maximum) or not 0.0 < bend_angle_maximum < 180.0:
        raise ValueError("bend_angle_maximum must be greater than 0 and less than 180 degrees")
    normalized_segments = []
    for index, raw_segment in enumerate(source_pipe_segments):
        segment = dict(raw_segment)
        cover_spec = str(segment.get("cover_spec", ""))
        if cover_spec in specs and specs[cover_spec].get("kind") == "hose":
            segment["minimum_bend_radius_mm"] = 3*float(overrides.get(
                "hose_outer_diameter", specs[cover_spec]["outer_diameter"]))
        normalized_segments.append(segment)
    cover_ids = [str(segment.get("cover_spec")) for segment in normalized_segments if segment.get("cover_spec")]
    from v3_geometry import effective_specs
    effective_specs(spec_id, cover_ids[0] if cover_ids else None, overrides)
    return {
        "active_spec": spec_id,
        "core_spec": spec_id,
        "cover_spec": cover_ids[0] if len(cover_ids) == 1 else cover_ids,
        "kind": spec.get("kind", "metal"),
        "flexibility": spec.get("flexibility", "rigid"),
        "preferred_bend_radius": preferred,
        "minimum_bend_radius": hard_min,
        "envelope_radius": float(
            envelope_radius
            if envelope_radius is not None
            else getattr(settings, "ROUTE_MAX_ENVELOPE_RADIUS", float(spec["outer_diameter"]) / 2.0)
        ),
        "core_outer_radius": float(overrides.get("metal_outer_diameter", spec["outer_diameter"])) / 2.0,
        "straight_recommended": straight_recommended or None,
        "straight_minimum": straight_minimum or None,
        "hose_slack_preferred": overrides.get("hose_slack_preferred", False),
        "bend_angle_recommended": float(overrides.get("bend_angle_recommended", getattr(settings, "BEND_ANGLE_RECOMMENDED_DEG", 10.0))),
        "bend_angle_minimum": float(overrides.get("bend_angle_minimum", getattr(settings, "BEND_ANGLE_MINIMUM_DEG", 5.0))),
        "bend_angle_maximum": bend_angle_maximum,
        "weld_spacing_recommended": float(overrides.get("weld_spacing_recommended", getattr(settings, "WELD_SPACING_RECOMMENDED", 30.0))),
        "weld_spacing_minimum": float(overrides.get("weld_spacing_minimum", getattr(settings, "WELD_SPACING_MINIMUM", 25.0))),
        "valve_straight_recommended": float(overrides.get("valve_straight_recommended", getattr(settings, "VALVE_STRAIGHT_RECOMMENDED", 25.0))),
        "valve_straight_minimum": float(overrides.get("valve_straight_minimum", getattr(settings, "VALVE_STRAIGHT_MINIMUM", 5.0))),
        "sleeve_axis_clearance_recommended": float(overrides.get("sleeve_axis_clearance_recommended", getattr(settings, "ALUMINUM_SLEEVE_AXIS_CLEARANCE_RECOMMENDED", 80.0))),
        "sleeve_axis_clearance_minimum": float(overrides.get("sleeve_axis_clearance_minimum", getattr(settings, "ALUMINUM_SLEEVE_AXIS_CLEARANCE_MINIMUM", 65.0))),
        **{key: float(overrides[key]) for key in ("sleeve_back_minimum", "sleeve_back_recommended")
           if key in overrides},
        "spec_ids": spec_ids,
        "pipe_segments": normalized_segments,
    }


def turn_angle_degrees(prev_pt: np.ndarray, vertex: np.ndarray, next_pt: np.ndarray) -> float:
    """Return the physical direction change at a control point."""
    incoming = norm(np.asarray(vertex, dtype=float) - np.asarray(prev_pt, dtype=float))
    outgoing = norm(np.asarray(next_pt, dtype=float) - np.asarray(vertex, dtype=float))
    dot = max(-1.0, min(1.0, float(np.dot(incoming, outgoing))))
    return float(math.degrees(math.acos(dot)))


def merge_small_turns(path: np.ndarray, minimum_turn_deg: float, preserve_points=None) -> np.ndarray:
    """Remove small interior turns without changing the endpoint directions."""
    points = remove_close_points(np.asarray(path, dtype=float), 1e-6)
    if len(points) <= 2:
        return points
    changed = True
    while changed and len(points) > 2:
        changed = False
        keep = [points[0]]
        for index in range(1, len(points) - 1):
            # 两端相邻控制点定义用户指定的切向，不能按小角度抖动删除。
            if index == 1 or index == len(points) - 2:
                keep.append(points[index])
                continue
            if any(dist(points[index], point) <= 1e-6 for point in (preserve_points or [])):
                keep.append(points[index])
                continue
            angle = turn_angle_degrees(points[index - 1], points[index], points[index + 1])
            if angle + 1e-6 < float(minimum_turn_deg):
                changed = True
                continue
            keep.append(points[index])
        keep.append(points[-1])
        points = np.asarray(keep, dtype=float)
    return points


def adjust_endpoint_small_turns(path: np.ndarray, minimum_turn_deg: float) -> np.ndarray:
    """Slide a small end bend along its prescribed tangent to the minimum angle."""
    points = np.asarray(path, dtype=float).copy()
    if len(points) < 4:
        return points
    for endpoint, anchor, connector in ((0, 1, 2), (-1, -2, -3)):
        turn = turn_angle_degrees(points[endpoint], points[anchor], points[connector])
        if not 1e-3 <= turn < minimum_turn_deg:
            continue
        direction = norm(points[anchor] - points[endpoint])
        offset = points[connector] - points[endpoint]
        axial = float(np.dot(offset, direction))
        lateral = float(np.linalg.norm(offset - axial * direction))
        # 30 mm 是规划锚点长度，不是成形端部直线硬下限。只沿原切向移动
        # 转弯控制点，使圆角达到可制造最小弯角；端点与方向完全保持。
        distance = axial - lateral / math.tan(math.radians(minimum_turn_deg))
        if distance > 1e-6:
            points[anchor] = points[endpoint] + distance * direction
    return points


def physical_bends(segments: list[dict]) -> list[dict]:
    """Group contiguous pieces of the same circle into one manufacturing bend."""
    bends = []
    for index, segment in enumerate(segments):
        if segment.get("type") != "arc":
            continue
        if (bends and bends[-1]["last_segment"] == index - 1
                and dist(bends[-1]["center"], segment["center"]) < 1e-5
                and abs(bends[-1]["radius"] - float(segment["radius"])) < 1e-6):
            bends[-1]["last_segment"] = index
            bends[-1]["angle_deg"] += abs(float(segment["angle_deg"]))
        else:
            bends.append({
                "first_segment": index, "last_segment": index,
                "center": segment["center"], "radius": float(segment["radius"]),
                "angle_deg": abs(float(segment["angle_deg"])),
            })
    return bends


def project_point_to_path(point, path: np.ndarray) -> tuple[float, float]:
    """Return (distance along centerline, distance to centerline)."""
    point = np.asarray(point, dtype=float)
    best_s = 0.0
    best_d = float("inf")
    lengths = cumulative_lengths(path)
    for index, (a, b) in enumerate(zip(path[:-1], path[1:])):
        ab = b - a
        denom = float(np.dot(ab, ab))
        t = 0.0 if denom < 1e-12 else max(0.0, min(1.0, float(np.dot(point - a, ab) / denom)))
        candidate = a + t * ab
        distance = dist(point, candidate)
        if distance < best_d:
            best_d = distance
            best_s = float(lengths[index] + t * math.sqrt(denom))
    return best_s, best_d


def _sleeve_back_length_limits(profile, spec_id):
    lengths = getattr(settings, "ALUMINUM_SLEEVE_BACK_LENGTHS", {}).get(spec_id)
    if lengths:
        return (profile.get("sleeve_back_recommended", lengths[0]),
                profile.get("sleeve_back_minimum", lengths[1]))
    return None


def _sleeve_axis_distance(point, collision_model, *, stop_at_minimum=None):
    """Full nearest raw obstacle distance, or a hard-failure witness for pruning.

    The optional stop never certifies acceptance or claims the witness is the
    global minimum. The complete final report calls this without an early stop.
    """
    best, best_name = float("inf"), None
    if not hasattr(collision_model, "_sleeve_obstacles"):
        collision_model._sleeve_obstacles = {}
    for values, sections, axis, planar in (
        (collision_model.x_values, collision_model.x_sections, 0, (1, 2)),
        (collision_model.y_values, collision_model.y_sections, 1, (0, 2)),
    ):
        index = int(np.argmin(np.abs(values-float(point[axis]))))
        point_2d = [float(point[planar[0]]), float(point[planar[1]])]
        key = axis, index
        if key not in collision_model._sleeve_obstacles:
            obstacles = []
            for component in sections[index].get("raw", {}).get("hard_obstacle_section_lines", []):
                lines = [np.asarray(line, dtype=float) for line in component.get("lines", []) if len(line) >= 2]
                if not lines:
                    obstacles.append(component)
                    continue
                starts = np.concatenate([line[:-1] for line in lines])
                delta = np.concatenate([np.diff(line, axis=0) for line in lines])
                squares = np.einsum("ij,ij->i", delta, delta)
                inverse = np.divide(1., squares, out=np.zeros_like(squares), where=squares >= 1e-12)
                obstacles.append({**component, "_distance_segments": (starts, delta, inverse)})
            collision_model._sleeve_obstacles[key] = obstacles
        for component in collision_model._sleeve_obstacles[key]:
            distance = (distance_to_component_lines(point_2d, component) if stop_at_minimum is None else
                        distance_to_component_lines(point_2d, component, stop_at_minimum=stop_at_minimum))
            if distance < best:
                best, best_name = distance, component.get("name")
            if stop_at_minimum is not None and best < stop_at_minimum:
                return best, best_name
    return best, best_name


def validate_route_constraints(
    path: np.ndarray,
    engineered: dict,
    profile: dict,
    collision_model=None,
    hose_layout: dict | None = None,
    metal_segment_groups: list[list[dict]] | None = None,
    sleeve_specs: list[dict] | None = None,
) -> dict:
    """Check the confirmed air-conditioning constraints on one centerline."""
    path = np.asarray(path, dtype=float)
    hard_failures = []
    warnings = []

    if hose_layout:
        hard_failures.extend(hose_layout.get("hard_failures", []))
        warnings.extend(hose_layout.get("warnings", []))
        if profile.get("hose_slack_preferred", False):
            for component in hose_layout.get("components", []):
                slack = component.get("spline_report", {}).get("slack_mm")
                if component["kind"] == "hose" and slack is not None and slack < settings.HOSE_SLACK_RECOMMENDED_MM:
                    warnings.append({"rule": "hose_slack", "actual_mm": slack,
                                     "recommended_mm": settings.HOSE_SLACK_RECOMMENDED_MM})

    # Manual editing replaces metal with local hose/sleeve intervals. Its metal
    # checks must use those actual intervals rather than the continuous planner core.
    groups = [engineered.get("segments", [])] if metal_segment_groups is None else metal_segment_groups
    arc_radii = [float(seg.get("radius", 0.0)) for group in groups for seg in group if seg.get("type") == "arc"]
    minimum_radius = min(arc_radii) if arc_radii else None
    if minimum_radius is not None and minimum_radius + 1e-6 < profile["minimum_bend_radius"]:
        hard_failures.append({
            "rule": "bend_radius",
            "actual_mm": minimum_radius,
            "minimum_mm": profile["minimum_bend_radius"],
        })
    if arc_radii and max(arc_radii) - min(arc_radii) > 1e-6:
        hard_failures.append({
            "rule": "uniform_bend_radius",
            "radii_mm": arc_radii,
            "maximum_spread_mm": max(arc_radii) - min(arc_radii),
        })

    # 验收真实成形弯角，不能以控制点已简化代替验收；同圆分弧仍是一个弯。
    grouped_bends = [(group, physical_bends(group)) for group in groups]
    bends = [bend for _, items in grouped_bends for bend in items]
    route_bends = physical_bends(engineered.get("segments", []))
    minimum_bend_angle = float(profile.get("bend_angle_minimum", getattr(settings, "BEND_ANGLE_MINIMUM_DEG", 5.0)))
    recommended_bend_angle = float(profile.get("bend_angle_recommended", getattr(settings, "BEND_ANGLE_RECOMMENDED_DEG", 10.0)))
    maximum_bend_angle = float(profile.get(
        "bend_angle_maximum", getattr(settings, "ENGINEERING_PHYSICAL_MAX_BEND_ANGLE_DEG", 90.0)
    ))
    for index, bend in enumerate(bends):
        if bend["angle_deg"] + 1e-6 < minimum_bend_angle:
            hard_failures.append({"rule": "bend_angle", "bend_index": index,
                                  "actual_deg": bend["angle_deg"], "minimum_deg": minimum_bend_angle})
        elif bend["angle_deg"] + 1e-6 < recommended_bend_angle:
            warnings.append({"rule": "bend_angle", "bend_index": index,
                             "actual_deg": bend["angle_deg"], "recommended_deg": recommended_bend_angle})
    # Maximum is a full-route manufacturing limit. Keep its basis on the source
    # centerline so a material/component clip cannot split one bend into two.
    for index, bend in enumerate(route_bends):
        if bend["angle_deg"] > maximum_bend_angle + 1e-6:
            hard_failures.append({"rule": "bend_angle_maximum", "bend_index": index,
                                  "actual_deg": bend["angle_deg"], "maximum_deg": maximum_bend_angle})
    for group, left, right in ((group, left, right) for group, items in grouped_bends for left, right in zip(items[:-1], items[1:])):
        line_length = sum(
            dist(middle["start"], middle["end"])
            for middle in group[left["last_segment"] + 1:right["first_segment"]]
            if middle.get("type") == "line"
        )
        required = profile.get("straight_minimum")
        recommended = profile.get("straight_recommended")
        if required is not None and line_length + 1e-6 < float(required):
            hard_failures.append({"rule": "bend_spacing", "actual_mm": line_length, "minimum_mm": float(required)})
        elif recommended is not None and line_length < float(recommended):
            warnings.append({"rule": "bend_spacing", "actual_mm": line_length, "recommended_mm": float(recommended)})

    # 焊点、阀座和铝套位置由 settings 明确提供后才执行，不从 CATProduct 猜测。
    for point in getattr(settings, "WELD_POINTS", []):
        s, error = project_point_to_path(point, path)
        if error > 5.0:
            warnings.append({"rule": "weld_point_projection", "distance_mm": error, "s_mm": s})
    weld_s = sorted(project_point_to_path(point, path)[0] for point in getattr(settings, "WELD_POINTS", []))
    for a, b in zip(weld_s[:-1], weld_s[1:]):
        spacing = b - a
        if spacing < float(profile.get("weld_spacing_minimum", getattr(settings, "WELD_SPACING_MINIMUM", 25.0))):
            hard_failures.append({"rule": "weld_spacing", "actual_mm": spacing, "minimum_mm": float(profile.get("weld_spacing_minimum", getattr(settings, "WELD_SPACING_MINIMUM", 25.0)))})
        elif spacing < float(profile.get("weld_spacing_recommended", getattr(settings, "WELD_SPACING_RECOMMENDED", 30.0))):
            warnings.append({"rule": "weld_spacing", "actual_mm": spacing, "recommended_mm": float(profile.get("weld_spacing_recommended", getattr(settings, "WELD_SPACING_RECOMMENDED", 30.0)))})

    for point in getattr(settings, "VALVE_SEATS", []):
        valve_s, error = project_point_to_path(point, path)
        if error > 5.0:
            warnings.append({"rule": "valve_seat_projection", "distance_mm": error})
        bend_intervals = []
        segment_s = 0.0
        for segment in engineered.get("segments", []):
            if segment.get("type") == "arc":
                arc_start = segment_s
                segment_s += abs(math.radians(float(segment.get("angle_deg", 0.0))) * float(segment.get("radius", 0.0)))
                bend_intervals.append((arc_start, segment_s))
            else:
                segment_s += engineered_segment_length(segment)
        left_boundaries = [end for _start, end in bend_intervals if end <= valve_s]
        right_boundaries = [start for start, _end in bend_intervals if start >= valve_s]
        left = valve_s - max(left_boundaries or [0.0])
        right = min(right_boundaries or [path_length(path)]) - valve_s
        minimum = float(profile.get("valve_straight_minimum", getattr(settings, "VALVE_STRAIGHT_MINIMUM", 5.0)))
        recommended = float(profile.get("valve_straight_recommended", getattr(settings, "VALVE_STRAIGHT_RECOMMENDED", 25.0)))
        for side, distance in (("left", left), ("right", right)):
            if distance < minimum:
                hard_failures.append({"rule": "valve_straight", "side": side, "actual_mm": distance, "minimum_mm": minimum})
            elif distance < recommended:
                warnings.append({"rule": "valve_straight", "side": side, "actual_mm": distance, "recommended_mm": recommended})

    sleeve_specs = getattr(settings, "ALUMINUM_SLEEVES", []) if sleeve_specs is None else sleeve_specs
    sleeve_axis_distances = []
    for sleeve in sleeve_specs:
        spec_id = str(sleeve.get("spec", profile["active_spec"]))
        lengths = _sleeve_back_length_limits(profile, spec_id)
        if lengths is None or sleeve.get("back_length") is None:
            warnings.append({"rule": "aluminum_sleeve_back_length_missing", "spec": spec_id})
        else:
            actual = float(sleeve.get("back_length", 0.0))
            if actual + 1e-6 < float(lengths[1]):
                hard_failures.append({"rule": "aluminum_sleeve_back_length", "actual_mm": actual, "minimum_mm": float(lengths[1]), "spec": spec_id})
            elif actual + 1e-6 < float(lengths[0]):
                warnings.append({"rule": "aluminum_sleeve_back_length", "actual_mm": actual, "recommended_mm": float(lengths[0]), "spec": spec_id})

        start_s = sleeve.get("start_s")
        end_s = sleeve.get("end_s")
        if start_s is None or end_s is None:
            start_point = sleeve.get("start_point")
            end_point = sleeve.get("end_point")
            if start_point is not None and end_point is not None:
                start_s = project_point_to_path(start_point, path)[0]
                end_s = project_point_to_path(end_point, path)[0]
        if start_s is None or end_s is None:
            warnings.append({"rule": "aluminum_sleeve_location_missing", "spec": spec_id})
            continue
        if collision_model is None:
            warnings.append({"rule": "aluminum_sleeve_clearance_unchecked", "spec": spec_id})
            continue
        recommended_clearance = float(profile.get("sleeve_axis_clearance_recommended", getattr(settings, "ALUMINUM_SLEEVE_AXIS_CLEARANCE_RECOMMENDED", 80.0)))
        minimum_clearance = float(profile.get("sleeve_axis_clearance_minimum", getattr(settings, "ALUMINUM_SLEEVE_AXIS_CLEARANCE_MINIMUM", 65.0)))
        lo_s, hi_s = sorted([float(start_s), float(end_s)])
        if engineered.get("segments") and sleeve.get("start_s") is not None and sleeve.get("end_s") is not None:
            # Sleeve stations are measured on exact line/arc geometry, so its
            # axis clearance must use those same material boundary points.
            sleeve_path = sample_engineered_segments(
                clip_engineered_segments(engineered["segments"], lo_s, hi_s), step=5.0, arc_step_deg=2.0,
            )
        else:
            path_s = cumulative_lengths(path)
            sleeve_path = path[(path_s >= lo_s - 1e-6) & (path_s <= hi_s + 1e-6)]
        for point in sleeve_path:
            best, best_name = _sleeve_axis_distance(point, collision_model)
            if best < minimum_clearance:
                hard_failures.append({"rule": "aluminum_sleeve_axis_clearance", "actual_mm": best, "minimum_mm": minimum_clearance, "component": best_name})
            elif best < recommended_clearance:
                warnings.append({"rule": "aluminum_sleeve_axis_clearance", "actual_mm": best, "recommended_mm": recommended_clearance, "component": best_name})
            if math.isfinite(best):
                sleeve_axis_distances.append(best)

    return {
        "valid": not hard_failures,
        "hard_failures": hard_failures,
        "warnings": warnings,
        "active_spec": profile["active_spec"],
        "minimum_bend_radius": profile["minimum_bend_radius"],
        "minimum_arc_radius": minimum_radius,
        "minimum_bend_angle_deg": minimum_bend_angle,
        "minimum_actual_bend_angle_deg": min((bend["angle_deg"] for bend in bends), default=None),
        "maximum_bend_angle_deg": maximum_bend_angle,
        "maximum_actual_bend_angle_deg": max((bend["angle_deg"] for bend in route_bends), default=None),
        "aluminum_sleeve_axis_clearance_recommended": float(getattr(settings, "ALUMINUM_SLEEVE_AXIS_CLEARANCE_RECOMMENDED", 80.0)),
        "aluminum_sleeve_axis_clearance_minimum": float(getattr(settings, "ALUMINUM_SLEEVE_AXIS_CLEARANCE_MINIMUM", 65.0)),
        "aluminum_sleeve_axis_clearance_actual": min(sleeve_axis_distances, default=None),
        "aluminum_sleeve_back_lengths": [
            {"spec": s.get("spec"), "start_s": s.get("start_s"), "end_s": s.get("end_s"),
             "actual_mm": s.get("back_length"), "method": "adjacent_metal_straight_geometry"}
            for s in sleeve_specs if s.get("back_length") is not None],
        "hose_layout": hose_layout or {
            "enabled": False,
            "valid": True,
            "components": [],
            "hard_failures": [],
            "warnings": [],
        },
    }


def validate_engineered_geometry(segments: list[dict], start, goal, start_direction, goal_direction) -> dict:
    """Measure the actual line/arc geometry, including endpoint and G1 continuity."""
    position_tolerance = 1e-5
    angle_tolerance = 1e-4

    def tangent(segment: dict, at_end: bool) -> np.ndarray:
        a = np.asarray(segment["start"], dtype=float)
        b = np.asarray(segment["end"], dtype=float)
        if segment["type"] == "line":
            return norm(b - a)
        if segment["type"] == "spline":
            from hose_spline import derivatives
            return norm(derivatives(segment, 1. if at_end else 0.)[0])
        center = np.asarray(segment["center"], dtype=float)
        normal = norm(np.cross(a - center, b - center))
        return norm(np.cross(normal, (b if at_end else a) - center))

    def angle(a, b) -> float:
        a, b = norm(a), norm(b)
        if float(np.linalg.norm(a)) < 1e-9 or float(np.linalg.norm(b)) < 1e-9:
            return 180.0
        return float(math.degrees(math.atan2(float(np.linalg.norm(np.cross(a, b))), float(np.dot(a, b)))))

    if not segments:
        return {"valid": False, "violations": [{"rule": "empty_geometry"}]}

    start_error = dist(segments[0]["start"], start)
    goal_error = dist(segments[-1]["end"], goal)
    start_angle = angle(tangent(segments[0], False), start_direction)
    goal_angle = angle(tangent(segments[-1], True), goal_direction)
    joints = [
        {
            "after_segment": index,
            "gap_mm": dist(left["end"], right["start"]),
            "tangent_error_deg": angle(tangent(left, True), tangent(right, False)),
        }
        for index, (left, right) in enumerate(zip(segments[:-1], segments[1:]), start=1)
    ]
    violations = []
    for side, error, tangent_error in (("start", start_error, start_angle), ("goal", goal_error, goal_angle)):
        if error > position_tolerance:
            violations.append({"rule": "endpoint_position", "side": side, "error_mm": error})
        if tangent_error > angle_tolerance:
            violations.append({"rule": "endpoint_direction", "side": side, "error_deg": tangent_error})
    for joint in joints:
        if joint["gap_mm"] > position_tolerance:
            violations.append({"rule": "joint_gap", **joint})
        if joint["tangent_error_deg"] > angle_tolerance:
            violations.append({"rule": "joint_tangent", **joint})
    return {
        "valid": not violations,
        "position_tolerance_mm": position_tolerance,
        "angle_tolerance_deg": angle_tolerance,
        "start_position_error_mm": start_error,
        "goal_position_error_mm": goal_error,
        "start_tangent_error_deg": start_angle,
        "goal_tangent_error_deg": goal_angle,
        "start_straight_length_mm": dist(segments[0]["start"], segments[0]["end"]) if segments[0]["type"] == "line" else 0.0,
        "goal_straight_length_mm": dist(segments[-1]["start"], segments[-1]["end"]) if segments[-1]["type"] == "line" else 0.0,
        "max_joint_gap_mm": max((joint["gap_mm"] for joint in joints), default=0.0),
        "max_joint_tangent_error_deg": max((joint["tangent_error_deg"] for joint in joints), default=0.0),
        "joints": joints,
        "violations": violations,
    }


def total_variation(values: np.ndarray) -> float:
    values = np.asarray(values, dtype=float)
    if len(values) <= 1:
        return 0.0
    return float(np.sum(np.abs(np.diff(values))))


def remove_close_points(path: np.ndarray, min_len: float) -> np.ndarray:
    if len(path) <= 1:
        return path
    out = [np.asarray(path[0], dtype=float)]
    for p in np.asarray(path[1:], dtype=float):
        if dist(out[-1], p) >= min_len:
            out.append(p)
    if dist(out[-1], path[-1]) > 1e-6:
        out.append(np.asarray(path[-1], dtype=float))
    return np.asarray(out, dtype=float)


def preserve_hard_waypoints(control: np.ndarray, guide: np.ndarray, waypoints) -> np.ndarray:
    """Insert exact guide points into a simplified control path in order."""
    result = [np.asarray(point, dtype=float) for point in remove_close_points(control, 1e-6)]
    guide = np.asarray(guide, dtype=float)
    for waypoint in waypoints or []:
        point = np.asarray(waypoint, dtype=float)
        guide_index = int(np.argmin(np.linalg.norm(guide - point, axis=1)))
        if float(np.linalg.norm(guide[guide_index] - point)) > 1e-5:
            raise RuntimeError(f"required guardian is not present in guide path: {point.tolist()}")
        if any(dist(existing, point) <= 1e-6 for existing in result):
            continue
        control_indices = [
            int(np.argmin(np.linalg.norm(guide - existing, axis=1)))
            for existing in result
        ]
        insert_at = next(
            (index for index, candidate_index in enumerate(control_indices) if candidate_index > guide_index),
            len(result) - 1,
        )
        result.insert(max(1, insert_at), point)
    return remove_close_points(np.asarray(result, dtype=float), 1e-6)


def point_line_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return dist(p, a)
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / denom)))
    q = a + t * ab
    return dist(p, q)


def point_segment_distance_2d(p, a, b) -> float:
    p = np.asarray(p, dtype=float)
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / denom)))
    q = a + t * ab
    return float(np.linalg.norm(p - q))


def rdp(points: np.ndarray, tolerance: float) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    if len(points) <= 2:
        return points
    a = points[0]
    b = points[-1]
    dmax = -1.0
    idx = 0
    for i in range(1, len(points) - 1):
        d = point_line_distance(points[i], a, b)
        if d > dmax:
            dmax = d
            idx = i
    if dmax > tolerance:
        left = rdp(points[: idx + 1], tolerance)
        right = rdp(points[idx:], tolerance)
        return np.vstack([left[:-1], right])
    return np.vstack([a, b])


def rdp_indices(points: np.ndarray, tolerance: float, offset: int = 0) -> list[int]:
    points = np.asarray(points, dtype=float)
    if len(points) <= 2:
        return list(range(offset, offset + len(points)))

    a = points[0]
    b = points[-1]
    dmax = -1.0
    idx = 0
    for i in range(1, len(points) - 1):
        d = point_line_distance(points[i], a, b)
        if d > dmax:
            dmax = d
            idx = i

    if dmax > tolerance:
        left = rdp_indices(points[: idx + 1], tolerance, offset)
        right = rdp_indices(points[idx:], tolerance, offset + idx)
        return left[:-1] + right
    return [offset, offset + len(points) - 1]


def simplify_to_max_points(points: np.ndarray, max_points: int) -> np.ndarray:
    """Increase RDP tolerance until no more than max_points remain."""
    points = remove_close_points(np.asarray(points, dtype=float), 1e-6)
    max_points = max(2, int(max_points))
    if len(points) <= max_points:
        return points

    low = 0.0
    high = max(path_length(points), 1.0)
    best = np.vstack([points[0], points[-1]])
    for _ in range(48):
        tolerance = 0.5 * (low + high)
        candidate = rdp(points, tolerance)
        if len(candidate) <= max_points:
            best = candidate
            high = tolerance
        else:
            low = tolerance
    return best


def collision_constrained_control_path(
    candidates: np.ndarray,
    max_control_points: int,
    model: DualSectionModel,
    allow_soft: bool,
) -> np.ndarray:
    """Shortest ordered subsequence whose every chord passes clearance checks."""
    points = remove_close_points(np.asarray(candidates, dtype=float), 1e-6)
    max_control_points = max(2, int(max_control_points))
    if len(points) < 2:
        raise RouteEngineeringError("控制点不足，无法重建工程曲线。")

    # dp[(count, end_index)] = (length, previous_index)
    dp: dict[tuple[int, int], tuple[float, int | None]] = {(1, 0): (0.0, None)}
    edge_cache = {}

    def edge_allowed(i: int, j: int) -> bool:
        key = (i, j)
        if key not in edge_cache:
            edge_cache[key] = joint_segment_allowed(model, points[i], points[j], allow_soft)[0]
        return edge_cache[key]

    for count in range(2, max_control_points + 1):
        for end in range(1, len(points)):
            best = None
            for previous in range(end):
                old = dp.get((count - 1, previous))
                if old is None or not edge_allowed(previous, end):
                    continue
                cost = old[0] + dist(points[previous], points[end])
                if best is None or cost < best[0]:
                    best = (cost, previous)
            if best is not None:
                dp[(count, end)] = best

    target = len(points) - 1
    feasible = [
        (dp[(count, target)][0], count)
        for count in range(2, max_control_points + 1)
        if (count, target) in dp
    ]
    if not feasible:
        raise RouteEngineeringError(f"在最多 {max_control_points} 个控制点内未找到符合净距的路线。")
    _cost, count = min(feasible)
    indices = [target]
    end = target
    while count > 1:
        previous = dp[(count, end)][1]
        indices.append(int(previous))
        end = int(previous)
        count -= 1
    indices.reverse()
    return points[indices]


def clearance_valid_path(model: DualSectionModel, path: np.ndarray, allow_soft: bool) -> bool:
    validation = joint_validate_path(model, np.asarray(path, dtype=float))
    return validation["hard_bad_segments"] == 0 and (allow_soft or validation["soft_bad_segments"] == 0)


def xy_turn(prev_pt: np.ndarray, vertex: np.ndarray, next_pt: np.ndarray) -> tuple[float, int]:
    a = np.asarray(vertex, dtype=float)[:2] - np.asarray(prev_pt, dtype=float)[:2]
    b = np.asarray(next_pt, dtype=float)[:2] - np.asarray(vertex, dtype=float)[:2]
    la = float(np.linalg.norm(a))
    lb = float(np.linalg.norm(b))
    if la < 1e-9 or lb < 1e-9:
        return 0.0, 0
    dot = max(-1.0, min(1.0, float(np.dot(a, b) / (la * lb))))
    angle = math.degrees(math.acos(dot))
    cross = float(a[0] * b[1] - a[1] * b[0])
    sign = 1 if cross > 0.0 else -1 if cross < 0.0 else 0
    return angle, sign


def corner_included_angle_deg(prev_pt, vertex, next_pt) -> float:
    """Internal angle between two straight segments joined at a corner."""
    p0 = np.asarray(prev_pt, dtype=float)
    p1 = np.asarray(vertex, dtype=float)
    p2 = np.asarray(next_pt, dtype=float)
    len_in = dist(p0, p1)
    len_out = dist(p1, p2)
    if len_in < 1e-6 or len_out < 1e-6:
        return 180.0
    u = norm(p1 - p0)
    v = norm(p2 - p1)
    dot = max(-1.0, min(1.0, float(np.dot(u, v))))
    turn_deg = math.degrees(math.acos(dot))
    return float(180.0 - turn_deg)


def remove_local_s_bends(
    path: np.ndarray,
    min_turn_deg: float,
    max_span: float,
    min_detour: float,
) -> tuple[np.ndarray, int]:
    points = np.asarray(path, dtype=float)
    if len(points) <= 4:
        return points, 0

    removed = 0
    changed = True
    while changed and len(points) > 4:
        changed = False
        for i in range(1, len(points) - 2):
            turn_a, sign_a = xy_turn(points[i - 1], points[i], points[i + 1])
            turn_b, sign_b = xy_turn(points[i], points[i + 1], points[i + 2])
            if sign_a == 0 or sign_b == 0 or sign_a == sign_b:
                continue
            if turn_a < min_turn_deg or turn_b < min_turn_deg:
                continue

            span = float(np.linalg.norm(points[i + 2][:2] - points[i - 1][:2]))
            if span > max_span:
                continue

            local_len = (
                dist(points[i - 1], points[i])
                + dist(points[i], points[i + 1])
                + dist(points[i + 1], points[i + 2])
            )
            chord_len = dist(points[i - 1], points[i + 2])
            if local_len - chord_len < min_detour:
                continue

            points = np.vstack([points[:i], points[i + 2:]])
            removed += 2
            changed = True
            break

    return points, removed


def smooth_z_profile(path: np.ndarray, tolerance: float):
    path = np.asarray(path, dtype=float)
    if len(path) <= 2 or tolerance <= 0.0:
        return path.copy(), list(range(len(path)))

    s = cumulative_lengths(path)
    if len(s) == 0 or s[-1] < 1e-9:
        return path.copy(), list(range(len(path)))

    profile = np.column_stack([s, path[:, 2]])
    keep = sorted(set(rdp_indices(profile, tolerance)))
    smooth = path.copy()
    smooth[:, 2] = np.interp(s, s[keep], path[keep, 2])
    smooth[0, 2] = path[0, 2]
    smooth[-1, 2] = path[-1, 2]
    return smooth, keep


def route_by_name(result: dict, name: str) -> dict:
    routes = result.get("routes") or []
    if not routes:
        raise ValueError("route result has no routes")
    for route in routes:
        if route.get("name") == name:
            return route
    return routes[0]


def selected_source_routes(result: dict) -> list[dict]:
    routes = result.get("routes") or []
    if not routes:
        raise ValueError("route result has no routes")

    source_name = getattr(settings, "ENGINEERING_SOURCE_ROUTE_NAME", None)
    if source_name is None:
        return routes

    source_name = str(source_name).strip()
    if not source_name or source_name.upper() == "ALL":
        return routes

    return [route_by_name(result, source_name)]


class UniformBendRadiusError(RuntimeError):
    """A corner cannot be filleted with the route's one selected radius."""


def fillet_corner(
    prev_pt,
    vertex,
    next_pt,
    radius: float,
    max_arc_deg: float,
    sample_deg: float,
    minimum_straight_mm: float = 5.0,
    clamp_side=None,
):
    p0 = np.asarray(prev_pt, dtype=float)
    p1 = np.asarray(vertex, dtype=float)
    p2 = np.asarray(next_pt, dtype=float)

    u = norm(p1 - p0)
    v = norm(p2 - p1)
    len_in = dist(p0, p1)
    len_out = dist(p1, p2)
    dot = max(-1.0, min(1.0, float(np.dot(u, v))))
    turn = float(math.acos(dot))
    turn_deg = math.degrees(turn)
    if turn_deg < 1e-3 or len_in < 1e-6 or len_out < 1e-6:
        return None

    tan_half = math.tan(turn / 2.0)
    if abs(tan_half) < 1e-9:
        return None

    radius = float(radius)
    if radius <= 0.0:
        raise ValueError("bend radius must be positive")

    # A manufacturing bend has one centerline radius for the whole route.
    # The old implementation silently shortened the tangent distance when a
    # corner was too close to its neighbours, which changed this corner's
    # actual radius and produced a sharp/incorrect engineered route. Reject
    # that candidate instead; the caller may try another single radius for
    # the complete route.
    preferred_d = radius * tan_half
    # Keep a real straight remainder on both sides of the bend.  The former
    # 45% cap rejected otherwise manufacturable endpoint transitions (for
    # example a 30 mm tangent anchor with an R15 bend).  A fixed residual is
    # easier to audit and leaves the hard-waypoint bridge untouched.
    minimum_straight = max(float(minimum_straight_mm), 0.0)
    max_d = min(len_in - (0. if clamp_side == "incoming" else minimum_straight),
                len_out - (0. if clamp_side == "outgoing" else minimum_straight))
    if preferred_d > max_d + 1e-6:
        raise UniformBendRadiusError(
            "uniform bend radius cannot fit corner: "
            f"radius={radius:.6g} mm, required_tangent={preferred_d:.6g} mm, "
            f"available_tangent={max_d:.6g} mm, "
            f"minimum_straight={minimum_straight:.6g} mm"
        )
    d = preferred_d
    if d <= 1e-6:
        return None

    actual_radius = d / tan_half
    t1 = p1 - u * d
    t2 = p1 + v * d

    center_dir = v - dot * u
    if float(np.linalg.norm(center_dir)) < 1e-9:
        return None
    center_dir = norm(center_dir)
    center = t1 + center_dir * actual_radius

    e1 = norm(t1 - center)
    e2 = norm(t2 - center)
    plane_normal = np.cross(e1, e2)
    if float(np.linalg.norm(plane_normal)) < 1e-9:
        return None
    plane_normal = norm(plane_normal)
    m = np.cross(plane_normal, e1)
    arc_angle = math.atan2(float(np.dot(e2, m)), float(np.dot(e2, e1)))
    if arc_angle < 0:
        arc_angle += 2.0 * math.pi

    step = max(math.radians(sample_deg), 1e-3)
    count = max(2, int(math.ceil(arc_angle / step)))
    samples = [
        center + actual_radius * (math.cos(t) * e1 + math.sin(t) * m)
        for t in np.linspace(0.0, arc_angle, count + 1)
    ]

    split_count = max(1, int(math.ceil(math.degrees(arc_angle) / max(max_arc_deg, 1e-6))))
    arc_segments = []
    for idx in range(split_count):
        a = arc_angle * idx / split_count
        b = arc_angle * (idx + 1) / split_count
        start = center + actual_radius * (math.cos(a) * e1 + math.sin(a) * m)
        end = center + actual_radius * (math.cos(b) * e1 + math.sin(b) * m)
        arc_segments.append({
            "type": "arc",
            "center": center.tolist(),
            "radius": float(actual_radius),
            "angle_deg": float(math.degrees(b - a)),
            "start": start.tolist(),
            "end": end.tolist(),
        })

    return {
        "turn_angle_deg": float(turn_deg),
        "radius": float(actual_radius),
        # Kept for the existing HTML/JSON schema. Infeasible corners raise
        # above instead of silently changing the bend radius.
        "radius_reduced": False,
        "tangent_in": t1,
        "tangent_out": t2,
        "samples": np.asarray(samples, dtype=float),
        "arc_segments": arc_segments,
    }


def _insert_hard_waypoint_bridges(
    guide: np.ndarray,
    protected_points,
    minimum_side_length: float,
    tangent_directions=None,
) -> np.ndarray:
    """Insert a straight bridge through each exact hard waypoint.

    The bridge is deliberately longer than the required straight length.  The
    two new outer points may be rounded into the surrounding route, leaving a
    straight, tangent-continuous segment through the protected point while the
    rest of the route keeps the normal line/arc treatment.
    """
    points = np.asarray(guide, dtype=float)
    protected = [np.asarray(point, dtype=float) for point in (protected_points or [])]
    if not protected:
        return points
    minimum_side_length = float(minimum_side_length)
    if minimum_side_length <= 0.0:
        raise ValueError("hard waypoint minimum straight length must be positive")
    bridge_half_length = 2.0 * minimum_side_length

    tangent_directions = list(tangent_directions or [])
    for protected_index, waypoint in enumerate(protected):
        distances = np.linalg.norm(points - waypoint, axis=1)
        index = int(np.argmin(distances))
        if float(distances[index]) > 1e-5:
            raise RuntimeError(
                "required guardian is not present in the engineering guide: "
                f"{waypoint.tolist()}"
            )
        if index <= 0 or index >= len(points) - 1:
            raise RuntimeError(
                "required guardian must be an interior engineering control point: "
                f"{waypoint.tolist()}"
            )

        incoming = norm(points[index] - points[index - 1])
        outgoing = norm(points[index + 1] - points[index])
        direction = norm(incoming + outgoing)
        if float(np.linalg.norm(incoming + outgoing)) < 1e-9:
            direction = incoming
        if protected_index < len(tangent_directions) and tangent_directions[protected_index] is not None:
            normal = norm(np.asarray(tangent_directions[protected_index], dtype=float))
            projected = direction - float(np.dot(direction, normal)) * normal
            if float(np.linalg.norm(projected)) < 1e-9:
                basis = np.asarray([1.0, 0.0, 0.0])
                if abs(float(np.dot(basis, normal))) > 0.9:
                    basis = np.asarray([0.0, 1.0, 0.0])
                projected = np.cross(normal, basis)
            direction = norm(projected)
            if float(np.dot(direction, incoming + outgoing)) < 0.0:
                direction = -direction

        left = waypoint - direction * bridge_half_length
        right = waypoint + direction * bridge_half_length
        points = np.vstack([points[:index], left, waypoint, right, points[index + 1:]])

    return points


def validate_hard_waypoint_geometry(
    segments: list[dict],
    protected_points,
    minimum_side_length: float,
    tangent_directions=None,
    tangent_tolerance_deg: float = 5.0,
) -> dict:
    """Check the local straight, tangent-continuous bridge at each hard point."""
    minimum_side_length = float(minimum_side_length)
    reports = []
    tangent_directions = list(tangent_directions or [])
    tangent_tolerance_deg = float(tangent_tolerance_deg)
    for point_index, point in enumerate(protected_points or []):
        point = np.asarray(point, dtype=float)
        left_indices = [
            index for index, segment in enumerate(segments)
            if dist(segment["end"], point) <= 1e-5
        ]
        right_indices = [
            index for index, segment in enumerate(segments)
            if dist(segment["start"], point) <= 1e-5
        ]
        left = segments[max(left_indices)] if left_indices else None
        right = segments[min(right_indices)] if right_indices else None
        left_length = dist(left["start"], left["end"]) if left else 0.0
        right_length = dist(right["start"], right["end"]) if right else 0.0
        left_direction = norm(
            np.asarray(left["end"], dtype=float) - np.asarray(left["start"], dtype=float)
        ) if left else np.zeros(3)
        right_direction = norm(
            np.asarray(right["end"], dtype=float) - np.asarray(right["start"], dtype=float)
        ) if right else np.zeros(3)
        direction_error = 180.0
        if left is not None and right is not None:
            direction_error = float(math.degrees(math.acos(max(
                -1.0, min(1.0, float(np.dot(left_direction, right_direction)))
            ))))
        tangent_constraint = None
        tangent_valid = True
        if point_index < len(tangent_directions) and tangent_directions[point_index] is not None:
            desired = norm(np.asarray(tangent_directions[point_index], dtype=float))
            tangent_dot = abs(float(np.dot(left_direction, desired))) if left is not None else 1.0
            tangent_angle = float(math.degrees(math.acos(max(-1.0, min(1.0, tangent_dot)))))
            tangent_deviation = abs(90.0 - tangent_angle)
            tangent_valid = bool(tangent_deviation <= tangent_tolerance_deg + 1e-6)
            tangent_constraint = {
                "desired_normal": desired.tolist(),
                "angle_to_normal_deg": tangent_angle,
                "perpendicular_deviation_deg": tangent_deviation,
                "tolerance_deg": tangent_tolerance_deg,
                "valid": tangent_valid,
            }
        valid = bool(
            left is not None
            and right is not None
            and left.get("type") == "line"
            and right.get("type") == "line"
            and left_length + 1e-6 >= minimum_side_length
            and right_length + 1e-6 >= minimum_side_length
            and direction_error <= 1e-4
            and tangent_valid
        )
        reports.append({
            "point": point.tolist(),
            "left_segment_length_mm": float(left_length),
            "right_segment_length_mm": float(right_length),
            "direction_error_deg": float(direction_error),
            "left_segment_type": left.get("type") if left else None,
            "right_segment_type": right.get("type") if right else None,
            "minimum_side_length_mm": minimum_side_length,
            "tangent_constraint": tangent_constraint,
            "valid": valid,
        })
    return {
        "valid": all(item["valid"] for item in reports),
        "minimum_side_length_mm": minimum_side_length,
        "points": reports,
    }


def _endpoint_transition_variants(
    control: np.ndarray,
    radius: float,
    start_direction,
    goal_direction,
    protected_points,
    minimum_straight_mm: float,
    *,
    repair_large_turns: bool = False,
    maximum_turn_deg: float = 90.0,
) -> list[np.ndarray]:
    """Return controls with short endpoint connector points removed.

    The planner deliberately keeps a 30 mm endpoint tangent anchor.  A
    lattice point immediately after that anchor can be only a few millimetres
    away, which makes a constant-radius fillet impossible even though the
    following chord has enough room.  Remove only that first non-protected
    connector and let the normal line/arc builder validate the resulting
    chord and collision envelope.  The original control is always retained.
    """
    original = remove_close_points(np.asarray(control, dtype=float), 1e-6)
    variants = [original]
    protected = [np.asarray(point, dtype=float) for point in (protected_points or [])]

    def is_protected(point) -> bool:
        return any(dist(point, item) <= 1e-6 for item in protected)

    if repair_large_turns:
        # A connector behind the outgoing endpoint tangent needs two distinct
        # bends with a straight between them. Merely splitting its circular
        # fillet cannot satisfy the complete-bend angle cap. Try this bounded
        # local recovery only after every existing transition has failed.
        recovered = []
        for reverse, direction in ((False, start_direction), (True, -np.asarray(goal_direction))):
            points = original[::-1] if reverse else original
            if len(points) < 4 or not any(
                turn_angle_degrees(*points[index - 1:index + 2]) > maximum_turn_deg + 1e-6
                for index in (1, 2)
            ):
                continue
            axis = norm(np.asarray(direction, dtype=float))
            if np.linalg.norm(axis) < 1e-9:
                continue
            for target_index in range(2, min(5, len(points) - 1)):
                if any(is_protected(point) for point in points[1:target_index]):
                    break
                for extension in (0.0, 10.0, 20.0):
                    distance = max(dist(points[0], points[1]) + extension,
                                   radius + minimum_straight_mm)
                    anchor = points[0] + axis * distance
                    delta = points[target_index] - anchor
                    axial = float(np.dot(delta, axis))
                    lateral = delta - axial * axis
                    width = float(np.linalg.norm(lateral))
                    if axial >= 0.0 or width < 2.0 * radius + minimum_straight_mm:
                        continue
                    for fraction in (0.4, 0.6, 0.8):
                        middle = anchor + fraction * lateral
                        candidate = np.vstack([points[0], anchor, middle, points[target_index:]])
                        recovered.append(candidate[::-1].copy() if reverse else candidate)
        # The normal arc builder and all geometry/constraint/clearance checks
        # still apply, including when the configured cap is below 90 degrees.
        return recovered

    def corner_needs_trim(points: np.ndarray, index: int) -> bool:
        if index <= 0 or index >= len(points) - 1:
            return False
        if is_protected(points[index]):
            return False
        try:
            # The exact arc angle/sample settings do not affect the fit test.
            fillet_corner(
                points[index - 1], points[index], points[index + 1],
                radius, 180.0, 4.0, minimum_straight_mm,
            )
        except UniformBendRadiusError:
            return True
        return False

    # Only the first point after the prescribed endpoint anchor is eligible.
    # This keeps the endpoint direction and all hard waypoints exact.
    for side, direction in (("start", start_direction), ("goal", goal_direction)):
        next_variants = []
        for points in variants:
            if len(points) < 4:
                next_variants.append(points)
                continue
            index = 2 if side == "start" else len(points) - 3
            if not corner_needs_trim(points, index):
                next_variants.append(points)
                continue
            if is_protected(points[index]):
                next_variants.append(points)
                continue
            trimmed = np.delete(points, index, axis=0)
            # Do not alter the endpoint tangent anchor itself.  It remains
            # exactly the measured direction.  If the configured straight
            # minimum leaves too little room, extend that anchor along the
            # prescribed endpoint tangent and let collision checks decide
            # whether the longer chord is usable in the current component
            # space.
            next_variants.extend([points, trimmed])
            axis = norm(direction)
            if float(np.linalg.norm(axis)) < 1e-9:
                continue
            anchor_index = 1 if side == "start" else len(trimmed) - 2
            anchor = trimmed[anchor_index]
            endpoint = trimmed[0] if side == "start" else trimmed[-1]
            current_length = dist(endpoint, anchor)
            for length in np.arange(current_length + 1.0, current_length + 121.0, 1.0):
                extended = trimmed.copy()
                extended[anchor_index] = (
                    endpoint + axis * length
                    if side == "start"
                    else endpoint - axis * length
                )
                check_index = 1 if side == "start" else len(extended) - 2
                if not corner_needs_trim(extended, check_index):
                    next_variants.append(extended)
                    break
        variants = next_variants

    unique = []
    for item in variants:
        if not any(item.shape == other.shape and np.allclose(item, other, atol=1e-7) for other in unique):
            unique.append(item)
    return unique


def _adaptive_radius_candidates(
    control: np.ndarray,
    minimum_radius: float,
    preferred_radius: float,
    minimum_straight_mm: float,
    protected_points,
    protected_straight_min_mm: float,
    step_mm: float,
    large_turn_after_deg: float,
    protected_tangent_directions=None,
) -> list[float]:
    """Build a bounded radius sweep for routes containing a real large turn.

    The upper bound comes from the shortest tangent room at every unprotected
    corner after the hard-waypoint bridge is inserted.  This keeps the search
    tied to actual geometry instead of an arbitrary global radius.
    """
    base_control = remove_close_points(np.asarray(control, dtype=float), 1e-6)
    controls = [base_control]
    protected = [np.asarray(point, dtype=float) for point in (protected_points or [])]
    # Mirror the endpoint-transition repair used by the main search so the
    # radius upper bound is computed on the geometry that can actually be
    # manufactured, rather than on a known short rejected connector.
    for index in (2, len(base_control) - 3):
        if 0 < index < len(base_control) - 1 and not any(
            dist(base_control[index], point) <= 1e-6 for point in protected
        ):
            controls.append(np.delete(base_control, index, axis=0))
    probe_radius = max(float(preferred_radius) * 2.0, float(minimum_radius))
    controls.extend(
        _endpoint_transition_variants(
            base_control,
            probe_radius,
            base_control[1] - base_control[0] if len(base_control) > 1 else None,
            base_control[-1] - base_control[-2] if len(base_control) > 1 else None,
            protected,
            minimum_straight_mm,
        )
    )
    caps = []
    has_large_turn = False
    for candidate_control in controls:
        bridge = _insert_hard_waypoint_bridges(
            candidate_control,
            protected_points,
            protected_straight_min_mm,
            tangent_directions=protected_tangent_directions,
        )
        local_caps = []
        local_large_turn = False
        for index in range(1, len(bridge) - 1):
            if any(dist(bridge[index], point) <= 1e-6 for point in protected):
                continue
            turn = turn_angle_degrees(bridge[index - 1], bridge[index], bridge[index + 1])
            if turn > float(large_turn_after_deg):
                local_large_turn = True
            tangent = math.tan(math.radians(turn) / 2.0)
            if tangent > 1e-9:
                room = min(dist(bridge[index - 1], bridge[index]), dist(bridge[index], bridge[index + 1]))
                local_caps.append((room - float(minimum_straight_mm)) / tangent)
        if local_large_turn and local_caps:
            has_large_turn = True
            caps.append(min(local_caps))
    if not has_large_turn or not caps:
        return []
    # Each control variant is a complete alternative.  Choose the largest
    # upper bound among them; the actual build loop still validates every
    # corner and clearance before accepting it.
    upper = max(float(minimum_radius), max(caps))
    step = max(float(step_mm), 0.1)
    # Keep the configured preferred radius in the sweep even when the rounded
    # grid would otherwise skip it.
    values = list(np.arange(float(minimum_radius), upper + step * 0.5, step))
    values.extend([float(minimum_radius), float(preferred_radius), float(upper)])
    return sorted({round(value, 6) for value in values if value >= minimum_radius - 1e-9}, reverse=True)


def _clamp_tangent_controls(guide, clamps, radius):
    """Move virtual corner intersections so the fillets meet each measured end.

    In the plane of the incoming point and clamp axis, a circle tangent at
    the measured end has a known center. The nearer forward tangent from the
    neighboring control intersects that axis at the computed setback.
    """
    controls = guide.copy()
    ends = []
    sides = {}
    cursor = 0
    for item in clamp_records(clamps):
        a, b = np.asarray(item["entry"]), np.asarray(item["exit"])
        axis = norm(b-a)
        index = next((i for i in range(cursor, len(guide)-1)
                      if dist(guide[i], a) < 1e-6 and dist(guide[i+1], b) < 1e-6), None)
        if index is None:
            raise UniformBendRadiusError(f"导线未保留卡扣 {item['name']} 的有向直线")
        if index > 0:
            ends.append((index, index-1, a, axis))
            sides[index] = "outgoing"
        if index+2 < len(guide):
            ends.append((index+1, index+2, b, -axis))
            sides[index+1] = "incoming"
        cursor = index+1

    # Neighboring clamps can share an approach line. Recompute its two
    # tangent intersections together, then certify on the resulting arcs.
    for _ in range(40):
        change = 0.
        for index, neighbor, measured, axis in ends:
            delta = controls[neighbor] - measured
            x = float(np.dot(delta, axis))
            h = float(np.linalg.norm(delta-x*axis))
            if h < 1e-8 and x < 0:
                setback = 0.
            else:
                # Distance squared from the external point to its tangency.
                discriminant = x*x + h*h - 2*radius*h
                if discriminant <= 0 or np.sqrt(discriminant)-x <= 1e-10:
                    raise UniformBendRadiusError("卡扣端点附近空间无法容纳相切圆弧")
                setback = radius*h/(np.sqrt(discriminant)-x)
            vertex = measured - setback*axis
            change = max(change, dist(controls[index], vertex))
            controls[index] = vertex
        if change < 1e-7:
            return controls, sides
    raise UniformBendRadiusError("相邻卡扣之间无法形成指定半径的相切连接")


def build_line_arc_route(
    guide: np.ndarray,
    radius: float,
    max_arc_deg: float,
    sample_deg: float,
    min_corner_angle_deg: float,
    protected_points=None,
    protected_straight_min_mm: float = 15.0,
    minimum_straight_mm: float = 5.0,
    allow_large_turn_after_deg: float = 90.0,
    protected_tangent_directions=None,
    protected_tangent_tolerance_deg: float = 5.0,
    positional_points=(),
    hose_bends=(),
    clamp_segments=(),
):
    guide = _insert_hard_waypoint_bridges(
        guide,
        protected_points,
        protected_straight_min_mm,
        tangent_directions=protected_tangent_directions,
    )
    # Pass through the point on a tangent-continuous line. Its direction is
    # derived from the guide; it carries no hanger length or clamp constraint.
    for point in positional_points:
        index = int(np.argmin(np.linalg.norm(guide - point, axis=1)))
        if index in (0, len(guide)-1) or dist(guide[index], point) > 1e-6:
            continue
        left, right = guide[index-1], guide[index+1]
        incoming, outgoing = norm(point-left), norm(right-point)
        direction = norm(incoming + outgoing)
        if np.linalg.norm(direction) < 1e-9 or np.linalg.norm(incoming-outgoing) < 1e-8:
            continue
        half = min(max(radius, 2*minimum_straight_mm), .45 * min(dist(left, point), dist(right, point)))
        guide = np.vstack([guide[:index], point-direction*half, point+direction*half, guide[index+1:]])
    clamp_sides = {}
    if clamp_segments:
        guide, clamp_sides = _clamp_tangent_controls(guide, clamp_segments, radius)
    segments = []
    sampled = [guide[0]]
    current = guide[0]
    arc_count = 0
    turn_count = 0
    reduced_count = 0
    max_turn = 0.0
    # A route's included angle is supplementary to the physical change in
    # direction. The engineer passes 180 - its configured physical bend cap.
    required_corner_angle = max(0.0, min(180.0, float(min_corner_angle_deg)))
    min_corner_angle = 180.0
    corner_angle_violations = []
    reference_intervals = {}
    hose_corners = {tuple(point): (entry, bend_radius) for entry, point, bend_radius in hose_bends}
    matched_corners = set()

    for i in range(1, len(guide) - 1):
        included_angle = corner_included_angle_deg(guide[i - 1], guide[i], guide[i + 1])
        protected = any(dist(guide[i], point) <= 1e-6 for point in (protected_points or []))
        hose_corner = hose_corners.get(tuple(guide[i]))
        if hose_corner is None:
            min_corner_angle = min(min_corner_angle, included_angle)
        physical_turn = turn_angle_degrees(guide[i - 1], guide[i], guide[i + 1])
        # Do not allow a large-turn exception to bypass the physical maximum.
        if not protected and hose_corner is None and included_angle + 1e-6 < required_corner_angle:
            corner_angle_violations.append({
                "index": int(i),
                "angle_deg": float(included_angle),
                "required_deg": float(required_corner_angle),
                "physical_turn_deg": float(physical_turn),
                "point": guide[i].tolist(),
            })

        # 首末锚点也必须圆角，否则 30 mm 方向直线与后续导引线之间会留下尖角。
        # 圆角沿已有端部直线切入，不移动端点，也不改变其切向。
        fillet = None if protected else fillet_corner(
            guide[i - 1], guide[i], guide[i + 1], hose_corner[1] if hose_corner else radius, max_arc_deg, sample_deg,
            minimum_straight_mm,
            **({"clamp_side": clamp_sides[i]} if i in clamp_sides else {}),
        )
        if fillet is None:
            if dist(current, guide[i]) > 1e-6:
                segments.append({"type": "line", "start": current.tolist(), "end": guide[i].tolist()})
                sampled.append(guide[i])
                current = guide[i]
            continue

        t1 = fillet["tangent_in"]
        t2 = fillet["tangent_out"]
        if (hose_bends or clamp_segments) and np.dot(t1-current, guide[i]-guide[i-1]) < -1e-6:
            raise UniformBendRadiusError("相邻圆角切点次序重叠")
        if dist(current, t1) > 1e-6:
            segments.append({"type": "line", "start": current.tolist(), "end": t1.tolist()})
            sampled.append(t1)

        if hose_corner is not None:
            station = sum(engineered_segment_length(piece) for piece in segments)
            arc_length = sum(engineered_segment_length(piece) for piece in fillet["arc_segments"])
            entry_index = hose_corner[0]
            first_station = reference_intervals.get(entry_index, (station,))[0]
            reference_intervals[entry_index] = (first_station, station + arc_length)
            matched_corners.add(tuple(guide[i]))
        segments.extend(fillet["arc_segments"])
        for p in fillet["samples"][1:]:
            sampled.append(p)
        current = t2
        arc_count += len(fillet["arc_segments"])
        turn_count += 1
        reduced_count += int(fillet["radius_reduced"])
        if hose_corner is None:
            max_turn = max(max_turn, fillet["turn_angle_deg"])

    if len(matched_corners) != len(hose_bends):
        raise UniformBendRadiusError("固定点或退化折角不能用于分配胶管弯曲段")
    if dist(current, guide[-1]) > 1e-6:
        segments.append({"type": "line", "start": current.tolist(), "end": guide[-1].tolist()})
        sampled.append(guide[-1])

    sampled = np.asarray(sampled, dtype=float)
    protected_report = validate_hard_waypoint_geometry(
        segments,
        protected_points,
        protected_straight_min_mm,
        tangent_directions=protected_tangent_directions,
        tangent_tolerance_deg=protected_tangent_tolerance_deg,
    )
    return {
        "segments": segments,
        "sampled_path": sampled,
        "arc_count": int(arc_count),
        "turn_count": int(turn_count),
        "radius_reduced_count": int(reduced_count),
        "max_turn_angle_deg": float(max_turn),
        "min_corner_angle_deg": float(min_corner_angle),
        "required_min_corner_angle_deg": float(required_corner_angle),
        "corner_angle_valid": len(corner_angle_violations) == 0,
        "hose_reference_intervals": reference_intervals,
        "corner_angle_violations": corner_angle_violations,
        "protected_waypoint_geometry": protected_report,
    }


def sample_segment(a, b, step: float) -> list[np.ndarray]:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    length = dist(a, b)
    count = max(1, int(math.ceil(length / max(step, 1e-6))))
    return [a + (b - a) * (i / count) for i in range(count + 1)]


def sampled_path(path: list[list[float]], step: float) -> list[list[float]]:
    if not path:
        return []
    samples = [np.asarray(path[0], dtype=float)]
    for a, b in zip(path[:-1], path[1:]):
        for p in sample_segment(a, b, step)[1:]:
            samples.append(p)
    return [p.tolist() for p in samples]


def distance_to_component_lines(yz, comp: dict, *, stop_at_minimum=None) -> float:
    prepared = comp.get("_distance_segments")
    if prepared is not None:
        starts, delta, inverse = prepared
        relative = yz - starts
        fraction = np.clip(np.einsum("ij,ij->i", relative, delta) * inverse, 0., 1.)
        residual = relative - delta * fraction[:, None]
        distances = np.sqrt(np.einsum("ij,ij->i", residual, residual))
        if stop_at_minimum is not None:
            # Keep the same first witness and segment order as the scalar path.
            witnesses = np.flatnonzero(distances < stop_at_minimum)
            if witnesses.size:
                return float(distances[witnesses[0]])
        return float(distances.min())
    best = 1e18
    for line in comp.get("lines", []):
        for a, b in zip(line[:-1], line[1:]):
            best = min(best, point_segment_distance_2d(yz, a, b))
            if stop_at_minimum is not None and best < stop_at_minimum:
                return best
    return best


def component_lines_for_distance(section: dict, mode: str) -> list[dict]:
    if mode == "see_through":
        comps = section.get("soft_obstacle_section_lines", [])
        return [
            comp for comp in comps
            if "see_through" in str(comp.get("name", "")).lower()
        ]
    return [
        comp for comp in section.get("hard_obstacle_section_lines", section.get("obstacle_section_lines", []))
        if "see_through" not in str(comp.get("name", "")).lower()
    ]


def distance_profile_for_route(space: dict, route: dict, mode: str) -> dict:
    samples = sampled_path(route["engineered_path"], float(getattr(settings, "DISTANCE_SAMPLE_STEP", 20.0)))
    sections = space["sections"]
    xs = np.asarray([s["x"] for s in sections], dtype=float)
    y_max = float(getattr(settings, "DISTANCE_Y_MAX", 40.0))
    # Use the radius that built this route's swept envelope. Falling back to
    # the legacy setting keeps old single-route JSON readable, while current
    # multi-pipe output carries route_max_envelope_radius.
    route_radius = route.get("route_max_envelope_radius", route.get("pipe_radius"))
    if route_radius is None:
        route_radius = getattr(settings, "PIPE_RADIUS", 0.0)
    route_radius = float(route_radius)

    x_values = []
    clearances = []
    for p in samples:
        si = int(np.argmin(np.abs(xs - float(p[0]))))
        comps = component_lines_for_distance(sections[si], mode)
        yz = [float(p[1]), float(p[2])]
        best = 1e18
        for comp in comps:
            best = min(best, distance_to_component_lines(yz, comp) - route_radius)
        if best >= 1e17:
            clearance = None
        else:
            # Preserve signed clearance so an intersection remains visibly
            # negative in the HTML diagnostic profile.
            clearance = min(float(best), y_max)
        x_values.append(float(p[0]))
        clearances.append(clearance)

    return {
        "name": route["name"],
        "color": route["color"],
        "route_envelope_radius": route_radius,
        "x": x_values,
        "clearance": clearances,
    }


def tube_mesh(path: np.ndarray, radius: float, ring_count: int) -> dict:
    pts = np.asarray(path, dtype=float)
    ring_count = max(6, int(ring_count))
    xs = []
    ys = []
    zs = []
    ii = []
    jj = []
    kk = []

    prev_n = None
    for idx, p in enumerate(pts):
        if idx == 0:
            tangent = norm(pts[1] - pts[0])
        elif idx == len(pts) - 1:
            tangent = norm(pts[-1] - pts[-2])
        else:
            tangent = norm(pts[idx + 1] - pts[idx - 1])

        if prev_n is None:
            ref = np.array([0.0, 0.0, 1.0])
            if abs(float(np.dot(ref, tangent))) > 0.9:
                ref = np.array([0.0, 1.0, 0.0])
            n = norm(ref - np.dot(ref, tangent) * tangent)
        else:
            n = norm(prev_n - np.dot(prev_n, tangent) * tangent)
            if float(np.linalg.norm(n)) < 1e-9:
                n = prev_n
        b = norm(np.cross(tangent, n))
        prev_n = n

        for j in range(ring_count):
            a = 2.0 * math.pi * j / ring_count
            q = p + radius * (math.cos(a) * n + math.sin(a) * b)
            xs.append(float(q[0]))
            ys.append(float(q[1]))
            zs.append(float(q[2]))

    for idx in range(len(pts) - 1):
        base0 = idx * ring_count
        base1 = (idx + 1) * ring_count
        for j in range(ring_count):
            a = base0 + j
            b0 = base0 + (j + 1) % ring_count
            c = base1 + j
            d = base1 + (j + 1) % ring_count
            ii.extend([a, b0])
            jj.extend([c, d])
            kk.extend([b0, c])

    if len(pts) >= 2:
        start_center = len(xs)
        xs.append(float(pts[0][0]))
        ys.append(float(pts[0][1]))
        zs.append(float(pts[0][2]))
        for j in range(ring_count):
            a = j
            b0 = (j + 1) % ring_count
            ii.append(start_center)
            jj.append(b0)
            kk.append(a)

        end_center = len(xs)
        xs.append(float(pts[-1][0]))
        ys.append(float(pts[-1][1]))
        zs.append(float(pts[-1][2]))
        end_base = (len(pts) - 1) * ring_count
        for j in range(ring_count):
            a = end_base + j
            b0 = end_base + (j + 1) % ring_count
            ii.append(end_center)
            jj.append(a)
            kk.append(b0)

    return {"x": xs, "y": ys, "z": zs, "i": ii, "j": jj, "k": kk}


def engineered_segment_length(segment: dict) -> float:
    """Return the centreline length of one line/arc engineering segment."""
    if segment.get("type") == "line":
        return dist(segment["start"], segment["end"])
    if segment.get("type") == "arc":
        return abs(math.radians(float(segment["angle_deg"]))) * float(segment["radius"])
    if segment.get("type") == "spline":
        from hose_spline import arc_length
        return arc_length(segment)
    raise ValueError(f"unsupported engineered segment type: {segment.get('type')}")


def _arc_point(segment: dict, fraction: float) -> np.ndarray:
    """Interpolate a point on an engineered arc without fitting a spline."""
    fraction = min(max(float(fraction), 0.0), 1.0)
    start = np.asarray(segment["start"], dtype=float)
    end = np.asarray(segment["end"], dtype=float)
    if fraction <= 1e-9:
        return start
    if fraction >= 1.0 - 1e-9:
        return end
    center = np.asarray(segment["center"], dtype=float)
    radius = float(segment["radius"])
    e1 = norm(start - center)
    e2 = norm(end - center)
    normal = norm(np.cross(e1, e2))
    if float(np.linalg.norm(normal)) < 1e-9:
        return start + fraction * (end - start)
    tangent = norm(np.cross(normal, e1))
    angle = math.radians(abs(float(segment["angle_deg"])))
    point = center + radius * (math.cos(angle * fraction) * e1 + math.sin(angle * fraction) * tangent)
    return point


def _clip_engineered_segment(segment: dict, fraction_start: float, fraction_end: float) -> dict | None:
    if fraction_end - fraction_start <= 1e-9:
        return None
    if segment.get("type") == "spline":
        from hose_spline import clip, parameter_at_length
        length = engineered_segment_length(segment)
        return clip(segment, parameter_at_length(segment, fraction_start*length),
                    parameter_at_length(segment, fraction_end*length))
    if segment.get("type") == "line":
        a = np.asarray(segment["start"], dtype=float)
        b = np.asarray(segment["end"], dtype=float)
        start = a if fraction_start <= 1e-9 else a + (b - a) * float(fraction_start)
        end = b if fraction_end >= 1.0 - 1e-9 else a + (b - a) * float(fraction_end)
        return {"type": "line", "start": start.tolist(), "end": end.tolist()}
    if segment.get("type") == "arc":
        start = _arc_point(segment, fraction_start)
        end = _arc_point(segment, fraction_end)
        clipped = dict(segment)
        clipped["start"] = start.tolist()
        clipped["end"] = end.tolist()
        clipped["angle_deg"] = float(segment["angle_deg"]) * (fraction_end - fraction_start)
        return clipped
    raise ValueError(f"unsupported engineered segment type: {segment.get('type')}")


def clip_engineered_segments(segments: list[dict], start_s: float, end_s: float) -> list[dict]:
    """Clip line/arc geometry to one cumulative centreline interval."""
    if end_s <= start_s + 1e-7:
        return []
    clipped: list[dict] = []
    current = 0.0
    for segment in segments:
        length = engineered_segment_length(segment)
        overlap_start = max(float(start_s), current)
        overlap_end = min(float(end_s), current + length)
        if overlap_end - overlap_start > 1e-7 and length > 1e-9:
            item = _clip_engineered_segment(
                segment,
                (overlap_start - current) / length,
                (overlap_end - current) / length,
            )
            if item is not None:
                clipped.append(item)
        current += length
        if current >= end_s - 1e-7:
            break
    return clipped


def path_point_at_s(path: np.ndarray, distance_s: float) -> np.ndarray:
    """Interpolate a sampled path point at cumulative distance ``distance_s``."""
    points = np.asarray(path, dtype=float)
    if len(points) == 0:
        raise ValueError("cannot interpolate an empty path")
    lengths = cumulative_lengths(points)
    target = min(max(float(distance_s), 0.0), float(lengths[-1]))
    index = int(np.searchsorted(lengths, target, side="right") - 1)
    index = min(max(index, 0), len(points) - 2) if len(points) > 1 else 0
    if len(points) == 1 or lengths[index + 1] <= lengths[index] + 1e-12:
        return points[index].copy()
    ratio = (target - lengths[index]) / (lengths[index + 1] - lengths[index])
    return points[index] + ratio * (points[index + 1] - points[index])


def sample_engineered_segments(segments: list[dict], step: float = 8.0, arc_step_deg: float = 4.0) -> np.ndarray:
    """Sample exact line/arc geometry, retaining every true segment endpoint."""
    points = []
    for segment in segments:
        if segment["type"] == "spline":
            from hose_spline import sample
            local = sample(segment, step=step, chord_error=.01)
            points.extend(np.asarray(p, dtype=float) for p in (local[1:] if points else local))
            continue
        length = engineered_segment_length(segment)
        count = max(1, int(math.ceil(length / step)))
        if segment["type"] == "arc":
            count = max(count, int(math.ceil(abs(float(segment["angle_deg"])) / arc_step_deg)))
        if not points:
            points.append(np.asarray(segment["start"], dtype=float))
        for index in range(1, count + 1):
            fraction = index / count
            if segment["type"] == "spline":
                from hose_spline import evaluate, parameter_at_length
                point = evaluate(segment, parameter_at_length(segment, fraction*length))
            elif segment["type"] == "arc":
                point = _arc_point(segment, fraction)
            else:
                point = (np.asarray(segment["end"], dtype=float) if index == count else
                         np.asarray(segment["start"], dtype=float) + fraction * (
                             np.asarray(segment["end"], dtype=float) - np.asarray(segment["start"], dtype=float)))
            points.append(point)
    return np.asarray(points, dtype=float)


def sampled_path_slice(path: np.ndarray, start_s: float, end_s: float) -> np.ndarray:
    """Return a sampled-path slice with exact boundary points."""
    points = np.asarray(path, dtype=float)
    lengths = cumulative_lengths(points)
    start_s = min(max(float(start_s), 0.0), float(lengths[-1]))
    end_s = min(max(float(end_s), start_s), float(lengths[-1]))
    selected = [path_point_at_s(points, start_s)]
    selected.extend(
        point for point, value in zip(points[1:-1], lengths[1:-1])
        if start_s + 1e-7 < value < end_s - 1e-7
    )
    selected.append(path_point_at_s(points, end_s))
    result = remove_close_points(np.asarray(selected, dtype=float), 1e-7)
    return result if len(result) >= 2 else np.vstack([result, result])


def build_component_geometry(sampled: np.ndarray, engineered_segments: list[dict], layout: dict, ring_count: int,
                             *, sample_step: float = 8.0) -> list[dict]:
    """Create material-specific meshes and CATIA-ready clipped segments."""
    result = []
    total = sum(engineered_segment_length(segment) for segment in engineered_segments)
    for component in layout.get("components", []):
        start_s = max(0.0, min(float(component["start_s"]), total))
        end_s = max(start_s, min(float(component["end_s"]), total))
        segments = component.get("segments") or clip_engineered_segments(engineered_segments, start_s, end_s)
        local_path = sample_engineered_segments(segments, step=sample_step, arc_step_deg=2.0)
        kind = str(component["kind"])
        spec = getattr(settings, "PIPE_SPECS", {}).get(component.get("spec_id"), {})
        result.append({
            **component,
            "outer_diameter": component.get("outer_diameter", 2*float(component["outer_radius"])),
            "inner_diameter": component.get("inner_diameter", spec.get("inner_diameter")),
            "wall_thickness": component.get("wall_thickness", spec.get("wall_thickness")),
            "start_s": start_s,
            "end_s": end_s,
            "length_mm": end_s - start_s,
            "color": COMPONENT_COLORS[kind],
            "path": local_path.tolist(),
            "mesh": tube_mesh(local_path, float(component["outer_radius"]), ring_count),
            "segments": segments,
        })
    return result


def _hose_bend_assignments(control, entries, fixed_points, profile):
    """Generate reference fillets wholly inside the configured flexible bodies.

    For a turn of theta radians, R*theta is the arc length and
    R*tan(theta/2) is the tangent setback. Both sleeves and their metal
    back lengths must fit beyond these tangencies on their respective legs.
    """
    groups = []
    for entry_index, entry in enumerate(entries):
        length = float(entry.get("hose_length_mm", entry.get("min_length_mm", settings.DEFAULT_HOSE_LENGTH_MM)))
        sleeve = float(entry.get("sleeve_length_mm", settings.DEFAULT_ALUMINUM_SLEEVE_LENGTH_MM))
        limit = float(entry["minimum_bend_radius_mm"])
        spec = profile["core_spec"] if profile["core_spec"] == "metal_19_05" else entry["cover_spec"]
        limits = _sleeve_back_length_limits(profile, spec)
        reserve = sleeve + (limits[1] if limits else 0.)
        options = []
        eligible = {}
        for index in range(1, len(control)-1):
            point = control[index]
            if any(dist(point, protected) < 1e-6 for protected in fixed_points):
                continue
            angle = math.radians(turn_angle_degrees(*control[index-1:index+2]))
            if not 1e-4 < angle < math.pi - 1e-4:
                continue
            eligible[index] = angle
            room = min(dist(control[index-1], point), dist(point, control[index+1])) - reserve
            room_cap = room/math.tan(angle/2)
            if room_cap <= limit:
                continue
            # A short saved seed can be too short even for a circular turn at
            # R=3D. Allow a larger reference in the available support space.
            upper = min(max(length/angle, 1.25*limit), room_cap)
            # Try the smoothest fit first, then radii with more tangent room.
            radii = [upper, (upper+limit)/2, limit + (upper-limit)/4]
            for bend_radius in radii:
                options.append(((entry_index, tuple(point), bend_radius),))
        # A single planar flex body can span successive corners. Internal
        # tangencies share a leg; only the two outside legs carry sleeves.
        for first in eligible:
            a, b, c = control[first-1:first+2]
            normal = norm(np.cross(b-a, c-b))
            k_first = math.tan(eligible[first]/2.)
            k_prev = k_first
            span = 0.
            coefficient = eligible[first]
            room_cap = (dist(a, b)-reserve)/k_first
            for last in range(first+1, len(control)-1):
                if last not in eligible or abs(np.dot(control[last+1]-a, normal)) > 1e-6:
                    break
                k = math.tan(eligible[last]/2.)
                internal_leg = dist(control[last-1], control[last])
                span += internal_leg
                room_cap = min(room_cap, internal_leg/(k_prev+k))
                if room_cap <= limit:
                    break
                # Enclosing length = internal legs minus their two setbacks
                # per leg, plus the developed lengths of all the reference arcs.
                coefficient += eligible[last]-k_prev-k
                k_prev = k
                lower = limit
                upper = min(room_cap, (dist(control[last], control[last+1])-reserve)/k)
                if coefficient > 1e-9:
                    upper = min(upper, max((length-span)/coefficient, 1.25*limit))
                if upper > lower:
                    for radius in (upper, (lower+upper)/2):
                        options.append(tuple((entry_index, tuple(q), radius) for q in control[first:last+1]))
        if options:
            groups.append(options)
    # Most problems need only one flexible bend. Several separately
    # configured hoses can each take a turn when that is required.
    for count in range(1, len(groups)+1):
        for group in itertools.combinations(groups, count):
            for assignments in itertools.product(*group):
                choices = tuple(itertools.chain.from_iterable(assignments))
                if len({point for _, point, _ in choices}) == len(choices):
                    yield choices


def engineer_route(source_route: dict, color: str, params: dict) -> dict:
    from v3_geometry import sleeve_checks
    route_name = source_route.get("name", "route")
    guide = np.asarray(source_route["path"], dtype=float)
    guide = remove_close_points(guide, 1e-6)
    hard_points = [
        np.asarray(point, dtype=float)
        for point in params.get("hard_waypoints", source_route.get("hard_waypoints", []))
    ]
    hard_names = list(params.get("hard_waypoint_names", source_route.get("hard_waypoint_names", [])))
    ordered = params.get("ordered_waypoints", [])
    editor_points = [np.asarray(p["point"], dtype=float) for p in ordered if p["source"] == "editor"]
    required_points = [np.asarray(p["point"], dtype=float) for p in ordered] if ordered else hard_points
    clamps = clamp_records(params.get("clamp_segments"))
    clamp_ends = [np.asarray(item[key]) for item in clamps for key in ("entry", "exit")]
    required_points = [*required_points, *clamp_ends]
    cancelled = params.get("cancelled", lambda: False)
    if ordered:
        from pipe_ui.editing import ordered_waypoint_report
    constraint_profile = params.get("constraint_profile") or active_constraint_profile()
    collision_sample_step = float(params.get("collision_sample_step_mm", 8.0))
    if not math.isfinite(collision_sample_step) or not 2.0 <= collision_sample_step <= 8.0:
        raise ValueError("collision_sample_step_mm must be between 2 and 8 mm")
    route_start = np.asarray(params.get("start", settings.START), dtype=float)
    route_goal = np.asarray(params.get("goal", settings.GOAL), dtype=float)
    route_start_dir = np.asarray(
        params.get("start_dir", settings.START_DIR_POINT), dtype=float
    )
    route_goal_dir = np.asarray(
        params.get("goal_dir", settings.GOAL_DIR_POINT), dtype=float
    )

    tangent_info = source_route.get("search", {}).get("endpoint_tangency", {})
    start_count = int(tangent_info.get("start", {}).get("curve_point_count", 0))
    goal_count = int(tangent_info.get("goal", {}).get("curve_point_count", 0))
    protected = (
        tangent_info.get("applied", False)
        and start_count >= 2
        and goal_count >= 2
        and start_count + goal_count <= len(guide) + 2
    )

    if protected:
        start_curve = guide[:start_count]
        goal_curve = guide[len(guide) - goal_count:]
        central_guide = guide[start_count - 1:len(guide) - goal_count + 1]
    else:
        start_curve = goal_curve = None
        central_guide = guide

    central_z_smoothed, z_keep_indices = smooth_z_profile(central_guide, params["z_tolerance"])
    central_control = rdp(central_z_smoothed, params["simplify_tolerance"])
    central_control = remove_close_points(central_control, params["min_segment_length"])
    central_before_s_bend = central_control.copy()
    central_control, s_bend_removed = remove_local_s_bends(
        central_control,
        params["s_bend_min_turn_deg"],
        params["s_bend_max_span"],
        params["s_bend_min_detour"],
    )
    central_control = remove_close_points(central_control, params["min_segment_length"])
    wiggle_removed = 0
    if route_name in params["wiggle_smooth_route_names"]:
        central_control, wiggle_removed = remove_local_s_bends(
            central_control,
            params["wiggle_min_turn_deg"],
            params["wiggle_max_span"],
            params["wiggle_min_detour"],
        )
        central_control = remove_close_points(central_control, params["min_segment_length"])

    if protected:
        def join_protected(middle: np.ndarray) -> np.ndarray:
            return remove_close_points(
                np.vstack([start_curve[:-1], middle, goal_curve[1:]]),
                1e-6,
            )

        z_smoothed_guide = join_protected(central_z_smoothed)
        control_before_s_bend = join_protected(central_before_s_bend)
        control = join_protected(central_control)
    else:
        z_smoothed_guide = central_z_smoothed
        control_before_s_bend = central_before_s_bend
        control = central_control

    max_turn_count = max(1, int(params["max_turn_count"]))
    collision_model = params.get("collision_model")
    allow_soft = bool(source_route.get("allow_soft", False))
    params = {**params, "search_hose_shapes": True, "hose_allow_soft": allow_soft}
    keep_controls = bool(ordered or clamps or params.get("preserve_corridor_controls"))
    if keep_controls:
        # These legs preserve ordered points or explicitly leave room between
        # metal bends and sleeves. Simplifying them could remove that room.
        control = guide.copy()
    elif protected:
        start = guide[0]
        goal = guide[-1]
        # main2 already builds a protected endpoint chain:
        # endpoint -> 30 mm tangent anchor -> direction-filtered connector.
        # Preserve its connector while choosing the middle portion. The anchor
        # may subsequently slide along its prescribed tangent for a small bend;
        # every resulting line/arc candidate still undergoes clearance checks.
        start_count = max(2, min(start_count, len(guide)))
        goal_count = max(2, min(goal_count, len(guide) - start_count + 1))
        middle_start = start_count - 1
        middle_end = len(guide) - goal_count
        middle_candidates = remove_close_points(guide[middle_start:middle_end + 1], 1e-6)
        if len(middle_candidates) == 1:
            middle_control = middle_candidates
        elif collision_model is not None:
            middle_control = collision_constrained_control_path(
                middle_candidates, max_turn_count + 2, collision_model, allow_soft
            )
        else:
            middle_control = simplify_to_max_points(middle_candidates, max_turn_count)
        control = remove_close_points(
            np.vstack([
                guide[:middle_start],
                middle_control,
                guide[middle_end + 1:],
            ]),
            1e-6,
        )
        control_before_s_bend = control.copy()
    else:
        if collision_model is not None:
            control = collision_constrained_control_path(
                z_smoothed_guide, max_turn_count + 2, collision_model, allow_soft
            )
        else:
            control = simplify_to_max_points(control, max_turn_count + 2)
        control_before_s_bend = control.copy()

    if hard_points:
        control = preserve_hard_waypoints(control, guide, hard_points)

    # 合并内部小角度抖动，保留决定起终点方向的首末控制点和硬挂点。
    control = merge_small_turns(
        control,
        float(getattr(settings, "BEND_ANGLE_MINIMUM_DEG", 5.0)),
        preserve_points=required_points,
    )
    control_before_s_bend = control.copy()

    preferred_radius = float(constraint_profile["preferred_bend_radius"])
    minimum_radius = float(constraint_profile["minimum_bend_radius"])
    radius_step = max(float(params["bend_radius_step"]), 1.0)
    radii = []
    radius = preferred_radius
    while radius > minimum_radius + 1e-9:
        radii.append(radius)
        radius -= radius_step
    radii.append(minimum_radius)

    control_options = [remove_close_points(control, 1e-6)]
    fallback_control = merge_small_turns(
        remove_close_points(guide, 1e-6),
        float(getattr(settings, "BEND_ANGLE_MINIMUM_DEG", 5.0)),
        preserve_points=required_points,
    )
    if hard_points:
        fallback_control = preserve_hard_waypoints(fallback_control, guide, hard_points)
    if len(fallback_control) <= max_turn_count + 2 and not np.array_equal(control_options[0], fallback_control):
        control_options.append(fallback_control)
    control_options = [
        option if keep_controls else adjust_endpoint_small_turns(option, float(getattr(settings, "BEND_ANGLE_MINIMUM_DEG", 5.0)))
        for option in control_options
    ]

    engineered = None
    used_radius = None
    used_control = None
    used_hose_layout = None
    radius_search = []
    radius_candidates = []
    rejection_counts = {}
    sleeve_layout_rejected = False
    tried_reference_curves = set()
    # Preserve existing successful geometry: exhaust the original candidate
    # order and radii before considering any additional endpoint dogleg.
    endpoint_probe = params.get("endpoint_hose_support")
    control_search = ([(control_options[0], False)] if endpoint_probe else
                      [(control, recovery) for recovery in (False, True) for control in control_options])
    for control_candidate, repair_large_turns in control_search:
        radius_values = [endpoint_probe["metal_radius"]] if endpoint_probe else list(radii)
        adaptive = [] if endpoint_probe else _adaptive_radius_candidates(
            control_candidate,
            minimum_radius,
            preferred_radius,
            float(params.get("fillet_min_straight_mm", 5.0)),
            hard_points,
            float(params.get("hard_waypoint_min_straight_mm", 15.0)),
            float(params.get("adaptive_bend_radius_step_mm", 1.0)),
            float(params.get("allow_large_turn_after_deg", 90.0)),
            params.get("hard_waypoint_tangent_directions"),
        )
        if adaptive:
            # In material recovery a large corner may be entirely flexible.
            # Try the specified metal tooling first, then the remaining radii.
            radius_values = list(dict.fromkeys([*radii, *adaptive])) if params.get("hose_bend_search") else adaptive
        radius_candidates.extend(float(value) for value in radius_values)
        for radius in radius_values:
            if cancelled():
                raise RuntimeError("已取消全线重新规划")
            radius_search.append(float(radius))
            transition_controls = _endpoint_transition_variants(
                control_candidate,
                radius,
                route_start_dir - route_start,
                route_goal_dir - route_goal,
                required_points,
                float(params.get("fillet_min_straight_mm", 5.0)),
                repair_large_turns=repair_large_turns,
                maximum_turn_deg=constraint_profile["bend_angle_maximum"],
            )
            def bend_options(transition):
                if endpoint_probe:
                    yield ()
                    return
                if not params.get("hose_bend_search"):
                    yield ()
                    if not any(turn_angle_degrees(*transition[i-1:i+2]) > constraint_profile["bend_angle_maximum"]+1e-6
                               for i in range(1, len(transition)-1)):
                        return
                yield from _hose_bend_assignments(transition, constraint_profile["pipe_segments"],
                                                  required_points, constraint_profile)

            candidates = ((transition, bends) for transition in transition_controls for bends in bend_options(transition))
            for transition_control, hose_bends in candidates:
                if cancelled():
                    raise RuntimeError("已取消全线重新规划")
                try:
                    candidate = build_line_arc_route(
                        transition_control,
                        radius,
                        params.get("arc_segment_max_angle_deg", params["max_bend_angle_deg"]),
                        params["arc_sample_angle_deg"],
                        params["min_corner_angle_deg"],
                        protected_points=hard_points,
                        protected_straight_min_mm=float(
                            params.get("hard_waypoint_min_straight_mm", 15.0)
                        ),
                        minimum_straight_mm=float(
                            params.get("fillet_min_straight_mm", 5.0)
                        ),
                        allow_large_turn_after_deg=float(params.get(
                            "physical_max_bend_angle_deg", constraint_profile["bend_angle_maximum"]
                        )),
                        protected_tangent_directions=params.get(
                            "hard_waypoint_tangent_directions"
                        ),
                        protected_tangent_tolerance_deg=float(
                            params.get("hard_waypoint_tangent_tolerance_deg", 5.0)
                        ),
                        positional_points=editor_points,
                        **({"clamp_segments": clamps} if clamps else {}),
                        **({"hose_bends": hose_bends} if hose_bends else {}),
                    )
                except UniformBendRadiusError:
                    # A corner that cannot fit this one radius invalidates the
                    # complete candidate. All remaining metal uses one radius.
                    continue
                if hose_bends:
                    # A different trial metal radius can produce exactly the
                    # same reference if every affected corner is inside a hose.
                    reference_key = (tuple((s["type"], tuple(s["start"]), tuple(s["end"]),
                                            tuple(s.get("center", ()))) for s in candidate["segments"]),
                                     tuple(sorted(candidate["hose_reference_intervals"].items())))
                    if reference_key in tried_reference_curves:
                        continue
                    tried_reference_curves.add(reference_key)
                if not candidate["corner_angle_valid"] or not candidate["protected_waypoint_geometry"]["valid"]:
                    continue
                if not clamp_segment_report(candidate["segments"], clamps)["valid"]:
                    rejection_counts["clamp_segment"] = rejection_counts.get("clamp_segment", 0) + 1
                    continue
                if ordered and not ordered_waypoint_report(candidate["segments"], ordered, .1)["valid"]:
                    rejection_counts["editor_waypoint"] = rejection_counts.get("editor_waypoint", 0) + 1
                    continue
                collision_report = (
                    joint_validate_path(
                        collision_model, candidate["sampled_path"], sample_step=collision_sample_step
                    )
                    if collision_model is not None and not hose_bends else None
                )
                clearance_ok = collision_report is None or (
                    collision_report["hard_bad_segments"] == 0
                    and collision_report.get("inter_pipe_bad_segments", 0) == 0
                    and (allow_soft or collision_report["soft_bad_segments"] == 0)
                )
                geometry_report = validate_engineered_geometry(
                    candidate["segments"], route_start, route_goal,
                    route_start_dir - route_start,
                    route_goal_dir - route_goal,
                )
                if (keep_controls or hose_bends) and (not clearance_ok or not geometry_report["valid"]):
                    reason = "environment_or_pipe_clearance" if not clearance_ok else "geometry_continuity"
                    rejection_counts[reason] = rejection_counts.get(reason, 0) + 1
                    continue
                hose_layout = _build_hose_layout_for_route(
                    candidate["sampled_path"],
                    constraint_profile.get("pipe_segments", []),
                    getattr(settings, "PIPE_SPECS", {}),
                    candidate["segments"],
                    {**params, "hose_reference_intervals": candidate["hose_reference_intervals"]} if hose_bends else params,
                    collision_model,
                )
                if not hose_layout.get("valid"):
                    # Include all positions, even if the chosen diagnostic
                    # layout reports a different failure from other positions.
                    position_rules = hose_layout.get("position_search", {}).get("rejection_counts", {})
                    sleeve_layout_rejected |= any(rule.startswith("aluminum_sleeve_") for rule in position_rules)
                    for failure in hose_layout.get("hard_failures", []):
                        reason = failure.get("reason") or failure.get("rule", "hose_layout")
                        sleeve_layout_rejected |= (failure.get("rule", "").startswith("aluminum_sleeve_")
                                                   or "铝套" in reason)
                        rejection_counts[reason] = rejection_counts.get(reason, 0)+1
                    continue
                if hose_layout.get("engineered_segments"):
                    candidate["segments"] = hose_layout["engineered_segments"]
                    candidate["sampled_path"] = sample_engineered_segments(
                        candidate["segments"], step=collision_sample_step, arc_step_deg=2.)
                    candidate["protected_waypoint_geometry"] = validate_hard_waypoint_geometry(
                        candidate["segments"], hard_points,
                        float(params.get("hard_waypoint_min_straight_mm", 15.)),
                        tangent_directions=params.get("hard_waypoint_tangent_directions"),
                        tangent_tolerance_deg=float(params.get("hard_waypoint_tangent_tolerance_deg", 5.)))
                    geometry_report = validate_engineered_geometry(
                        candidate["segments"], route_start, route_goal,
                        route_start_dir-route_start, route_goal_dir-route_goal)
                    collision_report = (joint_validate_path(collision_model, candidate["sampled_path"],
                        sample_step=collision_sample_step) if collision_model is not None else None)
                    clearance_ok = collision_report is None or (
                        collision_report["hard_bad_segments"] == 0
                        and collision_report.get("inter_pipe_bad_segments", 0) == 0
                        and (allow_soft or collision_report["soft_bad_segments"] == 0))
                constraint_report = validate_route_constraints(
                    candidate["sampled_path"], candidate, constraint_profile,
                    collision_model=collision_model,
                    hose_layout=hose_layout,
                    metal_segment_groups=[c["segments"] for c in hose_layout.get("components", [])
                                          if c["kind"] == "aluminum"] if hose_layout.get("engineered_segments") else None,
                    sleeve_specs=sleeve_checks(
                        hose_layout.get("components", []), constraint_profile["core_spec"]),
                )
                candidate["clamp_segment_report"] = clamp_segment_report(
                    candidate["segments"], clamps,
                    hose_layout["components"] if hose_layout.get("enabled") else None)
                if (candidate["corner_angle_valid"] and clearance_ok
                        and constraint_report["valid"] and geometry_report["valid"]
                        and candidate["clamp_segment_report"]["valid"]
                        and candidate["protected_waypoint_geometry"]["valid"]):
                    engineered = candidate
                    used_radius = radius
                    used_control = transition_control
                    used_hose_layout = hose_layout
                    break
            if engineered is not None:
                break
        if engineered is not None:
            break
    if engineered is None:
        can_search_material_bends = bool(constraint_profile.get("pipe_segments")) and len(guide) > 2
        error_type = SleeveLayoutSearchError if sleeve_layout_rejected or can_search_material_bends else RouteEngineeringError
        labels = {"aluminum_sleeve_axis_clearance": "铝套轴线至障碍物的距离不足",
                  "aluminum_sleeve_back_length": "铝套后方直段长度不足",
                  "hose_reference_coverage": "指定胶管位置无法完整容纳设计弯段",
                  "hose_protected_waypoint": "胶管覆盖挂点保护直段",
                  "clamp_segment": "卡扣正向金属直线不完整",
                  "environment_or_pipe_clearance": "环境或管间净距不足",
                  "geometry_continuity": "端部方向或曲线连续性不合格"}
        details = "、".join(f"{labels.get(rule, rule)}（{count} 次）"
                           for rule, count in rejection_counts.items())
        message = (f"{route_name} 未找到同时满足净距、折弯工艺和端部相切要求的工程曲线。"
                   f"金属弯曲半径下限 {minimum_radius:g} mm，完整弯角上限 "
                   f"{constraint_profile['bend_angle_maximum']:g}°。")
        if details:
            message += f"候选未通过的检查：{details}。"
        raise error_type(message, rejection_counts)
    control = used_control
    control_before_s_bend = used_control
    sampled = engineered["sampled_path"]
    exact_length = sum(engineered_segment_length(segment) for segment in engineered["segments"])
    if used_hose_layout is None:
        used_hose_layout = _build_hose_layout_for_route(
            sampled,
            constraint_profile.get("pipe_segments", []),
            getattr(settings, "PIPE_SPECS", {}),
            engineered["segments"],
            params,
            collision_model,
        )
    from v3_geometry import effective_specs
    final_metal_spec = effective_specs(constraint_profile["core_spec"], None,
                                       params.get("engineering_parameters"))[constraint_profile["core_spec"]]
    component_geometry = build_component_geometry(
        sampled,
        engineered["segments"],
        used_hose_layout if used_hose_layout.get("enabled") else {
            "components": [{
                "kind": "aluminum",
                "spec_id": constraint_profile["core_spec"],
                "start_s": 0.0,
                "end_s": exact_length,
                "outer_radius": constraint_profile["core_outer_radius"],
                "outer_diameter": final_metal_spec["outer_diameter"],
                "inner_diameter": final_metal_spec["inner_diameter"],
                "wall_thickness": final_metal_spec["wall_thickness"],
                "length_mm": exact_length,
            }]
        },
        params["tube_segments"],
        sample_step=collision_sample_step,
    )
    tube = component_geometry[0]["mesh"] if len(component_geometry) == 1 else tube_mesh(
        sampled,
        float(params.get("pipe_radius", constraint_profile["envelope_radius"])),
        params["tube_segments"],
    )
    hanger_report = hanger_distance_report(
        sampled,
        params.get("hanger_points", []),
        params.get("hanger_distance_range", 100.0),
    )
    hard_report = hard_waypoint_report(sampled, hard_points, hard_names, tolerance=0.0)
    if not hard_report["all_within_tolerance"]:
        raise RuntimeError(f"{route_name}: engineered route does not pass every required guardian")
    hard_conflicts = (
        hard_conflict_report(collision_model, sampled, sample_step=collision_sample_step)
        if collision_model is not None else
        {"count": 0, "components": [], "segments": [], "allowed": False}
    )

    from v3_geometry import bend_counts
    return {
        "name": route_name,
        "constraint_version": "v3",
        "engineering_parameters": dict(params.get("engineering_parameters") or {}),
        "ui_environment_checked": collision_model is not None,
        **bend_counts(component_geometry),
        "pipe_id": params.get("pipe_id"),
        "start": route_start.tolist(),
        "goal": route_goal.tolist(),
        "color": COMPONENT_COLORS["aluminum"],
        "route_color": color,
        "bend_radius": float(used_radius),
        # 搜索参考值与最终值分别记录；实际圆弧半径以 bend_radius 为准。
        "requested_bend_radius": float(preferred_radius),
        "active_pipe_spec": constraint_profile["active_spec"],
        "core_spec": constraint_profile["core_spec"],
        "cover_spec": constraint_profile["cover_spec"],
        "pipe_spec_ids": constraint_profile["spec_ids"],
        "core_outer_radius": constraint_profile["core_outer_radius"],
        "route_max_envelope_radius": float(params.get("pipe_radius", constraint_profile["envelope_radius"])),
        "pipe_segments": constraint_profile["pipe_segments"],
        "max_bend_angle_deg": params.get("arc_segment_max_angle_deg", params["max_bend_angle_deg"]),
        "arc_segment_max_angle_deg": params.get("arc_segment_max_angle_deg", params["max_bend_angle_deg"]),
        "physical_max_bend_angle_deg": constraint_profile["bend_angle_maximum"],
        "arc_sample_angle_deg": params["arc_sample_angle_deg"],
        "max_turn_count": int(max_turn_count),
        "simplify_tolerance": params["simplify_tolerance"],
        "z_simplify_tolerance": params["z_tolerance"],
        "z_simplify_points": len(z_keep_indices),
        "endpoint_tangent_protected": bool(protected),
        "start_tangent_point_count": int(start_count if protected else 0),
        "goal_tangent_point_count": int(goal_count if protected else 0),
        "z_total_variation_before": total_variation(guide[:, 2]),
        "z_total_variation_after": total_variation(z_smoothed_guide[:, 2]),
        "guide_path": guide.tolist(),
        "z_smoothed_guide_path": z_smoothed_guide.tolist(),
        "control_path_before_s_bend": control_before_s_bend.tolist(),
        "control_path": control.tolist(),
        "s_bend_removed_points": int(s_bend_removed),
        "wiggle_removed_points": int(wiggle_removed),
        "engineered_path": sampled.tolist(),
        "collision_path": sampled.tolist(),
        "collision_sample_step_mm": collision_sample_step,
        "segments": engineered["segments"],
        "tube_mesh": tube,
        "guide_length": path_length(guide),
        "engineered_length": exact_length,
        "arc_count": sum(s["type"] == "arc" for s in engineered["segments"]),
        "turn_count": bend_counts(component_geometry)["total_bend_count"],
        "main_turn_count": bend_counts(component_geometry)["metal_bend_count"],
        "radius_reduced_count": engineered["radius_reduced_count"],
        "max_turn_angle_deg": engineered["max_turn_angle_deg"],
        "min_corner_angle_deg": engineered["min_corner_angle_deg"],
        "required_min_corner_angle_deg": engineered["required_min_corner_angle_deg"],
        "fillet_min_straight_mm": float(params.get("fillet_min_straight_mm", 5.0)),
        "allow_large_turn_after_deg": float(params.get("allow_large_turn_after_deg", 90.0)),
        "radius_search_mm": sorted({float(value) for value in radius_search}, reverse=True),
        "radius_candidate_range_mm": sorted({float(value) for value in radius_candidates}, reverse=True),
        "radius_selection": "largest_feasible_for_large_turn" if radius_search and radius_search[0] > preferred_radius else "preferred_then_minimum",
        "corner_angle_valid": bool(engineered["corner_angle_valid"]),
        "corner_angle_violations": engineered["corner_angle_violations"],
        "protected_waypoint_geometry": engineered["protected_waypoint_geometry"],
        "clamp_segments": clamps,
        "clamp_segment_report": engineered["clamp_segment_report"],
        "constraint_report": constraint_report,
        "hose_layout": used_hose_layout,
        "component_meshes": component_geometry,
        "component_segments": [
            {
                key: value
                for key, value in component.items()
                if key not in {"mesh"}
            }
            for component in component_geometry
        ],
        "geometry_report": geometry_report,
        "collision_report": collision_report,
        "hard_conflicts": hard_conflicts["segments"],
        "hard_conflict_components": hard_conflicts["components"],
        "hard_conflicts_allowed": bool(hard_conflicts["allowed"]),
        "hanger_distance": hanger_report,
        "hanger_valid": bool(hanger_report["all_within_range"]),
        "hard_waypoints": [point.tolist() for point in hard_points],
        "hard_waypoint_names": hard_names,
        "hard_waypoint_tangent_directions": params.get("hard_waypoint_tangent_directions", []),
        "hard_waypoint_tangent_tolerance_deg": float(
            params.get("hard_waypoint_tangent_tolerance_deg", 5.0)
        ),
        "hard_waypoint_report": hard_report,
        "hard_waypoint_valid": bool(hard_report["all_within_tolerance"]),
    }


def make_engineering_params(pipe=None, collision_model=None) -> dict:
    """Build engineering parameters for the default or one multi-pipe instance.

    The command-line single-pipe path keeps using ``settings.py``.  A
    multi-pipe caller can provide an object with endpoint and specification
    attributes without rewriting the global settings file.
    """
    def value(name, default=None):
        if pipe is None:
            return default
        if isinstance(pipe, dict):
            return pipe.get(name, default)
        return getattr(pipe, name, default)

    spec_id = value("pipe_spec", getattr(settings, "ACTIVE_PIPE_SPEC", ""))
    radius = value("planning_radius", value("outer_radius", None))
    if radius is None:
        radius = value("radius", None)
    profile = active_constraint_profile(
        spec_id=spec_id,
        envelope_radius=float(radius) if radius is not None else None,
        pipe_segments=value("pipe_segments", None),
        overrides=value("engineering_parameters", None),
    )
    if radius is None:
        radius = profile["envelope_radius"]
    arc_segment_max_angle = float(getattr(
        settings,
        "ENGINEERING_ARC_SEGMENT_MAX_ANGLE_DEG",
        getattr(settings, "ENGINEERING_MAX_BEND_ANGLE_DEG", 90.0),
    ))
    required_hangers = value("required_hangers", ())
    hard_waypoints = []
    hard_waypoint_names = []
    for guardian in required_hangers or ():
        point = guardian.get("point") if isinstance(guardian, dict) else getattr(guardian, "point", None)
        name = guardian.get("name") if isinstance(guardian, dict) else getattr(guardian, "name", None)
        if point is None:
            raise ValueError(f"required guardian {name or '(unnamed)'} has no point")
        hard_waypoints.append(list(point))
        hard_waypoint_names.append(str(name or f"GUADIAN_{len(hard_waypoint_names) + 1}"))
    tangent_by_guardian = {
        str(item.get("guardian_name")): item
        for item in (value("double_clamp_constraints", ()) or ())
        if isinstance(item, dict) and item.get("guardian_name")
    }
    hard_waypoint_tangent_directions = [
        tangent_by_guardian.get(name, {}).get("connector")
        for name in hard_waypoint_names
    ]
    tangent_tolerances = [
        float(tangent_by_guardian[name].get("tangent_tolerance_deg", 5.0))
        for name in hard_waypoint_names
        if name in tangent_by_guardian
    ]
    configured_fillet_straight = float(
        getattr(settings, "ENGINEERING_FILLET_MIN_STRAIGHT_MM", 5.0)
    )
    spec_fillet_straight = profile.get("straight_minimum")
    fillet_min_straight = max(
        configured_fillet_straight,
        float(spec_fillet_straight) if spec_fillet_straight is not None else 0.0,
    )
    return {
        "constraint_profile": profile,
        "engineering_parameters": dict(value("engineering_parameters", {}) or {}),
        "collision_sample_step_mm": float((value("engineering_parameters", {}) or {}).get("collision_sample_step_mm", 8.0)),
        "bend_radius": profile["preferred_bend_radius"],
        "max_bend_angle_deg": arc_segment_max_angle,
        "arc_segment_max_angle_deg": arc_segment_max_angle,
        "physical_max_bend_angle_deg": profile["bend_angle_maximum"],
        "min_corner_angle_deg": 180.0 - profile["bend_angle_maximum"],
        "arc_sample_angle_deg": float(getattr(settings, "ENGINEERING_ARC_SAMPLE_ANGLE_DEG", 4.0)),
        "max_turn_count": int(getattr(settings, "ENGINEERING_MAX_TURN_COUNT", 4)),
        "min_bend_radius": profile["minimum_bend_radius"],
        "bend_radius_step": float(getattr(settings, "ENGINEERING_BEND_RADIUS_STEP", 10.0)),
        "collision_model": collision_model,
        "simplify_tolerance": float(getattr(settings, "ENGINEERING_SIMPLIFY_TOLERANCE", 25.0)),
        "z_tolerance": float(getattr(settings, "ENGINEERING_Z_SIMPLIFY_TOLERANCE", 80.0)),
        "min_segment_length": float(getattr(settings, "ENGINEERING_MIN_SEGMENT_LENGTH", 40.0)),
        "fillet_min_straight_mm": fillet_min_straight,
        "allow_large_turn_after_deg": float(
            getattr(settings, "ENGINEERING_ALLOW_LARGE_TURN_AFTER_DEG", 90.0)
        ),
        "adaptive_bend_radius_step_mm": float(
            getattr(settings, "ENGINEERING_ADAPTIVE_BEND_RADIUS_STEP_MM", 1.0)
        ),
        "s_bend_min_turn_deg": float(getattr(settings, "ENGINEERING_S_BEND_MIN_TURN_DEG", 110.0)),
        "s_bend_max_span": float(getattr(settings, "ENGINEERING_S_BEND_MAX_SPAN", 420.0)),
        "s_bend_min_detour": float(getattr(settings, "ENGINEERING_S_BEND_MIN_DETOUR", 60.0)),
        "wiggle_smooth_route_names": set(getattr(settings, "ENGINEERING_WIGGLE_SMOOTH_ROUTE_NAMES", [])),
        "wiggle_min_turn_deg": float(getattr(settings, "ENGINEERING_WIGGLE_MIN_TURN_DEG", 55.0)),
        "wiggle_max_span": float(getattr(settings, "ENGINEERING_WIGGLE_MAX_SPAN", 430.0)),
        "wiggle_min_detour": float(getattr(settings, "ENGINEERING_WIGGLE_MIN_DETOUR", 45.0)),
        "pipe_radius": float(radius),
        "tube_segments": int(getattr(settings, "ENGINEERING_TUBE_SEGMENTS", 16)),
        "hanger_points": value("hanger_points", settings_hanger_points(settings)),
        "hanger_distance_range": float(value(
            "hanger_distance_range", getattr(settings, "HANGER_POINT_DISTANCE_RANGE", 100.0)
        )),
        "hard_waypoints": hard_waypoints,
        "clamp_segments": clamp_records(value("clamp_segments", ())),
        "hard_waypoint_names": hard_waypoint_names,
        "hard_waypoint_tangent_directions": hard_waypoint_tangent_directions,
        "hard_waypoint_tangent_tolerance_deg": min(tangent_tolerances or [5.0]),
        "hard_waypoint_min_straight_mm": float(
            getattr(settings, "ENGINEERING_HARD_WAYPOINT_MIN_STRAIGHT_MM", 15.0)
        ),
        "pipe_id": value("pipe_id", None),
        "start": value("start", settings.START),
        "goal": value("goal", settings.GOAL),
        "start_dir": value("start_dir", settings.START_DIR_POINT),
        "goal_dir": value("goal_dir", settings.GOAL_DIR_POINT),
        "allow_hard_conflicts": bool(value("allow_hard_conflicts", False)),
    }


def _sleeve_recovery_guides(source, params, collision_model, stage="all"):
    """Recover clearance on either a straight span or two coplanar tangent arms."""
    profile = params["constraint_profile"]
    entries = profile.get("pipe_segments", [])
    if not entries:
        return
    minimum = float(profile["sleeve_axis_clearance_minimum"])
    path = np.asarray(source["path"], dtype=float)
    fixed = [*params.get("hard_waypoints", []), *[w["point"] for w in params.get("ordered_waypoints", [])],
             *(c[key] for c in params.get("clamp_segments", ()) for key in ("entry", "exit"))]
    cancelled = params.get("cancelled", lambda: False)
    tangents = source.get("search", {}).get("endpoint_tangency", {})
    start_count = max(2, int(tangents.get("start", {}).get("curve_point_count", 0)))
    goal_count = max(2, int(tangents.get("goal", {}).get("curve_point_count", 0)))

    # Two prescribed tangent rays can intersect even when the lattice connected
    # their short endpoint anchors with a diagonal and left no movable vertex.
    # Recover the exact tangent intersection in 3D (reject skew/backward rays).
    if stage != "extended" and len(path) >= 3:
        start_axis = norm(np.asarray(params.get("start_dir", path[1])) - path[0])
        goal_axis = norm(np.asarray(params.get("goal_dir", 2*path[-1]-path[-2])) - path[-1])
        normal = np.cross(start_axis, goal_axis)
        denom = float(np.dot(normal, normal))
        if denom > 1e-10:
            chord = path[-1] - path[0]
            from_start = float(np.dot(np.cross(chord, goal_axis), normal)/denom)
            to_goal = float(np.dot(np.cross(start_axis, chord), normal)/denom)
            corner = path[0] + from_start*start_axis
            if min(from_start, to_goal) > 0 and dist(corner, path[-1]-to_goal*goal_axis) < 1e-5:
                tangent_arms = np.array([path[0], corner, path[-1]])
                required = [w["point"] for w in params.get("ordered_waypoints", [])] or fixed
                stations = [project_point_to_path(q, tangent_arms) for q in required]
                # Keep each required point in its original order. An arm can
                # pass an existing fixed point without displacing it.
                on_arms = (all(error <= 1e-6 for _, error in stations)
                           and all(right[0] > left[0]+1e-6 for left, right in zip(stations, stations[1:])))
                vertices = [(0., path[0]), (from_start, corner), (from_start+to_goal, path[-1])]
                vertices.extend((station, q) for (station, _), q in zip(stations, required))
                direct = remove_close_points(np.asarray([q for _, q in sorted(vertices, key=lambda row: row[0])]), 1e-6)
                if on_arms and (direct.shape != path.shape or not np.allclose(direct, path, rtol=0, atol=1e-6)):
                    yield direct.tolist(), {"method": "intersect_endpoint_tangents", "adjusted_point": corner.tolist()}

    if collision_model is None:
        if stage != "short":
            yield path.tolist(), {"method": "original_guide_hose_bend"}
        return

    def corridor_margin(a, b, hose, sleeve):
        length = dist(a, b)
        span = hose + 2*sleeve
        if length < span:
            return -float("inf")
        # This coarse score only orders recovery guides. The selected line/arc
        # construction is independently checked at the final material stations.
        direction = (b-a)/length
        step = 5.
        stations = np.arange(0., length + step, step)
        distances = np.asarray([_sleeve_axis_distance(a+t*direction, collision_model)[0] for t in stations])
        width = int(math.ceil(sleeve/step)) + 1
        offset = int(round((hose+sleeve)/step))
        sleeves = np.lib.stride_tricks.sliding_window_view(distances, width).min(axis=1)
        pairs = np.minimum(sleeves[:-offset], sleeves[offset:])
        return float(max(pairs, default=0.)) - minimum

    def arm_margin(a, vertex, b, hose, sleeve, min_radius):
        incoming, outgoing = norm(vertex-a), norm(b-vertex)
        angle = math.atan2(np.linalg.norm(np.cross(incoming, outgoing)), np.dot(incoming, outgoing))
        if not 1e-4 < angle < math.pi-1e-4:
            return -float("inf")
        room = min(dist(vertex, a), dist(b, vertex)) - sleeve
        upper_radius = min(hose/angle, room/math.tan(angle/2))
        if upper_radius <= min_radius:
            return -float("inf")
        best = -float("inf")
        stations = np.linspace(0., sleeve, max(2, math.ceil(sleeve/5.)+1))
        # For each circular reference, put the surplus hose on either flank
        # or split it. Both sleeve intervals lie on their own straight axes.
        for radius in (upper_radius, (min_radius+upper_radius)/2):
            setback = radius*math.tan(angle/2)
            spare = max(0., hose-radius*angle)
            for left in (0., spare/2, spare) if spare > 1e-6 else (0.,):
                d1, d2 = setback+left, setback+spare-left
                if d1+sleeve > dist(vertex, a)+1e-6 or d2+sleeve > dist(b, vertex)+1e-6:
                    continue
                axes = [vertex-(d1+s)*incoming for s in stations] + [vertex+(d2+s)*outgoing for s in stations]
                score = min(_sleeve_axis_distance(point, collision_model)[0] for point in axes)
                best = max(best, score-minimum)
        return best

    options = []
    if stage != "short" and any(turn_angle_degrees(*path[i-1:i+2]) > .001 for i in range(1, len(path)-1)):
        yield path.tolist(), {"method": "original_guide_hose_bend"}
    for index in range(start_count, len(path)-goal_count):
        if any(dist(path[index], point) < 1e-6 for point in fixed):
            continue
        a, vertex, b = path[index-1:index+2]
        incoming, outgoing = norm(vertex-a), norm(b-vertex)
        normal = norm(np.cross(incoming, outgoing))
        # Probe directions intrinsic to the two arms, including rotation out
        # of their current plane. Keep Cartesian moves as additional options
        # for previously successful straight assemblies.
        directions = [norm(incoming-outgoing), norm(incoming+outgoing), normal]
        directions += [norm(normal+side*incoming) for side in (-1., 1.)]
        directions += [norm(normal+side*outgoing) for side in (-1., 1.)]
        for item in entries:
            hose = float(item.get("hose_length_mm", item.get("min_length_mm", settings.DEFAULT_HOSE_LENGTH_MM)))
            sleeve = float(item.get("sleeve_length_mm", settings.DEFAULT_ALUMINUM_SLEEVE_LENGTH_MM))
            min_radius = float(item.get("minimum_bend_radius_mm", 0.))
            offset = max(sleeve, minimum/2.)
            deltas = [np.asarray(delta) for delta in itertools.product((-offset, 0., offset), repeat=3) if any(delta)]
            if stage != "short":
                deltas.extend(direction*step for direction in directions if np.linalg.norm(direction) > .9
                              for step in (-min_radius, -offset, offset, min_radius) if step)
            seen = set()
            for delta in deltas:
                if cancelled():
                    raise RuntimeError("已取消全线重新规划")
                moved = vertex + delta
                key = tuple(np.round(moved, 7))
                if key in seen:
                    continue
                seen.add(key)
                straight = max(corridor_margin(a, moved, hose, sleeve), corridor_margin(moved, b, hose, sleeve))
                curved = arm_margin(a, moved, b, hose, sleeve, min_radius) if stage != "short" else -float("inf")
                if max(straight, curved) >= -1e-6:
                    options.append((max(straight, curved), index, moved, straight < -1e-6))
    yielded = set()
    for _, index, moved, curved in sorted(options, key=lambda row: -row[0]):
        key = (index, *moved)
        if key in yielded:
            continue
        yielded.add(key)
        variant = path.copy()
        variant[index] = moved
        yield variant.tolist(), {"method": "tangent_arms" if curved else "straight_span", "guide_point_index": index,
                                 "original_point": path[index].tolist(), "adjusted_point": moved.tolist()}
        if stage == "short" and len(yielded) == 4:
            return


def _clamp_companion_controls(pipe, reserved):
    """Seed a reconstruction from a verified companion, matching shared clamp stations."""
    constraints = getattr(pipe, "double_clamp_constraints", ())
    if not constraints:
        return
    own = {g.name: np.asarray(g.point) for g in pipe.required_hangers}
    for other, route in reserved:
        matches = [c for c in constraints if c["other_pipe_id"] == other.pipe_id]
        base = np.asarray(route.get("control_path", []), dtype=float)
        if not matches or len(base) < 5:
            continue
        anchors = {g.name: np.asarray(g.point) for g in other.required_hangers}
        pairs = []
        for constraint in matches:
            if constraint.get("clamp_id"):
                pairs.extend((np.asarray(constraint["other_"+key]), np.asarray(constraint[key]))
                             for key in ("entry", "exit"))
            else:
                pairs.append((anchors[constraint["other_guardian_name"]], own[constraint["guardian_name"]]))
        for points in (base, base[::-1]):
            marks = cumulative_lengths(points)
            knots = [(0., np.asarray(pipe.start)-points[0])]
            for ref, target in pairs:
                i = int(np.argmin(np.linalg.norm(points-ref, axis=1)))
                if dist(points[i], ref) > 1e-6 or i in (0, len(points)-1):
                    break
                knots.append((marks[i], target-ref))
            else:
                knots.append((marks[-1], np.asarray(pipe.goal)-points[-1]))
                knots.sort(key=lambda k: k[0])
                stations = [s for s, _ in knots]
                if np.any(np.diff(stations) <= 1e-6):
                    continue
                offsets = np.asarray([v for _, v in knots])
                controls = points + np.column_stack([np.interp(marks, stations, col) for col in offsets.T])
                controls[0], controls[-1] = pipe.start, pipe.goal
                controls[1] = controls[0] + norm(np.asarray(pipe.start_dir)-pipe.start)*dist(points[0], points[1])
                controls[-2] = controls[-1] - norm(np.asarray(pipe.goal_dir)-pipe.goal)*dist(points[-1], points[-2])
                if any(min(np.linalg.norm(controls-g.point, axis=1)) > 1e-6 for g in pipe.required_hangers):
                    continue
                yield controls.tolist(), {"method": "double_clamp_companion", "companion_pipe_id": other.pipe_id}


def endpoint_hose_candidates(source, engineered, pipe, collision_model=None, *, replan=None):
    """Let an existing terminal turn use a hose by moving its tangent anchor."""
    components = engineered.get("component_segments", [])
    hoses = [part for part in components if part["kind"] == "hose"]
    if len(hoses) != 1 or not hoses[0].get("spline_report", {}).get("is_straight"):
        return
    params = make_engineering_params(pipe, collision_model)
    params.update(replan or {})
    profile = params["constraint_profile"]
    entry = profile["pipe_segments"][0]
    if (params.get("hose_targets") or entry.get("position_s_mm") is not None
            or entry.get("position_ratio") is not None):
        return
    controls = np.asarray(engineered.get("control_path", []), dtype=float)
    if len(controls) < 4:
        return
    protected = [*params["hard_waypoints"], *(w["point"] for w in params.get("ordered_waypoints", [])),
                 *(c[key] for c in clamp_records(params.get("clamp_segments")) for key in ("entry", "exit"))]
    sleeve = float(entry.get("sleeve_length_mm", settings.DEFAULT_ALUMINUM_SLEEVE_LENGTH_MM))
    spec = profile["core_spec"] if profile["core_spec"] == "metal_19_05" else entry["cover_spec"]
    back = _sleeve_back_length_limits(profile, spec)
    reserved = sleeve + (back[1] if back else 0.)
    for reverse, side in ((False, "start"), (True, "goal")):
        end_metal = components[-1 if reverse else 0]
        if end_metal["kind"] != "aluminum":
            continue
        pieces = end_metal["segments"]
        end_line = pieces[-1 if reverse else 0]
        if end_line["type"] != "line" or engineered_segment_length(end_line) >= reserved:
            continue
        points = controls[::-1] if reverse else controls
        tip, anchor, adjacent = points[:3]
        if any(dist(anchor, p) <= 1e-6 for p in protected):
            continue
        axis = norm(anchor-tip)
        angle = math.radians(turn_angle_degrees(tip, anchor, adjacent))
        if not 1e-6 < angle < math.pi-1e-6:
            continue
        # A circular reference turn of radius R uses R*tan(theta/2) of each
        # tangent leg. The final native Connect is independently certified.
        radius = entry["minimum_bend_radius_mm"]
        seed = hoses[0]["length_mm"]
        for reference_radius in sorted({1.25*radius, max(1.25*radius, seed/angle)}):
            reach = reserved + reference_radius*math.tan(angle/2)
            if reach <= dist(tip, anchor) or reach >= dist(tip, adjacent):
                continue
            variant = controls.copy()
            variant[-2 if reverse else 1] = tip + axis*reach
            tangent = {"applied": True, "start": {"curve_point_count": 2}, "goal": {"curve_point_count": 2}}
            guide = {**source, "name": engineered["name"], "path": variant.tolist(),
                     "search": {**source.get("search", {}), "endpoint_tangency": tangent}}
            try:
                result = engineer_route(guide, engineered["route_color"],
                    {**params, "preserve_corridor_controls": True,
                     "endpoint_hose_support": {"side": side, "metal_radius": engineered["bend_radius"]}})
            except RouteEngineeringError:
                continue
            # Only consider this adjustment when the terminal metal bend has
            # actually been absorbed and both original interfaces are intact.
            parts = result["component_segments"]
            last_metal = parts[-1 if reverse else 0]
            if (last_metal["kind"] != "aluminum" or any(s["type"] != "line" for s in last_metal["segments"])
                    or result["hose_layout"].get("position_search", {}).get("termination") != "natural_bend"):
                continue
            result.update(pipe_id=engineered["pipe_id"], guide_path=source["path"],
                          guide_length=engineered["guide_length"],
                          z_total_variation_before=engineered["z_total_variation_before"],
                          endpoint_hose_support={"side": side, "original_anchor_mm": dist(tip, anchor),
                                                 "new_anchor_mm": reach})
            yield result


def engineer_pipe_route(source_route: dict, pipe, color: str, collision_model=None, *, replan=None,
                        recover_sleeves=False, recovery_stage="all", reserved_hose_routes=()) -> dict:
    """Engineer one route with a multi-pipe instance's endpoints and radius."""
    pipe_id = pipe.get("pipe_id") if isinstance(pipe, dict) else getattr(pipe, "pipe_id", "pipe")
    source = dict(source_route)
    source_name = str(source_route.get("name", "route"))
    source["name"] = source_name if source_name.startswith(f"{pipe_id}_") else f"{pipe_id}_{source_name}"
    params = make_engineering_params(pipe, collision_model=collision_model)
    if replan is not None:
        params.update(replan)
    if recover_sleeves:
        rejections = {}
        def candidates():
            if recovery_stage in ("short", "all"):
                for path, change in _clamp_companion_controls(pipe, params.get("clamp_companions", ())):
                    yield path, change, False
                    yield path, change, True
            if recovery_stage != "corridor":
                for path, change in _sleeve_recovery_guides(source, params, collision_model, recovery_stage):
                    bent_first = change["method"] != "straight_span"
                    yield path, change, bent_first
                    if recovery_stage != "short" and change["method"] not in ("original_guide_hose_bend", "intersect_endpoint_tangents"):
                        yield path, change, not bent_first
            if recovery_stage in ("all", "corridor") and collision_model is not None:
                from hose_corridors import iter_hose_corridor_guides
                minimum = params["constraint_profile"]["sleeve_axis_clearance_minimum"]
                def axis_distance(point):
                    return _sleeve_axis_distance(point, collision_model, stop_at_minimum=minimum)[0]
                for path, change in iter_hose_corridor_guides(source, params, reserved_hose_routes, axis_distance):
                    yield path, change, False

        for path, adjustment, bend_search in candidates():
            if params.get("cancelled", lambda: False)():
                raise RuntimeError("已取消全线重新规划")
            candidate = {**source, "path": path}
            corridor = adjustment["method"] == "hose_corridor"
            if corridor or adjustment["method"] in {"intersect_endpoint_tangents", "double_clamp_companion"}:
                # This minimal exact representation already includes the two
                # tangent arms; the lattice's point counts describe its old path.
                candidate["search"] = {**source.get("search", {}), "endpoint_tangency": {
                    "applied": True, "start": {"curve_point_count": 2}, "goal": {"curve_point_count": 2}}}
                candidate_params = {**params, "simplify_tolerance": 0., "min_segment_length": 0.,
                                    "preserve_corridor_controls": corridor}
            else:
                candidate_params = params
            try:
                result = engineer_route(candidate, color, {**candidate_params, "hose_bend_search": bend_search})
            except RouteEngineeringError as exc:
                for rule, count in exc.hose_candidate_rejections.items():
                    rejections[rule] = rejections.get(rule, 0) + count
                continue
            if corridor and reserved_hose_routes:
                from route_clearance import check_pipe_clearance
                if not all(check_pipe_clearance(pipe, result, other, route)["valid"]
                           for other, route in reserved_hose_routes):
                    rejections["inter_pipe_clearance"] = rejections.get("inter_pipe_clearance", 0)+1
                    continue
            result["sleeve_recovery"] = adjustment
            result["guide_path"] = source["path"]
            original_guide = np.asarray(source["path"], dtype=float)
            result["guide_length"] = path_length(original_guide)
            result["z_total_variation_before"] = total_variation(original_guide[:, 2])
            break
        else:
            raise RouteEngineeringError(f"{source['name']} 在两只直铝套及胶管的候选位置中未找到满足全部约束的组合。", rejections)
    else:
        result = engineer_route(source, color, params)
    result["pipe_id"] = str(pipe_id)
    return result


def export_engineering_html(result: dict, output: Path) -> None:
    print("[HTML] loading STEP meshes...")
    x_range = html_x_range(settings)
    meshes = load_step_meshes_for_html(settings, x_range)
    print("[HTML] computing route distance profiles...")
    space = load_json(settings.SPACE_JSON)
    points = []
    for route in result["routes"]:
        points.extend(route["engineered_path"])
        points.extend(route["guide_path"])
        points.extend(route["z_smoothed_guide_path"])
    points.extend(result.get("hanger_points", []))
    payload = {
        "meshes": meshes,
        "routes": result["routes"],
        "hanger_points": result.get("hanger_points", []),
        "hanger_point_distance_range": result.get(
            "hanger_point_distance_range",
            float(getattr(settings, "HANGER_POINT_DISTANCE_RANGE", 100.0)),
        ),
        "x_range": list(x_range),
        "aspect_ratio": html_aspect_ratio(x_range, meshes, points),
        "distance_y_max": float(getattr(settings, "DISTANCE_Y_MAX", 40.0)),
        "distance_profiles": [distance_profile_for_route(space, route, "parts") for route in result["routes"]],
        "see_through_distance_profiles": [
            distance_profile_for_route(space, route, "see_through")
            for route in result["routes"]
        ],
    }
    data_json = json.dumps(payload, ensure_ascii=False)

    html = """
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <title>Engineered Pipe Route</title>
  <script src="https://cdn.plot.ly/plotly-2.35.2.min.js"></script>
  <style>
    html, body {
      margin: 0;
      height: 100%;
      overflow: hidden;
      font-family: Arial, sans-serif;
    }
    #app {
      width: 100vw;
      height: 100vh;
      display: grid;
      grid-template-columns: 25vw 75vw;
      background: #ffffff;
    }
    #sidebar {
      box-sizing: border-box;
      padding: 10px;
      overflow-y: auto;
      display: flex;
      flex-direction: column;
      gap: 10px;
      background: #f8fafc;
      border-right: 1px solid #d0d0d0;
    }
    #viewer {
      min-width: 0;
      height: 100vh;
    }
    #plot {
      width: 100%;
      height: 100%;
    }
    #panel, #routeControls, #distanceBox, #seeThroughBox {
      background: rgba(255,255,255,.94); border: 1px solid #d0d0d0;
      box-shadow: 0 1px 4px rgba(0,0,0,.08);
      box-sizing: border-box;
    }
    #panel {
      padding: 10px 12px;
      font-size: 15px;
      line-height: 1.25;
    }
    #routeControls {
      padding: 8px 10px;
      width: 100%;
      max-height: 32vh;
      overflow: auto;
      font-size: 12px;
    }
    #routeControls .title, #distanceBox .title, #seeThroughBox .title {
      font-weight: 700;
      margin-bottom: 6px;
    }
    .routeBlock {
      border-top: 1px solid #e5e7eb;
      padding: 5px 0;
    }
    .routeBlock:first-of-type { border-top: 0; }
    .routeMain, .subItem {
      display: flex; align-items: center; gap: 6px;
      white-space: nowrap;
    }
    .swatch {
      width: 22px; height: 5px; border-radius: 2px;
      display: inline-block; flex: 0 0 auto;
    }
    details {
      margin-left: 28px;
      color: #374151;
    }
    summary {
      cursor: pointer;
      user-select: none;
      margin-top: 2px;
    }
    .subItems {
      display: grid;
      gap: 2px;
      margin-top: 4px;
    }
    #distanceBox, #seeThroughBox {
      padding: 8px 8px 4px;
      width: 100%;
      height: 250px;
      flex: 0 0 auto;
    }
    #distancePlot, #seeThroughPlot {
      width: 100%;
      height: 210px;
    }
  </style>
</head>
<body>
  <div id="app">
  <aside id="sidebar">
    <div id="panel">
      <strong>Engineered Pipe Route</strong>
    </div>
    <div id="routeControls">
      <div class="title">Routes</div>
      <div id="routeList"></div>
    </div>
    <div id="distanceBox">
      <div class="title">Minimum Distance to Parts</div>
      <div id="distancePlot"></div>
    </div>
    <div id="seeThroughBox">
      <div class="title">Distance to see_through</div>
      <div id="seeThroughPlot"></div>
    </div>
  </aside>
  <main id="viewer">
    <div id="plot"></div>
  </main>
  </div>
  <script>
const DATA = __DATA__;
const traces = [];
const routeTraceMap = DATA.routes.map(() => ({}));

function addRouteTrace(routeIndex, key, trace) {
  trace.showlegend = false;
  trace.meta = { routeIndex, key };
  routeTraceMap[routeIndex][key] = traces.length;
  traces.push(trace);
}

for (const mesh of DATA.meshes) {
  traces.push({
    type: "mesh3d",
    name: mesh.name,
    x: mesh.x, y: mesh.y, z: mesh.z,
    i: mesh.i, j: mesh.j, k: mesh.k,
    color: mesh.boundary === "soft" ? "#60a5fa" : mesh.role === "ground" ? "#9ca3af" : "#9b9b9b",
    opacity: mesh.boundary === "soft" ? 0.14 : 0.20,
    flatshading: true,
    hoverinfo: "name",
    showlegend: false,
  });
}

DATA.routes.forEach((route, routeIndex) => {
  const components = route.component_meshes || [];
  if (components.length) {
    components.forEach((component, componentIndex) => {
      addRouteTrace(routeIndex, componentIndex === 0 ? "pipe" : `component${componentIndex}`, {
        type: "mesh3d",
        name: `${route.name} ${component.kind}`,
        x: component.mesh.x, y: component.mesh.y, z: component.mesh.z,
        i: component.mesh.i, j: component.mesh.j, k: component.mesh.k,
        color: component.color || route.color,
        opacity: route.name.startsWith("01_") ? 0.72 : 0.42,
        flatshading: false,
        hovertemplate: `${route.name}<br>${component.kind}<br>length=${component.length_mm.toFixed(1)} mm<extra></extra>`,
      });
    });
  } else {
    addRouteTrace(routeIndex, "pipe", {
      type: "mesh3d",
      name: `${route.name} pipe`,
      x: route.tube_mesh.x, y: route.tube_mesh.y, z: route.tube_mesh.z,
      i: route.tube_mesh.i, j: route.tube_mesh.j, k: route.tube_mesh.k,
      color: route.color,
      opacity: route.name.startsWith("01_") ? 0.72 : 0.42,
      flatshading: false,
    });
  }

  addRouteTrace(routeIndex, "centerline", {
    type: "scatter3d",
    mode: "lines",
    name: `${route.name} centerline`,
    x: route.engineered_path.map(p => p[0]),
    y: route.engineered_path.map(p => p[1]),
    z: route.engineered_path.map(p => p[2]),
    line: { color: route.color, width: route.name.startsWith("01_") ? 5 : 4 },
  });

  addRouteTrace(routeIndex, "guide", {
    type: "scatter3d",
    mode: "lines",
    name: `${route.name} main2 guide`,
    x: route.guide_path.map(p => p[0]),
    y: route.guide_path.map(p => p[1]),
    z: route.guide_path.map(p => p[2]),
    line: { color: route.color, width: 3, dash: "dash" },
    visible: false,
  });

  addRouteTrace(routeIndex, "zGuide", {
    type: "scatter3d",
    mode: "lines",
    name: `${route.name} Z-smoothed guide`,
    x: route.z_smoothed_guide_path.map(p => p[0]),
    y: route.z_smoothed_guide_path.map(p => p[1]),
    z: route.z_smoothed_guide_path.map(p => p[2]),
    line: { color: route.color, width: 3, dash: "dot" },
    visible: false,
  });

  addRouteTrace(routeIndex, "control", {
    type: "scatter3d",
    mode: "markers",
    name: `${route.name} control points`,
    x: route.control_path.map(p => p[0]),
    y: route.control_path.map(p => p[1]),
    z: route.control_path.map(p => p[2]),
    marker: { color: route.color, size: 3 },
    visible: false,
  });

  const conflictX = [], conflictY = [], conflictZ = [];
  const conflictComponents = new Set();
  for (const conflict of (route.hard_conflicts || [])) {
    const a = conflict.start || [];
    const b = conflict.end || [];
    if (a.length !== 3 || b.length !== 3) continue;
    conflictX.push(a[0], b[0], null);
    conflictY.push(a[1], b[1], null);
    conflictZ.push(a[2], b[2], null);
    for (const component of (conflict.components || [])) conflictComponents.add(component);
  }
  if (conflictX.length) {
    addRouteTrace(routeIndex, "hardConflicts", {
      type: "scatter3d",
      mode: "lines+markers",
      name: `${route.name} HARD CONFLICT: ${Array.from(conflictComponents).join(", ") || "hard boundary"}`,
      x: conflictX, y: conflictY, z: conflictZ,
      line: { color: "#dc2626", width: 12 },
      marker: { color: "#dc2626", size: 5 },
      hovertemplate: `${route.name} hard conflict<br>component=${Array.from(conflictComponents).join(", ") || "hard boundary"}<extra></extra>`,
    });
  }
  const interferenceX = [], interferenceY = [], interferenceZ = [], interferenceText = [];
  const interferencePipes = new Set();
  for (const conflict of (route.inter_pipe_conflicts || [])) {
    const a = conflict.closest_point_a || [];
    const b = conflict.closest_point_b || [];
    if (a.length !== 3 || b.length !== 3) continue;
    interferenceX.push(a[0], b[0], null);
    interferenceY.push(a[1], b[1], null);
    interferenceZ.push(a[2], b[2], null);
    interferenceText.push(conflict.minimum_clearance, conflict.minimum_clearance, null);
    if (conflict.pipe_id_b) interferencePipes.add(conflict.pipe_id_b);
  }
  if (interferenceX.length) {
    addRouteTrace(routeIndex, "interPipeConflicts", {
      type: "scatter3d",
      mode: "lines+markers",
      name: `${route.name} PIPE INTERFERENCE: ${Array.from(interferencePipes).join(", ") || "reserved pipe"}`,
      x: interferenceX, y: interferenceY, z: interferenceZ,
      text: interferenceText,
      line: { color: "#f97316", width: 14 },
      marker: { color: "#f97316", size: 6, symbol: "x" },
      hovertemplate: `${route.name} pipe interference<br>with=${Array.from(interferencePipes).join(", ") || "reserved pipe"}<br>minimum clearance=%{text:.2f} mm<extra></extra>`,
    });
  }
});

if (DATA.hanger_points && DATA.hanger_points.length) {
  traces.push({
    type: "scatter3d",
    mode: "markers",
    name: "hanger points",
    x: DATA.hanger_points.map(p => p[0]),
    y: DATA.hanger_points.map(p => p[1]),
    z: DATA.hanger_points.map(p => p[2]),
    marker: { color: "#9333ea", size: 6, symbol: "circle" },
    hovertemplate: "hanger<br>x=%{x:.1f}<br>y=%{y:.1f}<br>z=%{z:.1f}<extra></extra>",
    showlegend: false,
  });
}

Plotly.newPlot("plot", traces, {
  margin: { l: 0, r: 0, t: 0, b: 0 },
  showlegend: false,
  scene: {
    aspectmode: "manual",
    aspectratio: DATA.aspect_ratio,
    xaxis: { title: "X mm", range: DATA.x_range },
    yaxis: { title: "Y mm" },
    zaxis: { title: "Z mm" },
  },
  legend: {
    orientation: "v",
    x: 0.17,
    xanchor: "left",
    y: 0.995,
    yanchor: "top",
    bgcolor: "rgba(255,255,255,0.72)",
    bordercolor: "rgba(0,0,0,0)",
  },
}, { responsive: true, scrollZoom: true });

const SUBITEMS = [
  ["pipe", "Pipe"],
  ["centerline", "Centerline"],
  ["hardConflicts", "Hard conflicts"],
  ["interPipeConflicts", "Pipe interference"],
  ["guide", "main2 Guide"],
  ["zGuide", "Z-smoothed Guide"],
  ["control", "Control Points"],
];
const defaultSubitemVisible = {
  pipe: true,
  centerline: true,
  hardConflicts: true,
  interPipeConflicts: true,
  guide: false,
  zGuide: false,
  control: false,
};

function routeEnabled(routeIndex) {
  return document.getElementById(`route-main-${routeIndex}`).checked;
}

function subitemEnabled(routeIndex, key) {
  return document.getElementById(`route-sub-${routeIndex}-${key}`).checked;
}

function applyRouteVisibility(routeIndex) {
  const enabled = routeEnabled(routeIndex);
  for (const [key] of SUBITEMS) {
    const traceIndex = routeTraceMap[routeIndex][key];
    Plotly.restyle("plot", { visible: enabled && subitemEnabled(routeIndex, key) }, [traceIndex]);
  }
  for (const [key, traceIndex] of Object.entries(routeTraceMap[routeIndex])) {
    if (key.startsWith("component")) {
      Plotly.restyle("plot", { visible: enabled && subitemEnabled(routeIndex, "pipe") }, [traceIndex]);
    }
  }
  Plotly.restyle("distancePlot", { visible: enabled }, [routeIndex]);
  Plotly.restyle("seeThroughPlot", { visible: enabled }, [routeIndex]);
}

function buildRouteControls() {
  const list = document.getElementById("routeList");
  DATA.routes.forEach((route, routeIndex) => {
    const block = document.createElement("div");
    block.className = "routeBlock";

    const main = document.createElement("label");
    main.className = "routeMain";
    const hanger = route.hanger_distance || {};
    const hangerInfo = hanger.count
      ? `Hanger ${route.hanger_valid ? "OK" : "NG"} ${hanger.satisfied_count}/${hanger.count}, max ${hanger.max_distance.toFixed(1)} mm / ${hanger.range.toFixed(1)} mm`
      : "Hanger: none";
    const hoseLayout = route.hose_layout || {};
    const hoseWarnings = hoseLayout.warnings || [];
    const hoseRadiusWarning = hoseWarnings.find(item => item.rule === "hose_bend_radius");
    const spanWarning = hoseWarnings.find(item => item.rule === "hose_total_span");
    const hoseInfo = hoseLayout.fallback === "all_aluminum"
      ? `Hose fallback: full aluminum (${Number(spanWarning && spanWarning.required_mm || 0).toFixed(1)} / ${Number(spanWarning && spanWarning.available_mm || 0).toFixed(1)} mm)`
      : hoseRadiusWarning
        ? `Hose bend warning: center ${Number(hoseRadiusWarning.position_s_mm).toFixed(1)} mm, actual R${Number(hoseRadiusWarning.minimum_actual_radius_mm || 0).toFixed(1)} / required R${Number(hoseRadiusWarning.minimum_mm).toFixed(1)}`
        : (hoseLayout.enabled ? "Hose layout: R50 OK" : "Hose: none");
    main.innerHTML = `
      <input id="route-main-${routeIndex}" type="checkbox" checked>
      <span class="swatch" style="background:${route.color}"></span>
      <span>${route.name}</span>
    `;
    block.appendChild(main);
    const hangerDiv = document.createElement("div");
    hangerDiv.className = "subItem";
    hangerDiv.textContent = hangerInfo;
    block.appendChild(hangerDiv);
    const hoseDiv = document.createElement("div");
    hoseDiv.className = "subItem";
    hoseDiv.textContent = hoseInfo;
    block.appendChild(hoseDiv);

    const details = document.createElement("details");
    details.innerHTML = `<summary>Subitems</summary><div class="subItems"></div>`;
    const subItems = details.querySelector(".subItems");
    for (const [key, label] of SUBITEMS) {
      const sub = document.createElement("label");
      sub.className = "subItem";
      const checked = defaultSubitemVisible[key] ? "checked" : "";
      sub.innerHTML = `<input id="route-sub-${routeIndex}-${key}" type="checkbox" ${checked}> ${label}`;
      subItems.appendChild(sub);
    }
    block.appendChild(details);
    list.appendChild(block);

    document.getElementById(`route-main-${routeIndex}`).addEventListener("change", () => applyRouteVisibility(routeIndex));
    for (const [key] of SUBITEMS) {
      document.getElementById(`route-sub-${routeIndex}-${key}`).addEventListener("change", () => applyRouteVisibility(routeIndex));
    }
  });
}

function distanceTracesFromProfiles(profiles) {
  return profiles.map(route => ({
    type: "scatter",
    mode: "lines",
    name: route.name,
    x: route.x,
    y: route.clearance,
    line: { color: route.color, width: 2 },
    hovertemplate: "X=%{x:.0f} mm<br>distance=%{y:.1f} mm<extra>" + route.name + "</extra>",
  }));
}

const distanceLayoutBase = {
  margin: { l: 42, r: 8, t: 8, b: 34 },
  showlegend: false,
  xaxis: {
    title: "X mm",
    range: DATA.x_range,
    gridcolor: "#e5e7eb",
    zeroline: false,
  },
  yaxis: {
    title: "mm",
    range: [0, DATA.distance_y_max],
    gridcolor: "#e5e7eb",
    zeroline: false,
  },
  paper_bgcolor: "rgba(255,255,255,0)",
  plot_bgcolor: "rgba(255,255,255,0)",
};

const distanceTraces = distanceTracesFromProfiles(DATA.distance_profiles);
const seeThroughTraces = distanceTracesFromProfiles(DATA.see_through_distance_profiles);

Plotly.newPlot("distancePlot", distanceTraces, distanceLayoutBase, {
  responsive: true,
  displayModeBar: false,
});

Plotly.newPlot("seeThroughPlot", seeThroughTraces, distanceLayoutBase, {
  responsive: true,
  displayModeBar: false,
});

buildRouteControls();
  </script>
</body>
</html>
""".replace("__DATA__", data_json)

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding="utf-8")
    print(f"[HTML] saved: {output}")


def main() -> None:
    t0 = time.time()
    print("=== Main3: line + tangent arc engineering route ===")
    route_result = load_json(settings.BIDIR_RESULT_JSON)
    source_routes = selected_source_routes(route_result)
    planning_space = load_json(settings.SPACE_JSON)
    validation_extra = float(getattr(settings, "ENGINEERING_VALIDATION_EXTRA_CLEARANCE", 2.0))
    if validation_extra < 0.0:
        raise ValueError("ENGINEERING_VALIDATION_EXTRA_CLEARANCE must be non-negative")
    collision_model = DualSectionModel(
        section_polygons(planning_space, "x", extra_clearance=validation_extra),
        section_polygons(planning_space, "y", extra_clearance=validation_extra),
    )
    constraint_profile = active_constraint_profile()
    arc_segment_max_angle = float(getattr(
        settings,
        "ENGINEERING_ARC_SEGMENT_MAX_ANGLE_DEG",
        getattr(settings, "ENGINEERING_MAX_BEND_ANGLE_DEG", 90.0),
    ))
    params = {
        "constraint_profile": constraint_profile,
        "bend_radius": constraint_profile["preferred_bend_radius"],
        "max_bend_angle_deg": arc_segment_max_angle,
        "arc_segment_max_angle_deg": arc_segment_max_angle,
        "physical_max_bend_angle_deg": constraint_profile["bend_angle_maximum"],
        "min_corner_angle_deg": 180.0 - constraint_profile["bend_angle_maximum"],
        "arc_sample_angle_deg": float(getattr(settings, "ENGINEERING_ARC_SAMPLE_ANGLE_DEG", 4.0)),
        "max_turn_count": int(getattr(settings, "ENGINEERING_MAX_TURN_COUNT", 4)),
        "min_bend_radius": constraint_profile["minimum_bend_radius"],
        "bend_radius_step": float(getattr(settings, "ENGINEERING_BEND_RADIUS_STEP", 10.0)),
        "collision_model": collision_model,
        "simplify_tolerance": float(getattr(settings, "ENGINEERING_SIMPLIFY_TOLERANCE", 25.0)),
        "z_tolerance": float(getattr(settings, "ENGINEERING_Z_SIMPLIFY_TOLERANCE", 80.0)),
        "min_segment_length": float(getattr(settings, "ENGINEERING_MIN_SEGMENT_LENGTH", 40.0)),
        "fillet_min_straight_mm": float(
            getattr(settings, "ENGINEERING_FILLET_MIN_STRAIGHT_MM", 5.0)
        ),
        "allow_large_turn_after_deg": float(
            getattr(settings, "ENGINEERING_ALLOW_LARGE_TURN_AFTER_DEG", 90.0)
        ),
        "adaptive_bend_radius_step_mm": float(
            getattr(settings, "ENGINEERING_ADAPTIVE_BEND_RADIUS_STEP_MM", 1.0)
        ),
        "s_bend_min_turn_deg": float(getattr(settings, "ENGINEERING_S_BEND_MIN_TURN_DEG", 110.0)),
        "s_bend_max_span": float(getattr(settings, "ENGINEERING_S_BEND_MAX_SPAN", 420.0)),
        "s_bend_min_detour": float(getattr(settings, "ENGINEERING_S_BEND_MIN_DETOUR", 60.0)),
        "wiggle_smooth_route_names": set(getattr(settings, "ENGINEERING_WIGGLE_SMOOTH_ROUTE_NAMES", [])),
        "wiggle_min_turn_deg": float(getattr(settings, "ENGINEERING_WIGGLE_MIN_TURN_DEG", 55.0)),
        "wiggle_max_span": float(getattr(settings, "ENGINEERING_WIGGLE_MAX_SPAN", 430.0)),
        "wiggle_min_detour": float(getattr(settings, "ENGINEERING_WIGGLE_MIN_DETOUR", 45.0)),
        "pipe_radius": constraint_profile["envelope_radius"],
        "tube_segments": int(getattr(settings, "ENGINEERING_TUBE_SEGMENTS", 16)),
        "hanger_points": settings_hanger_points(settings),
        "hanger_distance_range": float(getattr(settings, "HANGER_POINT_DISTANCE_RANGE", 100.0)),
    }

    engineered_routes = []
    failed_routes = []
    for idx, source_route in enumerate(source_routes):
        color = ROUTE_COLORS[idx % len(ROUTE_COLORS)]
        try:
            engineered_routes.append(engineer_route(source_route, color, params))
        except RuntimeError as exc:
            failed_routes.append({
                "name": source_route.get("name", f"route_{idx + 1}"),
                "reason": str(exc),
            })
            print(f"[SKIP] {source_route.get('name', f'route_{idx + 1}')}: {exc}")
    if not engineered_routes:
        raise RuntimeError("no engineered route satisfies the current hard constraints")

    result = {
        "method": "line_arc_tangent_engineering_route",
        "source_route_json": str(settings.BIDIR_RESULT_JSON),
        "source_route_name": getattr(settings, "ENGINEERING_SOURCE_ROUTE_NAME", None),
        "route_count": len(engineered_routes),
        "failed_route_count": len(failed_routes),
        "failed_routes": failed_routes,
        "bend_radius": params["bend_radius"],
        "max_bend_angle_deg": params["max_bend_angle_deg"],
        "required_min_corner_angle_deg": params["min_corner_angle_deg"],
        "arc_sample_angle_deg": params["arc_sample_angle_deg"],
        "simplify_tolerance": params["simplify_tolerance"],
        "z_simplify_tolerance": params["z_tolerance"],
        "hanger_point_distance_range": params["hanger_distance_range"],
        "hanger_points": params["hanger_points"].tolist(),
        "active_pipe_spec": constraint_profile["active_spec"],
        "pipe_spec_ids": constraint_profile["spec_ids"],
        "route_max_envelope_radius": float(getattr(settings, "ROUTE_MAX_ENVELOPE_RADIUS", constraint_profile["envelope_radius"])),
        "routes": engineered_routes,
    }

    print("[SAVE] engineered route json...")
    save_json(result, settings.ENGINEERING_RESULT_JSON)
    export_engineering_html(result, settings.ENGINEERING_HTML)

    elapsed = time.time() - t0
    print("=== Done ===")
    print(f"ENGINEERING_RESULT_JSON: {settings.ENGINEERING_RESULT_JSON}")
    print(f"ENGINEERING_HTML: {settings.ENGINEERING_HTML}")
    print(f"engineered route count: {len(engineered_routes)}")
    for route in engineered_routes:
        hanger = route.get("hanger_distance", {})
        hanger_text = ""
        if hanger.get("count", 0):
            hanger_text = (
                f", hanger={hanger.get('satisfied_count', 0)}/{hanger.get('count', 0)} "
                f"max={hanger.get('max_distance', float('nan')):.1f}mm"
            )
        print(
            f"{route['name']}: guide={len(route['guide_path'])}, "
            f"z trend={route['z_simplify_points']}, control={len(route['control_path'])}, "
            f"s_removed={route['s_bend_removed_points']}, "
            f"wiggle_removed={route['wiggle_removed_points']}, "
            f"samples={len(route['engineered_path'])}, arcs={route['arc_count']}, "
            f"main_turns={route['main_turn_count']}/{route['max_turn_count']} "
            f"(total={route['turn_count']}), "
            f"z variation={route['z_total_variation_before']:.1f}->{route['z_total_variation_after']:.1f}"
            f"{hanger_text}"
        )
    print(f"elapsed={elapsed:.1f}s")


if __name__ == "__main__":
    main()
