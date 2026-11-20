"""Local search for a CATIA Connect and the two metal ends supporting its sleeves."""

from __future__ import annotations

import math
import numpy as np

import hose_spline as hs
import settings
from pipe_ui.geometry import RouteCurve, unit


def hose_target_report(segment, targets):
    rows = []
    previous = -1.0
    for item in targets:
        role, point = item["role"], item["point"]
        if role == "body":
            error, parameter = hs.project_point(segment, point)
        elif role == "center":
            parameter = hs.parameter_at_length(segment, hs.arc_length(segment) / 2.0)
            error = float(np.linalg.norm(hs.evaluate(segment, parameter) - point))
        elif role in ("start", "end"):
            parameter = float(role == "end")
            error = math.dist(segment[role], point)
        else:
            raise ValueError("胶管目标须属于管身、起端或末端")
        rows.append(
            {
                **item,
                "parameter": parameter,
                "error_mm": error,
                "valid": error <= 0.1 and parameter > previous + 1e-8,
            }
        )
        previous = parameter
    return {
        "valid": all(r["valid"] for r in rows),
        "points": rows,
        "max_error_mm": max((r["error_mm"] for r in rows), default=0.0),
    }


def _line(a, b):
    return {"type": "line", "start": a.tolist(), "end": b.tolist()}


def _metal_join(a, ta, b, tb, radius, back, profile, *, forward_only=False):
    """Fillet a local guide at one tooling radius, keeping boundary tangents and sleeve backs."""
    from main3 import fillet_corner, UniformBendRadiusError, turn_angle_degrees

    delta = b - a
    distance = np.linalg.norm(delta)
    if distance <= 1e-6:
        return None
    if forward_only and min(np.dot(ta, delta), np.dot(tb, delta)) < -1e-7:
        return None
    if np.dot(ta, tb) > 1.0 - 1e-10 and np.linalg.norm(np.cross(delta, ta)) < 1e-7:
        return [_line(a, b)] if np.dot(delta, ta) >= back else None
    amin, amax = profile["bend_angle_minimum"], profile["bend_angle_maximum"]
    spacing = profile["straight_minimum"] or 5.0
    # Intersecting axes need only one bend. Skew axes use a straight
    # intermediate leg and two bends. Reserve metal behind each sleeve.
    cross = np.cross(ta, tb)
    square = np.dot(cross, cross)
    guides = []
    if square > 1e-12 and abs(np.dot(delta, cross)) < 1e-6 * math.sqrt(square):
        arm = np.dot(np.cross(delta, tb), cross) / square
        corner = a + arm * ta
        if arm > 0 and np.dot(b - corner, tb) > back:
            guides.append([a, corner, b])
    for out in (back + radius, back + 2 * radius):
        for arm in (radius + spacing, distance * 0.32, distance * 0.55):
            k1, k2 = a + arm * ta, b - out * tb
            points = [a, k1, k2, b]
            # A large direction change can be made as two genuine bends
            # separated by straight metal, each respecting the full bend cap.
            for index in (2, 1):
                k = points[index]
                prev, nxt = points[index - 1], points[index + 1]
                if turn_angle_degrees(prev, k, nxt) > amax + 1e-6:
                    angle = math.radians(turn_angle_degrees(prev, k, nxt))
                    cut = (spacing + 2 * radius * math.tan(angle / 4)) / (2 * max(0.05, math.cos(angle / 2)))
                    if cut < min(np.linalg.norm(k - prev), np.linalg.norm(nxt - k)):
                        points[index : index + 1] = [k + cut * unit(prev - k), k + cut * unit(nxt - k)]
            guides.append(points)
    for points in guides:
        # A fillet follows the minor arc between successive guide directions.
        # If both directions progress along the chord, so does the entire fillet.
        if forward_only and any(np.dot(q - p, delta) < -1e-7 for p, q in zip(points, points[1:])):
            continue
        pieces, current = [], a
        for i in range(1, len(points) - 1):
            prev, k, nxt = points[i - 1 : i + 2]
            if min(np.linalg.norm(k - prev), np.linalg.norm(nxt - k)) < 1e-6:
                break
            angle = turn_angle_degrees(prev, k, nxt)
            if not amin - 1e-7 <= angle <= amax + 1e-7:
                break
            try:
                bend = fillet_corner(prev, k, nxt, radius, 89.0, 5.0, 0.0)
            except UniformBendRadiusError:
                break
            if not bend:
                break
            before, after = bend["tangent_in"], bend["tangent_out"]
            if np.dot(before - current, unit(k - prev)) < (spacing if pieces else 0.01):
                break
            pieces.extend([_line(current, before), *bend["arc_segments"]])
            current = after
        else:
            if np.dot(b - current, tb) >= back - 1e-7:
                return [*pieces, _line(current, b)]
    return None


def _reverse(pieces):
    return [{**s, "start": s["end"], "end": s["start"]} for s in reversed(pieces)]


def _edit_metal_joins(source, component, limit, tip, axis, radius, back, profile, side):
    """Reconnect each moved sleeve to the adjacent metal inside its own protected bounds."""
    from pipe_ui.editing import project_exact

    metal = RouteCurve(component["segments"])
    station = component["start_s"] + project_exact(metal, tip)[1]
    boundary = component["end_s"] if side < 0 else component["start_s"]
    low, high = sorted((limit, boundary))
    station = float(np.clip(station, low, high))
    # Start near the moved tip. Widen across a tooling bend or to a previous
    # segment boundary before replacing the whole unprotected piece of metal.
    anchors = {float(np.clip(station + side * (back + scale * radius), low, high)) for scale in (3, 7)}
    anchors.update(s for s in source.marks if low <= s <= high and (s - station) * side >= 0)
    anchors.add(limit)
    for s in sorted(anchors, reverse=side < 0):
        point, tangent = source.at(s)
        pieces = _metal_join(point, -side * tangent, tip, -side * axis, radius, back, profile, forward_only=True)
        if pieces:
            yield s, pieces


def _align_shape(a, b, t, u, k, targets):
    """Fit a planar similarity transform through ordered targets, including both interfaces."""
    if len(targets) < 2:
        return a, b, t, u, k
    chord = unit(b - a)
    normal = unit(np.cross(chord, t)) if np.linalg.norm(np.cross(chord, t)) > 1e-7 else None
    if normal is None:
        return a, b, t, u, k
    lateral = np.cross(normal, chord)
    basis = np.array([chord, lateral])
    points = np.asarray([r["point"] for r in targets])
    if np.ptp(points @ normal) > 0.2:
        return a, b, t, u, k
    initial = hs.catia_quintic(a, b, t, u, (k, k))
    shape = initial
    for _ in range(20):
        parameters = []
        for item in targets:
            role = item["role"]
            if role == "body":
                parameters.append(hs.project_point(shape, item["point"])[1])
            else:
                parameters.append({"center": 0.5, "start": 0.0, "end": 1.0}[role])
        local = np.array([hs.evaluate(initial, p) - a for p in parameters]) @ basis.T
        x = local - local.mean(axis=0)
        y = (points - points.mean(axis=0)) @ basis.T
        scale = np.sum(x * x)
        if scale < 1e-8:
            break
        cosine = np.sum(x * y) / scale
        sine = np.sum(x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]) / scale
        matrix = np.array([[cosine, sine], [-sine, cosine]])

        def vector(v):
            return (v @ basis.T) @ matrix @ basis

        first = points.mean(axis=0) - (local.mean(axis=0) @ matrix @ basis)
        last = first + vector(b - a)
        if np.linalg.norm(last - first) < 1e-6:
            break
        new_t, new_u = unit(vector(t)), unit(vector(u))
        shape = hs.catia_quintic(first, last, new_t, new_u, (k, k))
        if hose_target_report(shape, targets)["valid"]:
            return first, last, new_t, new_u, k
    return a, b, t, u, k


def _fixed_shapes(p, q, t, u, current, targets):
    """Project ordered target points and solve the two linear tension coefficients."""
    yield p, q, t, u, current
    if max(np.linalg.norm(np.cross(q - p, t)), np.linalg.norm(np.cross(q - p, u))) < 1e-7:
        return
    if targets:
        zero = hs.catia_quintic(p, q, t, u, (0.0, 0.0))
        basis = [hs.catia_quintic(p, q, t, u, k) for k in ((1.0, 0.0), (0.0, 1.0))]
        body = [r["point"] for r in targets if r["role"] in ("body", "center")]
        for initial in (current, (1.7, 1.7)):
            tensions = initial
            for _ in range(16):
                if not body:
                    break
                trial = hs.catia_quintic(p, q, t, u, tensions)
                parameters = [hs.project_point(trial, r)[1] for r in body]
                base = np.array([hs.evaluate(zero, s) for s in parameters])
                cols = [np.array([hs.evaluate(b, s) for s in parameters]) - base for b in basis]
                a, b = (c.ravel() for c in cols)
                rhs = (body - base).ravel()
                aa, bb, ab = a @ a, b @ b, a @ b
                # Small Tikhonov term also handles parallel tangent directions.
                reg = 1e-8 * max(1.0, aa, bb)
                aa += reg
                bb += reg
                ra, rb = a @ rhs + reg * tensions[0], b @ rhs + reg * tensions[1]
                det = aa * bb - ab * ab
                next_tensions = np.clip([(ra * bb - rb * ab) / det, (rb * aa - ra * ab) / det], 0.05, 4.0)
                if np.linalg.norm(next_tensions - tensions) < 1e-6:
                    break
                tensions = next_tensions
            yield p, q, t, u, tensions
    for k in (1.35, 1.65, 1.9, 2.2):
        yield p, q, t, u, (k, k)


def _candidate(route, components, index, segment, report, stage, metal=None):
    from main3 import sample_engineered_segments
    from v3_geometry import bend_counts

    components = [dict(c) for c in components]
    if metal is not None:
        for j, pieces in zip((index - 2, index - 1, index + 1, index + 2), metal):
            components[j]["segments"] = pieces
    components[index].update(segments=[segment], spline_report=report)
    segments, station = [], 0.0
    for item in components:
        parts = item["segments"]
        length = RouteCurve(parts).length
        item.update(start_s=station, end_s=station + length, length_mm=length)
        item.pop("mesh", None)
        item["path"] = sample_engineered_segments(parts).tolist()
        segments.extend(parts)
        station += length
    hose = components[index]
    center = (hose["start_s"] + hose["end_s"]) / 2
    for item in components[index - 1 : index + 2]:
        item.update(position_s_mm=center, position_ratio=center / station)
    layout = {
        **route.get("hose_layout", {}),
        "components": components,
        "engineered_segments": segments,
        "path_length_mm": station,
        "position_s_mm": center,
        "position_ratio": center / station,
        "hose_start_s_mm": hose["start_s"],
        "hose_end_s_mm": hose["end_s"],
    }
    sampled = sample_engineered_segments(segments).tolist()
    return {
        **route,
        "segments": segments,
        "component_segments": components,
        "hose_layout": layout,
        "engineered_length": station,
        "engineered_path": sampled,
        "collision_path": sampled,
        "hose_replan_stage": stage,
        **bend_counts(components),
    }


def _matches_station(route, components, index, new_length, left_change=0.0, right_change=0.0):
    request = route.get("fixed_hose_station", {})
    before = components[index]
    diff = new_length - before["length_mm"]
    total = components[-1]["end_s"] + left_change + right_change + diff
    center = before["start_s"] + left_change + new_length / 2.0
    desired = request.get("position_s_mm", request.get("position_ratio", center / total) * total)
    return abs(center - desired) <= 1e-5


def iter_hose_candidates(
    route,
    *,
    targets=(),
    layout=None,
    minimum_length=100.0,
    tolerance=1.0,
    cancelled=None,
    hose_index=None,
    axis_allowed=None,
    local_edit=False,
):
    """Yield exact component geometry. The caller checks environment, fixtures and other pipes."""
    from main3 import active_constraint_profile, _sleeve_back_length_limits
    from pipe_ui.editing import hose_handle_target, project_exact

    components = route.get("component_segments") or route["hose_layout"]["components"]
    i = (
        next((j for j, c in enumerate(components) if c["kind"] == "hose"), None)
        if hose_index is None
        else hose_index
    )
    if i is None or i == 0 or i + 1 >= len(components):
        return
    hose = components[i]
    old = hose["segments"][0]
    p, q = np.array(old["start"]), np.array(old["end"])
    left, right = components[i - 1], components[i + 1]
    old_t = unit(p - np.asarray(left["segments"][0]["start"]))
    old_u = unit(np.asarray(right["segments"][0]["end"]) - q)
    source = RouteCurve(route["segments"])
    targets = list(targets)
    if layout:
        row = hose_handle_target(source, layout)
        item = {"role": row["hose_role"], "point": row["point"]}
        if not any(
            r["role"] == item["role"] and math.dist(r["point"], item["point"]) < 1e-6 for r in targets
        ):
            targets.append(item)
            targets.sort(key=lambda r: project_exact(source, r["point"])[1])
    origin = old.get("reference_segments") or [old]
    od = hose["outer_diameter"]
    minimum_length = max(minimum_length, hose.get("minimum_length_mm", 100.0))
    preferred = route.get("engineering_parameters", {}).get("hose_slack_preferred", False)

    def check_cancel():
        if cancelled and cancelled():
            raise ValueError("已取消胶管重规划，原路线和草稿保留")

    def certify(a, b, t, u, k):
        check_cancel()
        draft = hs.catia_quintic(a, b, t, u, k)
        if targets and not hose_target_report(draft, targets)["valid"]:
            return None
        try:
            segment, report = hs.build_native_hose(
                a,
                b,
                t,
                u,
                k,
                od,
                minimum_length=minimum_length,
                reference_segments=origin,
                tolerance=tolerance,
            )
        except ValueError:
            return None
        report["assembly_plane_error_mm"] = report["plane_max_error_mm"]
        return segment, report

    for shape in _fixed_shapes(p, q, old_t, old_u, old.get("catia_tensions", (1.0, 1.0)), targets):
        cert = certify(*shape)
        if cert and _matches_station(route, components, i, cert[1]["length_mm"]):
            yield _candidate(route, components, i, *cert, "fixed_axes")
    if i < 2 or i + 2 >= len(components) or any(components[j]["kind"] != "aluminum" for j in (i - 2, i + 2)):
        return
    before, after = components[i - 2], components[i + 2]
    core = route.get("core_spec") or left["core_spec"]
    profile = active_constraint_profile(core, pipe_segments=[], overrides=route.get("engineering_parameters"))
    radius = float(route.get("bend_radius") or profile["preferred_bend_radius"])
    spec = core if core == "metal_19_05" else hose["spec_id"]
    back = _sleeve_back_length_limits(profile, spec)[1]
    start_s, end_s = hose["start_s"], hose["end_s"]
    new_center = layout["center"] if layout else (start_s + end_s) / 2.0
    new_length = layout["length"] if layout else end_s - start_s
    old_center = (p + q) / 2.0
    center = source.at(new_center)[0] if layout else old_center
    axis = (
        unit(source.at(new_center + new_length / 2.0)[0] - source.at(new_center - new_length / 2.0)[0])
        if layout
        else unit(q - p)
    )
    fixed = list(route.get("local_fixed_stations", ()))
    if route.get("clamp_segments"):
        from clamp_geometry import clamp_segment_report
        spans = clamp_segment_report(route["segments"], route["clamp_segments"], components)
        if not spans["valid"]:
            return
        fixed.extend(span[key] for span in spans["segments"] for key in ("entry_s", "exit_s"))
    for point in route.get("hard_waypoints", ()):
        _, s = project_exact(source, point)
        fixed.extend([s - 15.0, s, s + 15.0])
    fixed += [
        project_exact(source, r["point"])[1]
        for r in route.get("ordered_waypoints", ())
        if not r.get("hose_role")
    ]
    # Edits are bounded by the closest protected stations and neighbouring material.
    low, high = before["start_s"], after["end_s"]
    if any(left["start_s"] + 1e-6 < s < right["end_s"] - 1e-6 for s in fixed):
        return
    low = max([low] + [s for s in fixed if s <= left["start_s"]])
    high = min([high] + [s for s in fixed if s >= right["end_s"]])
    if new_center <= low or new_center >= high:
        return
    end_targets = {r["role"]: np.asarray(r["point"]) for r in targets if r["role"] in ("start", "end")}
    if len(end_targets) == 2:
        axis = unit(end_targets["end"] - end_targets["start"])
        center = (end_targets["end"] + end_targets["start"]) / 2
    body = [r for r in targets if r["role"] in ("body", "center")]
    tangential = np.eye(3)[int(np.argmin(np.abs(axis)))]
    transverse = unit(tangential - (tangential @ axis) * axis)
    directions = []
    for other in [
        *(np.asarray(r["point"]) - center for r in body),
        old_t,
        old_u,
        transverse,
        np.cross(axis, transverse),
    ]:
        perp = other - (other @ axis) * axis
        if np.linalg.norm(perp) > 1e-6:
            perp = unit(perp)
            if all(abs(perp @ each) < 0.9999 for each in directions):
                directions.append(perp)
    # Symmetric Connect arches approach circular curvature with these angle/tension pairs.
    # Similarity scaling preserves curvature ratios and all tangency conditions.
    angle_tension = ((70.0, 1.65), (65.0, 1.5), (55.0, 1.4), (35.0, 1.2), (15.0, 1.05), (0.0, 1.0))
    if not preferred:
        angle_tension = tuple(reversed(angle_tension))
    axes_seen = set()
    axis_cache = {}

    def sleeve_clear(a, b):
        if axis_allowed is None:
            return True
        for s in np.linspace(0.0, 1.0, max(2, math.ceil(np.linalg.norm(b - a) / 5.0) + 1)):
            point = a + s * (b - a)
            key = tuple(point)
            if key not in axis_cache:
                axis_cache[key] = axis_allowed(point)
            if not axis_cache[key]:
                return False
        return True

    def connections(a, b, t, u):
        if local_edit:
            right_options = None
            for ls, incoming in _edit_metal_joins(source, before, low, a, t, radius, back, profile, -1):
                if right_options is None:
                    right_options = list(_edit_metal_joins(source, after, high, b, u, radius, back, profile, 1))
                for rs, outgoing in right_options:
                    check_cancel()
                    yield ls, rs, incoming, outgoing
            return
        for room in (back + 3 * radius, back + 7 * radius, float("inf")):
            ls = max(low, min(left["start_s"], new_center - new_length / 2.0 - left["length_mm"]) - room)
            rs = min(high, max(right["end_s"], new_center + new_length / 2.0 + right["length_mm"]) + room)
            anchor, start_axis = source.at(ls)
            finish, end_axis = source.at(rs)
            incoming = _metal_join(anchor, start_axis, a, t, radius, back, profile)
            if incoming:
                outgoing = _metal_join(finish, -end_axis, b, -u, radius, back, profile)
                if outgoing:
                    yield ls, rs, incoming, outgoing
            if ls <= low and rs >= high:
                break

    shapes = []
    for angle, k in angle_tension:
        phi = math.radians(angle)
        canonical = hs.catia_quintic(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [math.cos(phi), math.sin(phi), 0.0],
            [math.cos(phi), -math.sin(phi), 0.0],
            (k, k),
        )
        scale = hs.arc_length(canonical)
        shapes.append((angle, k, canonical, scale))
    if local_edit and preferred and len(end_targets) == 2:
        span = np.linalg.norm(end_targets["end"] - end_targets["start"])
        # Try the gentlest arch reaching the requested allowance on this exact
        # chord. When the chord is too short, try the achievable slack in order.
        def slack_rank(shape):
            slack = span * (shape[3] - 1.0)
            return (0, slack) if slack >= settings.HOSE_SLACK_RECOMMENDED_MM else (1, -slack)
        shapes.sort(key=slack_rank)
    for angle, k, canonical, scale in shapes:
        phi = math.radians(angle)
        chord = max(np.linalg.norm(q - p), new_length / scale, (minimum_length + 0.01) / scale)
        if angle:
            # Radius and length scale linearly with chord. Choose enough room for this OD.
            curvature = hs.curvature_report(canonical, 0.001)
            r = curvature["minimum_actual_radius_mm"]
            chord = max(chord, 3.04 * od / r)
            if preferred and angle >= 55:
                chord = max(chord, (settings.HOSE_SLACK_RECOMMENDED_MM + 0.02) / (scale - 1.0))
        if len(end_targets) == 2:
            chord = np.linalg.norm(end_targets["end"] - end_targets["start"])
        for direction in directions:
            for normal in (direction, -direction):
                check_cancel()
                t, u = (
                    math.cos(phi) * axis + math.sin(phi) * normal,
                    math.cos(phi) * axis - math.sin(phi) * normal,
                )
                midpoint = hs.evaluate(canonical, 0.5)
                back_span = max(left["length_mm"], right["length_mm"]) + back + radius * math.tan(phi / 2.0)
                shifts = [np.zeros(3), normal * back_span * math.sin(phi)]
                if body:
                    # Align the exact central point to the first mandatory body target.
                    shifts.insert(0, np.array(body[0]["point"]) - center - normal * (chord * midpoint[1]))
                for shift in shifts:
                    a = center + shift - chord / 2 * axis
                    b = a + chord * axis
                    if "start" in end_targets:
                        a = end_targets["start"]
                        b = a + chord * axis
                    if "end" in end_targets:
                        b = end_targets["end"]
                        a = b - chord * axis
                    a, b, trial_t, trial_u, _ = _align_shape(a, b, t, u, k, targets)
                    key = tuple(np.round(np.r_[a, b, trial_t, trial_u, k], 7))
                    if key in axes_seen:
                        continue
                    axes_seen.add(key)
                    if (
                        targets
                        and not hose_target_report(hs.catia_quintic(a, b, trial_t, trial_u, (k, k)), targets)[
                            "valid"
                        ]
                    ):
                        continue
                    left_tip = a - left["length_mm"] * trial_t
                    right_tip = b + right["length_mm"] * trial_u
                    if not sleeve_clear(left_tip, a) or not sleeve_clear(b, right_tip):
                        continue
                    cert = None
                    for ls, rs, incoming, outgoing in connections(left_tip, right_tip, trial_t, trial_u):
                        if not _matches_station(
                            route,
                            components,
                            i,
                            np.linalg.norm(b - a) * scale,
                            RouteCurve(incoming).length - (left["start_s"] - ls),
                            RouteCurve(outgoing).length - (rs - right["end_s"]),
                        ):
                            continue
                        if cert is None:
                            cert = certify(a, b, trial_t, trial_u, (k, k))
                        if not cert:
                            break
                        metal = [
                            source.clip(before["start_s"], ls) + incoming,
                            [_line(left_tip, a)],
                            [_line(b, right_tip)],
                            _reverse(outgoing) + source.clip(rs, after["end_s"]),
                        ]
                        yield _candidate(route, components, i, *cert, "local_metal", metal=metal)
