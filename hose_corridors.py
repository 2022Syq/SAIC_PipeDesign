"""Search assembly space around guides and previously verified hose stations."""
from __future__ import annotations

import itertools
import math

import numpy as np
import settings


def _unit(vector):
    size = np.linalg.norm(vector)
    return vector / size if size > 1e-9 else np.zeros(3)


def _seeds(path, reserved):
    # The straight axes of an accepted assembly locate nearby operating space.
    # Search outside the existing pipe; its complete envelope remains reserved.
    for _, route in reversed(reserved):
        components = route.get("component_segments", [])
        for i in range(1, len(components)-1):
            before, hose, after = components[i-1:i+2]
            if (before["kind"], hose["kind"], after["kind"]) != ("sleeve", "hose", "sleeve"):
                continue
            start = np.asarray(before["segments"][0]["start"], dtype=float)
            end = np.asarray(after["segments"][-1]["end"], dtype=float)
            yield (start+end)/2, _unit(end-start)
    for a, b in zip(path, path[1:]):
        yield (a+b)/2, _unit(b-a)


def _directions(axis, guide_direction):
    # Sweep both transverse slopes in the section lattice, including mixed
    # slopes. No world-space target or particular pipe is built into the grid.
    primary = np.eye(3)[np.argmax(np.abs(axis))]
    transverse = [u for u in np.eye(3) if not np.array_equal(u, primary)]
    directions = [axis, guide_direction, primary]
    for i, j in itertools.product((-1, 0, 1), repeat=2):
        if i or j:
            directions.append(_unit(primary + .4*(i*transverse[0]+j*transverse[1])))
    seen = set()
    for unit in directions:
        for vector in (unit, -unit):
            key = tuple(np.round(vector, 7))
            if key not in seen and np.linalg.norm(vector) > .9:
                yield vector
                seen.add(key)


def _connectors(start, goal, ta, tb, center, axis, hose, sleeve, back, minimum_radius,
                max_turn, up, cancelled):
    from main3 import turn_angle_degrees

    assembly = hose + 2*sleeve
    land = sleeve+minimum_radius
    # Successively extend the straight metal outside the backs, leaving room
    # for the entry/exit doglegs and ordinary metal fillets.
    for excess in (2*sleeve+2*minimum_radius+5., sleeve+minimum_radius, 0.):
        half = (assembly+2*back+excess)/2
        left, right = center-half*axis, center+half*axis
        dogleg = (hose+2*sleeve)/4
        for sign, lateral in itertools.product((1., -1.), (dogleg, dogleg+land)):
            if cancelled():
                raise RuntimeError("已取消全线重新规划")
            offset = up*sign*lateral
            near_left, near_right = left-dogleg*axis+offset, right+dogleg*axis+offset
            for arm in (land, 1.5*land, 2*land):
                points = [start, start+arm*ta, near_left, left, right, near_right, goal-arm*tb, goal]
                control = [points[0]]
                for prev, cur, nxt in zip(points, points[1:], points[2:]):
                    if turn_angle_degrees(prev, cur, nxt) > max_turn-5:
                        setback = min(land, .4*np.linalg.norm(cur-prev), .4*np.linalg.norm(nxt-cur))
                        control.extend((cur+setback*_unit(prev-cur), cur+setback*_unit(nxt-cur)))
                    else:
                        control.append(cur)
                yield [*control, goal]


def iter_hose_corridor_guides(source, params, reserved_routes, axis_distance):
    """Yield obstacle-screened assembly corridors, in each open waypoint leg."""
    from main2 import joint_segment_allowed
    from main3 import _sleeve_back_length_limits

    profile = params["constraint_profile"]
    path = np.asarray(source["path"], dtype=float)
    entries = profile.get("pipe_segments", [])
    if not entries or len(path) < 2:
        return
    minimum = float(profile["sleeve_axis_clearance_minimum"])
    cancelled = params.get("cancelled", lambda: False)
    cache = {}

    def clear_axis(point):
        key = tuple(point.round(7))
        if key not in cache:
            cache[key] = axis_distance(point) >= minimum
        return cache[key]

    clamps = params.get("clamp_segments", ())
    fixed = [*params.get("hard_waypoints", []), *[q["point"] for q in params.get("ordered_waypoints", [])],
             *(c[key] for c in clamps for key in ("entry", "exit"))]
    boundaries = sorted({0, len(path)-1, *(i for i, point in enumerate(path)
                         if any(np.linalg.norm(point-q) < 1e-6 for q in fixed))})
    step = max(5., minimum/4.)
    offsets = [step*np.array(q) for q in itertools.product(range(-3, 4), range(-3, 4), range(-2, 3))]
    for start_i, end_i in zip(boundaries, boundaries[1:]):
        leg = path[start_i:end_i+1]
        if any(np.linalg.norm(leg[0]-c["entry"]) <= 1e-7 and np.linalg.norm(leg[-1]-c["exit"]) <= 1e-7
               for c in clamps):
            continue
        ta, tb = _unit(leg[1]-leg[0]), _unit(leg[-1]-leg[-2])
        if start_i == 0 and "start_dir" in params:
            ta = _unit(np.asarray(params["start_dir"])-leg[0])
        if end_i == len(path)-1 and "goal_dir" in params:
            tb = _unit(np.asarray(params["goal_dir"])-leg[-1])
        for entry in entries:
            hose = float(entry.get("hose_length_mm", entry.get("min_length_mm", settings.DEFAULT_HOSE_LENGTH_MM)))
            sleeve = float(entry.get("sleeve_length_mm", settings.DEFAULT_ALUMINUM_SLEEVE_LENGTH_MM))
            spec = profile["core_spec"] if profile["core_spec"] == "metal_19_05" else entry["cover_spec"]
            limits = _sleeve_back_length_limits(profile, spec)
            back = float(limits[1]) if limits else 0.
            positive = np.linspace(hose/2, hose/2+sleeve, math.ceil(sleeve/5.)+1)
            # Test outer/inner limits on each sleeve before intermediate stations.
            stations = np.unique(np.r_[positive[[0, -1]], -positive[[0, -1]]]).tolist()
            stations.extend(np.r_[positive[1:-1], -positive[1:-1]].tolist())
            for seed, seed_axis in _seeds(leg, reserved_routes):
                corridors = []
                start_anchor, end_anchor = (leg[1], leg[-2]) if len(leg) > 2 else (leg[0], leg[-1])
                for axis in _directions(seed_axis, _unit(leg[-1]-leg[0])):
                    for offset in offsets:
                        if cancelled():
                            raise RuntimeError("已取消全线重新规划")
                        center = seed+offset
                        if not all(clear_axis(center+d*axis) for d in stations):
                            continue
                        half = hose/2+sleeve+back+5.
                        left, right = center-half*axis, center+half*axis
                        score = np.linalg.norm(start_anchor-left)+np.linalg.norm(end_anchor-right)
                        corridors.append((score, center, axis))
                # Spread full engineering trials across several clear locations
                # before spending more time on one local connector family.
                shortlist = sorted(corridors, key=lambda row: row[0])[:24]
                per_corridor = []
                for _, center, axis in shortlist:
                    up = np.eye(3)[2] if abs(axis[2]) < .85 else np.eye(3)[1]
                    local_up = _unit(np.cross(axis, ta))
                    planes = [up]
                    if np.linalg.norm(local_up) > .9 and abs(np.dot(local_up, up)) < .99:
                        planes.append(local_up)
                    alternatives = [_connectors(leg[0], leg[-1], ta, tb, center, axis, hose, sleeve, back,
                                                profile["minimum_bend_radius"], profile["bend_angle_maximum"],
                                                upward, cancelled) for upward in planes]
                    controls = itertools.chain.from_iterable(zip(*alternatives))
                    per_corridor.append((center, axis, controls))
                emitted = 0
                for _ in range(12):
                    for center, axis, controls in per_corridor:
                        control = next(controls, None)
                        if control is None:
                            continue
                        model = params.get("collision_model")
                        if model and not all(joint_segment_allowed(model, a, b, source.get("allow_soft", False))[0]
                                             for a, b in zip(control, control[1:])):
                            continue
                        adjusted = [*path[:start_i], *control, *path[end_i+1:]]
                        yield np.asarray(adjusted).tolist(), {"method": "hose_corridor",
                               "assembly_center": center.tolist(), "assembly_axis": axis.tolist(),
                               "guide_leg": [start_i, end_i]}
                        emitted += 1
                        if emitted >= 24:
                            break
                    if emitted >= 24:
                        break
