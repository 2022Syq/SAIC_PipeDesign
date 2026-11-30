"""Source-curve stations where two straight sleeves can flank a planar hose."""
from __future__ import annotations

import numpy as np

from v3_geometry import _straight_axis


def straight_runs(curve):
    """Merge adjacent co-directed lines, including exact straight spline pieces."""
    runs = []
    for index, piece in enumerate(curve.pieces):
        if piece.kind != "line":
            try:
                _straight_axis([piece.segment])
            except ValueError:
                continue
        start, end = map(float, curve.marks[index:index+2])
        direction = (piece.end-piece.start) / np.linalg.norm(piece.end-piece.start)
        if runs:
            low, high, origin, axis = runs[-1]
            if (abs(start-high) <= 1e-7 and np.dot(axis, direction) > 0
                    and np.linalg.norm(np.cross(piece.start-origin, axis)) <= 1e-7
                    and np.linalg.norm(np.cross(piece.end-origin, axis)) <= 1e-7):
                runs[-1] = low, end, origin, axis
                continue
        runs.append((start, end, piece.start, direction))
    return runs


def clearance_runs(curve, start, end, distance, minimum, resolution):
    """Locate the sampled clearance transitions on one straight support line."""
    length = end-start
    points = np.linspace(start, end, max(2, int(np.ceil(length/resolution))+1))

    def allowed(station):
        return distance(curve.at(station)[0]) >= minimum

    clear = [allowed(s) for s in points]
    intervals = []
    low = points[0] if clear[0] else None
    for i, (left, right) in enumerate(zip(points, points[1:])):
        if clear[i] == clear[i+1]:
            continue
        # Select the clear side at a discontinuous nearest-section switch, too.
        while right-left > .05:
            mid = (left+right)/2.
            if allowed(mid) == clear[i]:
                left = mid
            else:
                right = mid
        if clear[i]:
            intervals.append((low, left))
        else:
            low = right
    if clear[-1]:
        intervals.append((low, points[-1]))
    return intervals


def center_intervals(runs, hose, sleeve, back, reference=None, axis_windows=None):
    """Intersect the two sleeve/back constraints in the common center coordinate."""
    half = hose/2.
    span = half+sleeve
    intervals = []
    for i, (left_start, left_end, left_origin, left_axis) in enumerate(runs):
        for j in range(i, len(runs)):
            right_start, right_end, right_origin, right_axis = runs[j]
            low = max(left_start+back+span, right_start-half)
            high = min(left_end+half, right_end-back-span)
            if reference is not None:
                low = max(low, reference[1]-half)
                high = min(high, reference[0]+half)
            if low > high+1e-8:
                continue
            # For two fixed non-parallel support lines, the distance of the
            # lines is independent of the particular stations on the sleeves.
            normal = np.cross(left_axis, right_axis)
            norm = np.linalg.norm(normal)
            if norm > 1e-8 and abs(np.dot(right_origin-left_origin, normal)) > 2e-6*norm:
                continue
            if axis_windows is None:
                intervals.append((min(low, high), high))
                continue
            for a, b in axis_windows(i):
                for c, d in axis_windows(j):
                    start = max(low, a+span, c-half)
                    end = min(high, b+half, d-span)
                    if start <= end:
                        intervals.append((start, end))
    return intervals


def natural_bend_stations(curve, runs, bends, seed, sleeve, back, preferred, *,
                         axis_windows, reference=None, fixed_center=None, prefer_slack=0., terminal_side=None):
    """Place both sleeves on original straight supports bracketing existing planar turns."""
    from hose_spline import plane_from_axes

    options = {}
    for i, (left, corner_in, origin, axis) in enumerate(runs):
        for j in range(i+1, len(runs)):
            if (terminal_side == "start" and i != 0) or (terminal_side == "goal" and j != len(runs)-1):
                continue
            corner_out, right, next_origin, next_axis = runs[j]
            turns = [(a, b, angle) for a, b, angle in bends
                     if a >= corner_in-1e-6 and b <= corner_out+1e-6]
            if not turns or (reference and (reference[0] < corner_in-1e-6 or reference[1] > corner_out+1e-6)):
                continue
            turn_angle = sum(angle for _, _, angle in turns)
            # Net sleeve-axis rotation excludes turns that cancel on an S-bend.
            # The same quarter-turn cap is used when comparing finished routes.
            axis_turn = np.degrees(np.arccos(np.clip(np.dot(axis, next_axis), 0., 1.)))
            try:
                plane = plane_from_axes(origin, next_origin, axis, next_axis)
            except ValueError:
                continue
            normal = plane["normal"]
            # Do not cut across a spatial detour just because its two outer
            # supports happen to share a plane.
            if any(abs(np.dot(curve.at(s)[0]-origin, normal)) > 1e-6
                   for a, b, _ in turns for s in (a, (a+b)/2, b)):
                continue
            for a, b in axis_windows(i):
                first_low, first_high = max(left+back, a)+sleeve, min(corner_in, b)
                if first_low > first_high:
                    continue
                for c, d in axis_windows(j):
                    last_low, last_high = max(corner_out, c), min(right-back, d)-sleeve
                    if last_low > last_high:
                        continue
                    low = max(seed, last_low-first_high)
                    high = last_high-first_low
                    if fixed_center is not None:
                        low = max(low, 2*(fixed_center-first_high), 2*(last_low-fixed_center))
                        high = min(high, 2*(fixed_center-first_low), 2*(last_high-fixed_center))
                    if low > high+1e-7:
                        continue
                    # Grow to the actual available span, including its exact
                    # limit. A tight clearance window may require unequal arms.
                    body = min(low, high)
                    while True:
                        first = np.clip((corner_in+corner_out-body)/2,
                                        max(first_low, last_low-body), min(first_high, last_high-body))
                        center = fixed_center if fixed_center is not None else float(first+body/2)
                        p, q = curve.at(center-body/2)[0], curve.at(center+body/2)[0]
                        # A monotone native Connect cannot start/end pointing
                        # behind its endpoint chord (the final certificate also checks this).
                        if min(np.dot(q-p, axis), np.dot(q-p, next_axis)) > 0:
                            source_slack = body-np.linalg.norm(q-p)
                            # Try the existing turns before minimizing hose stock:
                            # a short sleeve span can fit a shallow kink while a
                            # larger nearby turn needs a longer flexible body.
                            rank = (prefer_slack > 0 and source_slack < prefer_slack,
                                    -round(axis_turn, 5), -len(turns), round(body, 5),
                                    abs(center-preferred), center)
                            key = round(center, 6), round(body, 6)
                            options[key] = (rank, center, body, len(turns), turn_angle)
                        if body >= high-1e-7:
                            break
                        body = min(high, body*1.25)
    return sorted(options.values(), key=lambda item: item[0])


def center_choices(intervals, preferred, half_span, length):
    """Test range interiors and exact limits even for a sub-millimetre window."""
    step = max(5., min(10., length/80.))
    choices = set()
    for low, high in intervals:
        first = half_span + np.ceil((low-half_span)/step)*step
        choices.update(float(s) for s in np.arange(first, high, step))
        choices.update((low, high, (low+high)/2., max(low, min(high, preferred))))
    # Mirrored placements have the same displacement. Round only the sort key
    # so subtraction roundoff does not reverse the documented upstream tie break.
    return sorted(choices, key=lambda s: (round(abs(s-preferred), 9), s))
