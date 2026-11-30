"""Exact polynomial hose splines and conservative continuous v3 checks.

Control points are the geometric truth; sampled points are only derived data.
The Bernstein convex-hull bounds below cover complete parameter intervals,
including curvature peaks between display samples. No CATIA dependency.
"""
from __future__ import annotations

import copy
import heapq
import math

import numpy as np


REPRESENTATION = "bezier_v1"
PLANE_TOLERANCE_MM = 1e-6
LENGTH_PRECISION_MM = 1e-8
# Fixed Gauss-Legendre rules avoid loading LAPACK during module import. The
# Windows OCC runtime can load a conflicting BLAS DLL before NumPy's eigensolver.
_X16 = [.09501250983763744, .2816035507792589, .45801677765722737, .6178762444026438,
        .755404408355003, .8656312023878318, .9445750230732326, .9894009349916499]
_W16 = [.18945061045506864, .18260341504492364, .16915651939500265, .1495959888165767,
        .12462897125553407, .0951585116824926, .062253523938647456, .027152459411754176]
_X32 = [.048307665687738324, .1444719615827965, .23928736225213706, .33186860228212767,
        .42135127613063533, .5068999089322294, .5877157572407623, .6630442669302152,
        .7321821187402897, .7944837959679424, .84936761373257, .8963211557660521,
        .9349060759377397, .9647622555875064, .9856115115452684, .9972638618494816]
_W32 = [.09654008851472766, .09563872007927471, .09384439908080451, .09117387869576378,
        .08765209300440378, .08331192422694671, .07819389578707023, .07234579410884834,
        .06582222277636168, .058684093478535565, .05099805926237609, .042835898022226836,
        .034273862913021765, .025392065309262024, .016274394730905743, .007018610009470506]
_G16 = (np.r_[-np.asarray(_X16[::-1]), _X16], np.r_[_W16[::-1], _W16])
_G32 = (np.r_[-np.asarray(_X32[::-1]), _X32], np.r_[_W32[::-1], _W32])


def is_exact_spline(segment):
    return (segment.get("type") == "spline"
            and segment.get("representation") in (REPRESENTATION, "cubic_bezier_v1")
            and isinstance(segment.get("control_points"), (list, tuple)))


def _controls(segment):
    if not is_exact_spline(segment):
        raise ValueError("胶管必须使用精确控制点 Spline，旧采样点样条尚未完成 v3 复核")
    points = np.asarray(segment["control_points"], dtype=float)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 2
            or int(segment.get("degree", -1)) != len(points)-1
            or not np.isfinite(points).all()):
        raise ValueError("Spline 次数与有限三维控制点不一致")
    if (segment.get("knots") != [0., 1.]
            or segment.get("multiplicities") != [len(points), len(points)]):
        raise ValueError("精确 Bézier Spline 必须使用 [0,1] 参数域及端点全重数")
    weights = segment.get("weights")
    if weights is not None and (len(weights) != len(points) or any(float(w) != 1. for w in weights)):
        raise ValueError("当前精确 Spline 只支持单位权重的多项式控网")
    if (np.linalg.norm(points[0]-np.asarray(segment["start"])) > 1e-8
            or np.linalg.norm(points[-1]-np.asarray(segment["end"])) > 1e-8):
        raise ValueError("Spline 端点与控制点不一致")
    return points


def make_segment(control_points, **metadata):
    points = np.asarray(control_points, dtype=float)
    degree = len(points)-1
    return {**metadata, "type": "spline", "representation": REPRESENTATION,
            "degree": degree, "control_points": points.tolist(),
            "knots": [0., 1.], "multiplicities": [degree+1, degree+1],
            "start": points[0].tolist(), "end": points[-1].tolist()}


def catia_quintic(start, end, start_tangent, end_tangent, tensions=(1., 1.), **metadata):
    """CATIA R2020 G1 Connect (also two-point Spline), verified by IGES poles.

    This is the quintic Hermite polynomial with zero third derivatives at both
    ends. CATIA scales each endpoint derivative by chord length × tension.
    """
    p, q, t, u = (np.asarray(x, dtype=float) for x in (start, end, start_tangent, end_tangent))
    t, u = t/np.linalg.norm(t), u/np.linalg.norm(u)
    chord = float(np.linalg.norm(q-p))
    a, b = chord*float(tensions[0])*t, chord*float(tensions[1])*u
    points = [p, p+a/5, (3*p+q)/4+(9*a-3*b)/40,
              (p+3*q)/4+(3*a-9*b)/40, q-b/5, q]
    return make_segment(points, construction="catia_explicit_tangent_quintic_v1",
                        catia_tensions=[float(x) for x in tensions], **metadata)


def is_native_family(segment):
    """Whether saved controls can be exactly recreated by the proven API path."""
    if not is_exact_spline(segment) or segment.get("degree") != 5:
        return False
    points = _controls(segment)
    first, last = 5*(points[1]-points[0]), 5*(points[-1]-points[-2])
    chord = float(np.linalg.norm(points[-1]-points[0]))
    if chord < 1e-8 or min(np.linalg.norm(first), np.linalg.norm(last)) < 1e-8:
        return False
    tensions = segment.get("catia_tensions")
    if not isinstance(tensions, (list, tuple)) or len(tensions) != 2:
        return False
    expected = _controls(catia_quintic(points[0], points[-1], first, last, tensions))
    return bool(np.max(np.linalg.norm(points-expected, axis=1)) <= 1e-8)


def _value(points, t):
    values = np.asarray(points, dtype=float).copy()
    for count in range(len(values)-1, 0, -1):
        values[:count] = (1.-t)*values[:count] + t*values[1:count+1]
    return values[0]


def _values(points, parameters):
    degree = len(points)-1
    t = np.asarray(parameters, dtype=float)
    weights = np.asarray([math.comb(degree, i)*(1-t)**(degree-i)*t**i
                          for i in range(degree+1)]).T
    return np.einsum("ij,jk->ik", weights, points)


def evaluate(segment, parameter):
    return _value(_controls(segment), float(np.clip(parameter, 0., 1.)))


def derivatives(segment, parameter):
    points = _controls(segment)
    first = (len(points)-1)*np.diff(points, axis=0)
    second = (len(first)-1)*np.diff(first, axis=0)
    t = float(np.clip(parameter, 0., 1.))
    return _value(first, t), _value(second, t) if len(second) else np.zeros(3)


def _split(points, t=.5):
    rows = [np.asarray(points, dtype=float)]
    while len(rows[-1]) > 1:
        rows.append((1-t)*rows[-1][:-1] + t*rows[-1][1:])
    return np.asarray([row[0] for row in rows]), np.asarray([row[-1] for row in rows[::-1]])


def clip(segment, t0, t1):
    t0, t1 = float(t0), float(t1)
    if not 0. <= t0 < t1 <= 1.:
        raise ValueError("Spline 裁剪参数必须满足 0≤开始<结束≤1")
    if t0 == 0. and t1 == 1.:
        return copy.deepcopy(segment)
    points = _controls(segment)
    left, _ = _split(points, t1)
    _, middle = _split(left, t0/t1)
    # A partial curve is a new exact representation, not a certified whole hose.
    metadata = {k: copy.deepcopy(v) for k, v in segment.items()
                if k not in {"control_points", "degree", "start", "end", "knots",
                             "multiplicities", "reference_segments", "fit_report"}}
    return make_segment(middle, **metadata)


def arc_length(segment, t0=0., t1=1.):
    points = _controls(segment)
    velocity = (len(points)-1)*np.diff(points, axis=0)

    def integral(a, b, rule):
        xs, ws = rule
        return float((b-a)/2*np.sum(ws*np.linalg.norm(_values(velocity, (a+b)/2+(b-a)*xs/2), axis=1)))

    def adaptive(a, b, depth=0):
        fine, coarse = integral(a, b, _G32), integral(a, b, _G16)
        if depth >= 12 or abs(fine-coarse) <= 1e-10*max(1., fine):
            return fine
        return adaptive(a, (a+b)/2, depth+1)+adaptive((a+b)/2, b, depth+1)

    return float(adaptive(float(t0), float(t1)))


def length_bounds(segment, precision=1e-5):
    """Chord/control-polygon lower/upper bounds on the true arc length."""
    points = _controls(segment)
    budget = float(precision)
    if not math.isfinite(budget) or budget <= 0:
        raise ValueError("胶管弧长计算精度必须为有限正数")
    stack = [(points[None, :, :], budget, 0)]
    lower = upper = 0.
    while stack:
        nets, budget, depth = stack.pop()
        lo = np.linalg.norm(nets[:, -1]-nets[:, 0], axis=1)
        hi = np.linalg.norm(np.diff(nets, axis=1), axis=2).sum(axis=1)
        done = (hi-lo <= budget) | (depth >= 24)
        lower += float(lo[done].sum())
        upper += float(hi[done].sum())
        remaining = nets[~done]
        # Split many independent intervals together with the same de Casteljau
        # construction as _split. Limit each pair of child batches to 1024 nets.
        for start in range(0, len(remaining), 512):
            levels = [remaining[start:start+512]]
            for _ in range(1, len(points)):
                row = levels[-1]
                levels.append(.5*(row[:, :-1]+row[:, 1:]))
            left = np.stack([row[:, 0] for row in levels], axis=1)
            right = np.stack([row[:, -1] for row in reversed(levels)], axis=1)
            stack.append((np.concatenate((left, right)), budget/2, depth+1))
    guard = 1e-12*max(1., upper)
    return max(0., lower-guard), upper+guard


def hose_length_report(segment, minimum_length=100., *, control_error_mm=0.):
    """Certify true arc length above 100 mm and any higher configured minimum."""
    minimum = float(minimum_length)
    error = float(control_error_mm)
    if not math.isfinite(minimum) or minimum <= 0 or not math.isfinite(error) or error < 0:
        raise ValueError("胶管配置最小长度须为有效正数，控制点误差须为有限非负值")
    minimum = max(100., minimum)
    lower, upper = length_bounds(segment)
    length = arc_length(segment)
    chord = math.dist(segment["start"], segment["end"])
    # Bound the change in arc length by integrating the derivative uncertainty.
    # Each derivative control is degree * (P[i+1] - P[i]).
    length_error = 2 * segment["degree"] * error
    lower, upper = max(0., lower-length_error), upper+length_error
    # The guarded lower bound rejects numerical residue at exactly 100 mm.
    # A chord at a higher (inclusive) configured minimum proves that floor.
    valid = lower > 100. and max(lower, chord-2*error) >= minimum
    return {"valid": valid, "length_mm": length, "chord_mm": chord,
            "slack_mm": max(0., length-chord), "length_lower_bound_mm": lower,
            "length_upper_bound_mm": upper, "minimum_length_mm": minimum}


def parameter_at_length(segment, distance):
    total = arc_length(segment)
    s = float(np.clip(distance, 0., total))
    if s == 0.: return 0.
    if s == total: return 1.
    low, high, t = 0., 1., s/total
    for _ in range(35):
        actual = arc_length(segment, 0., t)
        if abs(actual-s) <= 1e-9: return t
        if actual < s: low = t
        else: high = t
        speed = float(np.linalg.norm(derivatives(segment, t)[0]))
        proposal = t+(s-actual)/speed if speed > 1e-12 else -1.
        t = proposal if low < proposal < high else (low+high)/2
    return t


def _power(points):
    degree = len(points)-1
    result = np.zeros_like(points)
    for i, point in enumerate(points):
        for j in range(degree-i+1):
            result[i+j] += math.comb(degree, i)*math.comb(degree-i, j)*(-1)**j*point
    return result


def project_point(segment, point):
    """Return nearest candidate distance and parameter on the exact polynomial.

    All real stationary roots and both endpoints are considered. The returned
    point is evaluated on the curve, so its distance is also a conservative
    upper bound even if numerical root conditioning omits a stationary root.
    """
    power = _power(_controls(segment)-np.asarray(point, dtype=float))
    derivative = np.arange(1, len(power))[:, None]*power[1:]
    polynomial = np.zeros(1)
    for i in range(3):
        polynomial = np.polynomial.polynomial.polyadd(
            polynomial, np.polynomial.polynomial.polymul(power[:, i], derivative[:, i]))
    # Bernstein sign isolation covers all stationary roots without a companion
    # matrix eigensolver (also avoids the Windows OCC/LAPACK DLL conflict).
    polynomial = np.trim_zeros(polynomial, "b")
    degree = len(polynomial)-1
    coefficients = np.asarray([sum(math.comb(i, k)/math.comb(degree, k)*polynomial[k]
                                   for k in range(i+1)) for i in range(degree+1)])
    candidates = [0., 1.]
    stack = [(coefficients, 0., 1.)] if degree >= 0 else []
    while stack:
        values, low, high = stack.pop()
        if float(values.min()) > 0. or float(values.max()) < 0.:
            continue
        if high-low <= 1e-10 or not np.any(values):
            candidates.append((low+high)/2)
            continue
        left, right = _split(values)
        middle = (low+high)/2
        stack.extend(((right, middle, high), (left, low, middle)))
    values = [(float(np.linalg.norm(evaluate(segment, t)-point)), t) for t in candidates]
    return min(values)


def _distances_to_segments(points, starts, ends):
    edge = ends-starts
    squares = np.einsum("ij,ij->i", edge, edge)
    vectors = points[:, None, :]-starts[None, :, :]
    t = np.clip(np.einsum("ijk,jk->ij", vectors, edge)/np.maximum(squares, 1e-30), 0., 1.)
    return np.linalg.norm(vectors-t[:, :, None]*edge[None, :, :], axis=2)


def _flat_polyline(segment, flatness=.002, step=2.):
    kind = segment.get("type")
    if kind == "line":
        a, b = np.asarray(segment["start"], float), np.asarray(segment["end"], float)
        count = max(1, int(math.ceil(np.linalg.norm(b-a)/step)))
        return np.linspace(a, b, count+1), 0.
    if kind == "arc":
        radius = float(segment["radius"])
        angle = math.radians(float(segment["angle_deg"]))
        center = np.asarray(segment["center"], float)
        u = (np.asarray(segment["start"], float)-center)/radius
        endpoint = (np.asarray(segment["end"], float)-center)/radius
        v = endpoint-np.dot(endpoint, u)*u
        v /= np.linalg.norm(v)
        max_angle = 2*math.acos(max(-1., 1-flatness/radius))
        count = max(1, math.ceil(angle/max_angle), math.ceil(radius*angle/step))
        angles = np.linspace(0., angle, count+1)
        points = center+radius*(np.cos(angles)[:, None]*u+np.sin(angles)[:, None]*v)
        points[0], points[-1] = segment["start"], segment["end"]
        return points, radius*(1-math.cos(angle/count/2))
    report = sample_with_parameters(segment, step=step, chord_error=flatness)
    return np.asarray(report["points"]), report["chord_error_bound_mm"]


def sample_with_parameters(segment, step=5., chord_error=.01):
    """Certified chord approximation, with original parameters for true stations."""
    if (not float(step) > 0. or not math.isfinite(float(chord_error))
            or float(chord_error) <= 0.):
        raise ValueError("Spline 采样间距和弦误差必须为正数")
    points = _controls(segment)
    result, parameters, maximum = [points[0]], [0.], 0.
    stack = [(points, 0., 1., 0)]
    while stack:
        local, low, high, depth = stack.pop()
        error = float(_distances_to_segments(local, local[[0]], local[[-1]]).max())
        chord = float(np.linalg.norm(local[-1]-local[0]))
        if error <= chord_error and chord <= step:
            maximum = max(maximum, error)
            result.append(local[-1])
            parameters.append(high)
        else:
            if depth >= 24:
                raise ValueError("Spline 自适应采样无法达到指定弦误差，未通过校核")
            left, right = _split(local)
            middle = (low+high)/2
            stack.extend(((right, middle, high, depth+1), (left, low, middle, depth+1)))
    guard = 128*np.finfo(float).eps*max(1., float(np.abs(points).max()))
    return {"points": np.asarray(result), "parameters": np.asarray(parameters),
            "chord_error_bound_mm": float(maximum+guard),
            "method": "bernstein_convex_hull_chord_envelope"}


def sample(segment, step=5., chord_error=.01):
    return _flat_polyline(segment, float(chord_error), float(step))[0]


def deviation_report(candidate_segments, reference_segments, tolerance=1.):
    """Bound bidirectional Hausdorff distance, not an RMS or matched-index error.

    Each curve has a two-sided chord approximation bound. For each polyline
    edge, distance to any single target edge is convex, hence bounded by its
    endpoint distances. The best such bound remains an upper bound on the
    distance to the entire target polyline. Adding both approximation errors
    gives a conservative bound for the two exact curves.
    """
    flatness = min(.002, float(tolerance)/100.)
    polylines, errors = [], []
    for segments in (candidate_segments, reference_segments):
        # Flatness determines the approximation; a long straight needs just
        # two points. Directed edge bounds refine only where necessary below.
        samples = [_flat_polyline(seg, flatness, float("inf")) for seg in segments]
        polylines.append(np.vstack([p if i == 0 else p[1:] for i, (p, _) in enumerate(samples)]))
        errors.append(max(error for _, error in samples))
    observed, upper, worst = 0., 0., None
    for source, target in (polylines, polylines[::-1]):
        distances = _distances_to_segments(source, target[:-1], target[1:])
        minimum = distances.min(axis=1)
        index = int(np.argmax(minimum))
        local_observed = float(minimum[index])
        if local_observed > observed:
            observed, worst = local_observed, source[index].tolist()
        bounds = np.min(np.maximum(distances[:-1], distances[1:]), axis=1)
        sequence = 0
        queue = []
        for i, bound in enumerate(bounds):
            heapq.heappush(queue, (-float(bound), sequence, source[i], source[i+1], distances[i], distances[i+1]))
            sequence += 1
        precision = min(.01, tolerance/50)
        while queue and -queue[0][0] > local_observed+precision:
            negative_bound, _, start, end, d0, d1 = heapq.heappop(queue)
            middle = (start+end)/2
            dm = _distances_to_segments(middle[None, :], target[:-1], target[1:])[0]
            measured = float(dm.min())
            local_observed = max(local_observed, measured)
            if measured > observed:
                observed, worst = measured, middle.tolist()
            for a, b, da, db in ((start, middle, d0, dm), (middle, end, dm, d1)):
                bound = float(np.min(np.maximum(da, db)))
                heapq.heappush(queue, (-bound, sequence, a, b, da, db))
                sequence += 1
        upper = max(upper, -queue[0][0] if queue else local_observed)
    guard = 1e-10*max(1., max(float(np.abs(p).max()) for p in polylines))
    upper = float(upper+sum(errors)+guard)
    return {"valid": bool(upper <= tolerance), "method": "bidirectional_hausdorff_convex_chord_bound",
            "max_deviation_mm": float(observed), "max_deviation_upper_mm": upper,
            "measurement_error_mm": float(max(0., upper-observed)), "tolerance_mm": float(tolerance),
            "worst_point": worst}


def _cross_controls(a, b):
    n, m = len(a)-1, len(b)-1
    result = np.zeros((n+m+1, 3))
    for i in range(n+1):
        for j in range(m+1):
            result[i+j] += math.comb(n, i)*math.comb(m, j)/math.comb(n+m, i+j)*np.cross(a[i], b[j])
    return result


def curvature_report(segment, outer_diameter, max_depth=24):
    """Certify strict R>3D using Bernstein hull bounds on full intervals."""
    points = _controls(segment)
    threshold = 3*float(outer_diameter)
    if not math.isfinite(threshold) or threshold <= 0.:
        raise ValueError("胶管实际外径必须是正数")
    limit = 1./threshold
    velocity = (len(points)-1)*np.diff(points, axis=0)
    acceleration = (len(velocity)-1)*np.diff(velocity, axis=0)
    if not len(acceleration): acceleration = np.zeros((1, 3))
    cross = _cross_controls(velocity, acceleration)
    scale = max(1., float(np.linalg.norm(velocity, axis=1).max()))
    cross_scale = float(np.linalg.norm(cross, axis=1).max())
    straight = cross_scale <= 1e-12*scale**2
    maximum_observed = maximum_bound = 0.
    minimum_speed = float("inf")
    worst_parameter, examined = 0., 0
    # Subdivide derivative Bernstein nets directly. Re-differencing tiny
    # position spans would amplify cancellation near a strict radius boundary.
    stack = [(velocity, acceleration, 0., 1., 0)]
    coordinate_scale = max(1., float(np.abs(points).max()))
    input_speed_error = 16*np.finfo(float).eps*coordinate_scale*(len(points)-1)
    input_acceleration_error = 64*np.finfo(float).eps*coordinate_scale*(len(points)-1)**2
    reason = None
    while stack:
        v, a, low, high, depth = stack.pop()
        examined += 1
        center_v = _value(v, .5)
        norm = float(np.linalg.norm(center_v))
        if norm < 1e-14:
            reason = "Spline 存在零速尖点或无法证明正则性"
            break
        direction = center_v/norm
        speed_lower = float(np.min(np.sum(v*direction, axis=1)))
        velocity_max = float(np.linalg.norm(v, axis=1).max())
        acceleration_max = float(np.linalg.norm(a, axis=1).max())
        guard = input_speed_error+64*(depth+1)*np.finfo(float).eps*max(velocity_max, 1e-30)
        speed_lower -= guard
        cross_bound = float(np.linalg.norm(_cross_controls(v, a), axis=1).max())
        acceleration_error = input_acceleration_error+64*(depth+1)*np.finfo(float).eps*max(acceleration_max, 1e-30)
        cross_bound += (guard*acceleration_max+acceleration_error*velocity_max+guard*acceleration_error
                        +128*np.finfo(float).eps*max(velocity_max*acceleration_max, 1e-30))
        bound = cross_bound/speed_lower**3 if speed_lower > 0 else float("inf")
        for t in (0., .5, 1.):
            vt, at = _value(v, t), _value(a, t)
            speed = float(np.linalg.norm(vt))
            value = float(np.linalg.norm(np.cross(vt, at)))/speed**3 if speed > 1e-15 else float("inf")
            if value > maximum_observed:
                maximum_observed, worst_parameter = value, low+(high-low)*t
        # Equality is deliberately rejected. No manufacturing epsilon relaxes 3D.
        if maximum_observed >= limit*(1-1e-12):
            reason = "全程曲率半径未能可靠证明严格大于 3 倍胶管实际外径"
            break
        if bound < limit and (bound-maximum_observed <= max(1e-7, limit*.002) or straight):
            maximum_bound = max(maximum_bound, bound)
            minimum_speed = min(minimum_speed, speed_lower)
            continue
        if depth >= max_depth:
            reason = "连续曲率区间跨越 3D 或正则性无法可靠判定"
            break
        left_v, right_v = _split(v)
        left_a, right_a = _split(a)
        middle = (low+high)/2
        stack.extend(((right_v, right_a, middle, high, depth+1), (left_v, left_a, low, middle, depth+1)))
    return {"valid": reason is None, "minimum_mm": threshold,
            "strict": True, "is_straight": straight,
            "minimum_actual_radius_mm": None if straight else (1./maximum_observed if maximum_observed else None),
            "minimum_radius_lower_bound_mm": None if straight else (float(1./maximum_bound) if maximum_bound and reason is None else None),
            "maximum_curvature_upper": float(maximum_bound) if reason is None else None,
            "minimum_speed_lower_mm_per_u": float(minimum_speed) if reason is None else None,
            "worst_parameter": worst_parameter, "intervals_checked": examined,
            "method": "adaptive_bernstein_derivative_hull", "failure_reason": reason}


def plane_from_axes(start, end, start_tangent, end_tangent):
    p, q, t, u = (np.asarray(x, dtype=float) for x in (start, end, start_tangent, end_tangent))
    rows = np.asarray([q-p, t, u])
    lengths = np.linalg.norm(rows, axis=1)
    rows = rows[lengths > 1e-12]/lengths[lengths > 1e-12, None]
    normals = [np.cross(a, b) for i, a in enumerate(rows) for b in rows[i+1:]]
    normal = max(normals, key=lambda value: float(np.dot(value, value)), default=np.zeros(3))
    normal_length = float(np.linalg.norm(normal))
    if normal_length < 1e-12:
        direction = rows[0]
        axis = np.eye(3)[int(np.argmin(np.abs(direction)))]
        normal = np.cross(direction, axis)
        normal_length = float(np.linalg.norm(normal))
    normal /= normal_length
    error = max(abs(float(np.dot(q-p, normal))), abs(float(np.dot(t, normal))), abs(float(np.dot(u, normal))))
    if error > PLANE_TOLERANCE_MM:
        raise ValueError("两铝套固定轴线异面，不能移动接口来强制共面")
    return {"origin": p.tolist(), "normal": normal.tolist(), "maximum_error_mm": error}


def validate_spline(segment, outer_diameter, plane_tolerance=PLANE_TOLERANCE_MM):
    points = _controls(segment)
    plane = segment.get("plane") or plane_from_axes(points[0], points[-1], points[1]-points[0], points[-1]-points[-2])
    normal = np.asarray(plane["normal"], float)
    origin = np.asarray(plane["origin"], float)
    if (normal.shape != (3,) or origin.shape != (3,) or not np.isfinite(normal).all()
            or not np.isfinite(origin).all() or np.linalg.norm(normal) <= 1e-12):
        raise ValueError("胶管支撑平面必须使用有限三维原点及非零法向")
    normal = normal/np.linalg.norm(normal)
    plane = {**plane, "origin": origin.tolist(), "normal": normal.tolist()}
    plane_error = float(np.abs(np.sum((points-origin)*normal, axis=1)).max())
    report = curvature_report(segment, outer_diameter)
    report.update(plane=plane, plane_max_error_mm=plane_error, length_mm=arc_length(segment))
    if plane_error > plane_tolerance:
        report.update(valid=False, failure_reason="整条胶管 Spline 不共面")
    # A positive derivative along the endpoint chord proves injectivity, so a
    # hidden loop cannot pass on good curvature alone. Candidates outside this
    # provable family are rejected, not claimed geometrically impossible.
    chord = points[-1]-points[0]
    norm = float(np.linalg.norm(chord))
    projections = np.sum(np.diff(points, axis=0)*(chord/max(norm, 1e-30)), axis=1)
    if norm < 1e-8 or float(np.min(projections)) < 0.:
        report.update(valid=False, failure_reason="当前候选无法证明沿端点方向无折返/自交")
    return report


def _certify_hose(candidate, outer_diameter, minimum_length, reference, tolerance):
    from pipe_ui.geometry import RouteCurve
    if not .1 <= float(tolerance) <= 2.:
        raise ValueError("胶管形状偏好参考值须在 0.1–2 mm 内")
    report = validate_spline(candidate, outer_diameter)
    if not report["valid"]:
        raise ValueError(report["failure_reason"])
    length = hose_length_report(candidate, minimum_length)
    if not length["valid"]:
        raise ValueError(f"胶管真实弧长须严格大于 100 mm 且达到配置下限 "
                         f"{length['minimum_length_mm']:g} mm，当前下界 {length['length_lower_bound_mm']:.9f} mm")
    report.update(length, constraint_version="v3", length_numeric_precision_mm=LENGTH_PRECISION_MM)
    if reference:
        deviation = deviation_report([candidate], reference, tolerance)
        original_length = RouteCurve(reference).length
        report.update(**{key: value for key, value in deviation.items() if key not in ("valid", "method")},
                      deviation_method=deviation["method"], within_shape_preference=deviation["valid"],
                      original_length_mm=original_length, length_change_mm=length["length_mm"]-original_length)
        candidate["reference_segments"] = copy.deepcopy(reference)
    candidate["fit_report"] = copy.deepcopy(report)
    return candidate, report


def build_native_hose(start, end, start_tangent, end_tangent, tensions, outer_diameter, *,
                      minimum_length=100., reference_segments=None, tolerance=1.):
    """Build and certify one CATIA Connect with its specified endpoints, axes and tensions."""
    from catia_v3 import native_quintic_controls
    controls = native_quintic_controls(start, end, start_tangent, end_tangent, tensions)
    plane = plane_from_axes(start, end, start_tangent, end_tangent)
    candidate = make_segment(controls, plane=plane, construction="catia_explicit_tangent_quintic_v1",
                             catia_tensions=[float(x) for x in tensions])
    return _certify_hose(candidate, outer_diameter, minimum_length, reference_segments, tolerance)


def fit_planar_hose(original_segments, outer_diameter, tolerance=1., minimum_length=100., *, unit_tensions=False):
    """Fit fixed endpoints/G1 tangents. Closeness to the guide is a preference."""
    if not .1 <= float(tolerance) <= 2.:
        raise ValueError("胶管形状偏好参考值须在 0.1–2 mm 内")
    from pipe_ui.geometry import RouteCurve  # local import avoids dependency cycle
    curve = RouteCurve(original_segments)
    reference = copy.deepcopy(original_segments)
    if len(original_segments) == 1 and is_exact_spline(original_segments[0]):
        reference = copy.deepcopy(original_segments[0].get("reference_segments") or original_segments)
    if len(original_segments) == 1 and is_native_family(original_segments[0]):
        candidate = copy.deepcopy(original_segments[0])
        reference = copy.deepcopy(candidate.get("reference_segments") or original_segments)
        candidates = [candidate]
    else:
        p, t = curve.at(0.)
        q, u = curve.at(curve.length)
        plane = plane_from_axes(p, q, t, u)
        chord = float(np.linalg.norm(q-p))
        if chord < 1e-8:
            raise ValueError("胶管连接端点重合，当前原生样条构造不可用")
        straight_source = all(piece.kind == "line"
                              and np.linalg.norm(np.cross(piece.end-p, (q-p)/chord)) <= 1e-10
                              and np.dot(piece.direction, (q-p)/chord) > 1-1e-12
                              for piece in curve.pieces)
        if straight_source or unit_tensions:
            candidates = [catia_quintic(p, q, t, u, (1., 1.), plane=plane)]
        else:
            stations = np.linspace(0., curve.length, 65)
            source = np.asarray([curve.at(s)[0] for s in stations])
            parameters = stations/curve.length
            tensions = None
            zero = _controls(catia_quintic(p, q, t, u, (0., 0.)))
            basis_a = _controls(catia_quintic(p, q, t, u, (1., 0.)))-zero
            basis_b = _controls(catia_quintic(p, q, t, u, (0., 1.)))-zero
            for _ in range(5):
                base = _values(zero, parameters)
                matrix = np.stack((_values(basis_a, parameters), _values(basis_b, parameters)), axis=2).reshape(-1, 2)
                target = (source-base).reshape(-1)
                first, second = matrix[:, 0], matrix[:, 1]
                aa, ab, bb = float(np.sum(first*first)), float(np.sum(first*second)), float(np.sum(second*second))
                rhs_a, rhs_b = float(np.sum(first*target)), float(np.sum(second*target))
                determinant = aa*bb-ab*ab
                if determinant <= 1e-18*max(1., aa*bb):
                    raise ValueError("胶管端切向拟合退化，当前候选未通过")
                tensions = np.asarray([(rhs_a*bb-rhs_b*ab)/determinant,
                                       (rhs_b*aa-rhs_a*ab)/determinant])
                tensions = np.maximum(tensions, .001)
                candidate = catia_quintic(p, q, t, u, tensions, plane=plane)
                parameters = np.asarray([project_point(candidate, point)[1] for point in source])
            candidates = [candidate]
            for factor in (1.005, .995, 1.02, .98, 1.05, .95):
                candidates.append(catia_quintic(p, q, t, u, tensions*factor, plane=plane))
    failures = []
    best = None
    for candidate in candidates:
        try:
            certified = _certify_hose(candidate, outer_diameter, minimum_length, reference, tolerance)
        except ValueError as exc:
            failures.append(str(exc))
            continue
        report = certified[1]
        if report["within_shape_preference"]:
            return certified
        if best is None or report["max_deviation_upper_mm"] < best[1]["max_deviation_upper_mm"]:
            best = certified
    if best is not None:
        return best
    raise ValueError("胶管平面 Spline 候选未通过："+"；".join(dict.fromkeys(failures)))
