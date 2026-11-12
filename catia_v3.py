"""Native CATIA v3 construction and exact control-net readback.

CATIA's two-point ``Cubic`` HybridShapeSpline is a degree-five natural
Hermite curve. The mapping below was checked on R2020 using IGES type 126
control nets, including unequal tensions, straight and spatial examples.
"""
from __future__ import annotations

import math
from pathlib import Path


def _unit(vector):
    length = math.sqrt(sum(float(x) ** 2 for x in vector))
    if not math.isfinite(length) or length <= 1e-12:
        raise ValueError("CATIA Spline requires a nonzero finite tangent")
    return [float(x) / length for x in vector]


def native_quintic_controls(start, end, start_tangent, end_tangent, tensions):
    length = math.dist(start, end)
    if not math.isfinite(length) or length <= 1e-9:
        raise ValueError("CATIA Spline endpoints must be distinct")
    if len(tensions) != 2 or any(not math.isfinite(float(t)) or float(t) <= 0 for t in tensions):
        raise ValueError("CATIA Spline tensions must be finite and positive")
    d0 = [length * float(tensions[0]) * x for x in _unit(start_tangent)]
    d1 = [length * float(tensions[1]) * x for x in _unit(end_tangent)]
    return [list(start), [start[i] + d0[i] / 5 for i in range(3)],
            [(3 * start[i] + end[i]) / 4 + (9 * d0[i] - 3 * d1[i]) / 40 for i in range(3)],
            [(start[i] + 3 * end[i]) / 4 + (3 * d0[i] - 9 * d1[i]) / 40 for i in range(3)],
            [end[i] - d1[i] / 5 for i in range(3)], list(end)]


def native_spline_definition(segment):
    """Reject arbitrary splines that this CATIA constructor cannot reproduce."""
    poles = segment.get("control_points") or []
    if segment.get("type") != "spline" or int(segment.get("degree", 0)) != 5 or len(poles) != 6:
        raise ValueError("v3 CATIA export requires the exact native degree-five Spline")
    if any(len(p) != 3 or any(not math.isfinite(float(x)) for x in p) for p in poles):
        raise ValueError("CATIA Spline control points must be finite 3D coordinates")
    if any(math.dist(segment.get(key, []), point) > 1e-9 for key,point in (("start",poles[0]),("end",poles[-1]))):
        raise ValueError("CATIA Spline endpoints disagree with its control net")
    if segment.get("knots") != [0., 1.] or segment.get("multiplicities") != [6, 6]:
        raise ValueError("CATIA Spline requires a clamped single-span Bernstein basis")
    if segment.get("weights") is not None and segment["weights"] != [1.] * 6:
        raise ValueError("CATIA native Spline construction requires polynomial weights")
    ta = _unit([poles[1][i] - poles[0][i] for i in range(3)])
    tb = _unit([poles[-1][i] - poles[-2][i] for i in range(3)])
    length = math.dist(poles[0], poles[-1])
    tensions = segment.get("catia_tensions") or [5 * math.dist(poles[0], poles[1]) / length,
                                                5 * math.dist(poles[-2], poles[-1]) / length]
    expected = native_quintic_controls(poles[0], poles[-1], ta, tb, tensions)
    if max(math.dist(a, b) for a, b in zip(expected, poles)) > 1e-7:
        raise ValueError("Spline control net does not match the native CATIA construction")
    return poles[0], poles[-1], ta, tb, tensions


def create_native_spline(factory, part, nodes_body, curve_body, segment, name):
    start, end, ta, tb, tensions = native_spline_definition(segment)
    points = []
    for i, coords in enumerate((start, end)):
        point = factory.AddNewPointCoord(*map(float, coords))
        point.Name = f"{name}_P{i + 1}"
        nodes_body.AppendHybridShape(point)
        part.UpdateObject(point)
        points.append(point)
    spline = factory.AddNewSpline()
    spline.SetSplineType(0)
    spline.SetClosing(0)
    for point, tangent, tension in zip(points, (ta, tb), tensions):
        direction = factory.AddNewDirectionByCoord(*map(float, tangent))
        # None is an actual null COM dispatch. A VARIANT wrapper is rejected
        # by the generated CATIA method signature on pywin32.
        spline.AddPointWithConstraintExplicit(part.CreateReferenceFromObject(point),
                                             direction, float(tension), 1, None, 0.0)
    plane_data = segment.get("plane")
    if plane_data:
        normal = _unit(plane_data["normal"])
        distance = sum(a*b for a,b in zip(normal, plane_data["origin"]))
        plane = factory.AddNewPlaneEquation(*normal, distance)
        plane.Name = f"{name}_support_plane"
        nodes_body.AppendHybridShape(plane)
        part.UpdateObject(plane)
        spline.SetSupport(part.CreateReferenceFromObject(plane))
    spline.Name = str(name)
    curve_body.AppendHybridShape(spline)
    part.UpdateObject(spline)
    actual_type = spline._oleobj_.GetTypeInfo().GetDocumentation(-1)[0]
    if actual_type != "HybridShapeSpline" or int(spline.GetNbControlPoint()) != 2:
        raise RuntimeError("CATIA did not create the required native HybridShapeSpline")
    return spline


def read_iges_polynomial_curves(path):
    """Read IGES 126 polynomial B-splines without an approximation/import fit."""
    entities = {}
    lines = Path(path).read_text(encoding="ascii", errors="strict").splitlines()
    for line in lines:
        if line[72:73] == "P":
            entities.setdefault(int(line[64:72]), []).append(line[:64])
    curves = []
    for entity, chunks in entities.items():
        raw = "".join(chunks).strip()
        if not raw.startswith("126,"):
            continue
        fields = raw.rstrip(";").split(",")
        number = lambda value: float(value.replace("D", "E"))
        count, degree = int(fields[1]) + 1, int(fields[2])
        knot_count = count + degree + 1
        knots = [number(v) for v in fields[7:7 + knot_count]]
        offset = 7 + knot_count
        weights = [number(v) for v in fields[offset:offset + count]]
        offset += count
        poles = [[number(fields[offset + 3 * i + j]) for j in range(3)] for i in range(count)]
        if any(w != 1.0 for w in weights):
            raise ValueError("CATIA native Spline readback unexpectedly contains rational weights")
        curves.append({"entity": entity, "degree": degree, "knots": knots,
                       "control_points": poles, "weights": weights,
                       # R2020 writes ten significant decimal digits. Include
                       # that serialization uncertainty in the delivery budget.
                       "rounding_bound_mm": math.sqrt(3) * .5 * 10 ** (
                           math.floor(math.log10(max(1., max(abs(v) for p in poles for v in p)))) - 9)})
    return curves


def audit_native_readback(path, named_segments, *, control_tolerance_mm=2e-5):
    """Match the complete degree/knot/control net, bounding derivatives as well.

    No sampling or importer refitting is used. Degree-five clamped one-span
    knots define exactly the Bernstein basis on [0,1]. Control-net differences
    bound C, C' and C'' uniformly by convex-hull inclusion.
    """
    curves = read_iges_polynomial_curves(path)
    used = set()
    reports = []
    for name, segment in named_segments:
        native_spline_definition(segment)
        expected = segment["control_points"]
        matches = []
        for index, curve in enumerate(curves):
            if index in used or curve["degree"] != 5 or len(curve["control_points"]) != 6:
                continue
            knots = curve["knots"]
            if len(knots) != 12 or knots[0] >= knots[-1] or any(k != knots[0] for k in knots[:6]) or any(k != knots[-1] for k in knots[6:]):
                continue
            errors = [[a[j] - b[j] for j in range(3)] for a, b in zip(curve["control_points"], expected)]
            bound = max(math.sqrt(sum(x * x for x in p)) for p in errors)
            if bound <= control_tolerance_mm:
                matches.append((bound, index, errors))
        if not matches:
            raise RuntimeError(f"CATIA native Spline exact control-net readback failed: {name}")
        bound, index, errors = min(matches)
        used.add(index)
        d1 = [[5 * (b[j] - a[j]) for j in range(3)] for a, b in zip(errors, errors[1:])]
        d2 = [[4 * (b[j] - a[j]) for j in range(3)] for a, b in zip(d1, d1[1:])]
        reports.append({"feature": name, "feature_type": "HybridShapeSpline", "valid": True,
                        "method": "native_definition_and_IGES126_complete_control_net",
                        "degree": 5, "entity": curves[index]["entity"],
                        "position_error_bound_mm": bound + curves[index]["rounding_bound_mm"],
                        "serialization_rounding_bound_mm": curves[index]["rounding_bound_mm"],
                        "derivative_error_bound_mm_per_u": max(math.sqrt(sum(x*x for x in p)) for p in d1) + 10*curves[index]["rounding_bound_mm"],
                        "second_derivative_error_bound_mm_per_u2": max(math.sqrt(sum(x*x for x in p)) for p in d2) + 80*curves[index]["rounding_bound_mm"],
                        "readback_control_points": curves[index]["control_points"]})
    return reports


def curvature_with_control_uncertainty(segment, outer_diameter, control_error_mm):
    """Inflate a continuous curvature certificate by control serialization error."""
    from hose_spline import curvature_report
    report = curvature_report(segment, outer_diameter)
    if not report["valid"]:
        return report
    controls = segment["control_points"]
    chord = _unit([controls[-1][j]-controls[0][j] for j in range(3)])
    velocity = [[5*(b[j]-a[j]) for j in range(3)] for a,b in zip(controls,controls[1:])]
    acceleration = [[4*(b[j]-a[j]) for j in range(3)] for a,b in zip(velocity,velocity[1:])]
    minimum_speed = min(sum(v[j]*chord[j] for j in range(3)) for v in velocity)
    maximum_speed = max(math.sqrt(sum(x*x for x in v)) for v in velocity)
    maximum_acceleration = max(math.sqrt(sum(x*x for x in a)) for a in acceleration)
    e1, e2 = 10*control_error_mm, 80*control_error_mm
    if minimum_speed <= e1:
        return {**report, "valid": False, "failure_reason": "原生曲线读回误差下无法证明曲率与正则性"}
    upper = (report["maximum_curvature_upper"] / (1-e1/minimum_speed)**3
             + (maximum_speed*e2 + maximum_acceleration*e1 + e1*e2)/(minimum_speed-e1)**3)
    return {**report, "valid": upper < 1/(3*outer_diameter),
            "maximum_curvature_upper": upper,
            "minimum_radius_lower_bound_mm": 1/upper if upper else None,
            "method": "Bernstein_curvature_with_IGES_control_roundoff_bound",
            "control_roundoff_bound_mm": control_error_mm}


def component_dimensions(component, route=None):
    import settings
    route = route or {}
    spec_id = component.get("spec_id") or route.get("core_spec") or route.get("active_pipe_spec")
    spec = settings.PIPE_SPECS.get(str(spec_id), {})
    values = {}
    for key in ("outer_diameter", "inner_diameter", "wall_thickness"):
        value = component.get(key, component.get(f"{key}_mm", spec.get(key)))
        if key == "outer_diameter" and value is None and component.get("outer_radius") is not None:
            value = 2 * float(component["outer_radius"])
        try:
            values[key] = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"CATIA hollow component requires {key}: {component.get('kind', 'pipe')}") from exc
    od, inner, wall = (values[k] for k in ("outer_diameter", "inner_diameter", "wall_thickness"))
    if any(not math.isfinite(x) for x in (od, inner, wall)) or not od > inner > 0 or wall <= 0 or abs(od - inner - 2 * wall) > 1e-6:
        raise ValueError("CATIA hollow dimensions must satisfy OD > ID > 0 and OD - ID = 2t")
    if component.get("outer_radius") is not None:
        radius = float(component["outer_radius"])
        if not math.isfinite(radius) or abs(2 * radius - od) > 1e-6:
            raise ValueError("CATIA component outer radius conflicts with its outer diameter")
    return values


def create_hollow_rib(part, center_curve, start, tangent, dimensions, name):
    """An annular sketch + PartDesign Rib creates a real through bore."""
    normal = _unit(tangent)
    helper = min(([1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                 key=lambda axis: abs(sum(a*b for a, b in zip(axis, normal))))
    cross = lambda a,b: [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
    u = _unit(cross(helper, normal))
    v = cross(normal, u)
    body = part.Bodies.Add()
    body.Name = f"{name}_hollow"
    part.InWorkObject = body
    plane = part.HybridShapeFactory.AddNewPlaneEquation(*normal, sum(a*b for a,b in zip(normal, start)))
    plane.Name = f"{name}_normal_plane"
    body.InsertHybridShape(plane)
    part.UpdateObject(plane)
    sketch = body.Sketches.Add(part.CreateReferenceFromObject(plane))
    sketch.Name = f"{name}_annular_profile"
    sketch.SetAbsoluteAxisData(tuple(map(float, list(start) + u + v)))
    factory = sketch.OpenEdition()
    factory.CreateClosedCircle(0., 0., dimensions["outer_diameter"] / 2)
    factory.CreateClosedCircle(0., 0., dimensions["inner_diameter"] / 2)
    sketch.CloseEdition()
    part.UpdateObject(sketch)
    rib = part.ShapeFactory.AddNewRibFromRef(part.CreateReferenceFromObject(sketch),
                                          part.CreateReferenceFromObject(center_curve))
    rib.Name = f"{name}_annular_rib"
    part.UpdateObject(rib)
    part.Update()
    return body, rib, sketch


def measure_hollow_body(document, part, body, curve, dimensions):
    spa = document.GetWorkbench("SPAWorkbench")
    volume = float(spa.GetMeasurable(part.CreateReferenceFromObject(body)).Volume) * 1e9
    length = float(spa.GetMeasurable(part.CreateReferenceFromObject(curve)).Length)
    expected = math.pi * (dimensions["outer_diameter"]**2 - dimensions["inner_diameter"]**2) / 4 * length
    relative_error = abs(volume - expected) / expected if expected > 0 else math.inf
    if not math.isfinite(volume) or volume <= 0 or relative_error > 1e-3:
        raise RuntimeError(f"CATIA hollow body volume mismatch: measured {volume}, expected {expected}")
    return {"body": str(body.Name), "valid": True, "volume_mm3": volume,
            "expected_annular_volume_mm3": expected, "relative_volume_error": relative_error,
            "native_length_mm": length, **dimensions,
            "construction": "PartDesign_Rib_with_two_concentric_closed_profile_circles"}
