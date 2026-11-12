import copy
import math

import pytest

from catia_v3 import (component_dimensions, native_spline_definition,
                      audit_native_readback, curvature_with_control_uncertainty)
from hose_spline import catia_quintic, fit_planar_hose
from main4 import create_catia_part, validate_catia_route_geometry, sleeve_back_reports


def valid_route():
    arc = {"type": "arc", "start": [0, 0, 0], "end": [100, 100, 0],
           "center": [0, 100, 0], "radius": 100., "angle_deg": 90.}
    spline, _ = fit_planar_hose([arc], 15.)
    line = lambda a,b: {"type": "line", "start": a, "end": b}
    pieces = [("aluminum", line([-80, 0, 0], [-30, 0, 0])),
              ("sleeve", line([-30, 0, 0], [0, 0, 0])), ("hose", spline),
              ("sleeve", line([100, 100, 0], [100, 130, 0])),
              ("aluminum", line([100, 130, 0], [100, 180, 0]))]
    components = [{"kind": kind, "spec_id": "metal_9" if kind=="aluminum" else "hose_8DE3", "segments": [s]} for kind,s in pieces]
    return {"name": "v3", "constraint_version": "v3", "segments": [s for _,s in pieces],
            "component_segments": components, "ui_environment_checked": True}


def test_native_mapping_matches_real_r2020_control_net():
    spline = catia_quintic([10,20,30], [140,70,30], [1,.3,0], [.2,1,0], (.8,1.4))
    # Exact IGES 126 controls emitted by the real R2020 native feature.
    observed = [[10,20,30], [31.34556224,26.40366867,30],
                [63.64559676,25.36332345,30], [106.9001036,16.87896433,30],
                [132.3515713,31.75785651,30], [140,70,30]]
    assert max(math.dist(a,b) for a,b in zip(spline["control_points"], observed)) < 5e-8
    native_spline_definition(spline)
    spline["control_points"][2][0] += .1
    with pytest.raises(ValueError, match="control net"):
        native_spline_definition(spline)


def test_v3_export_independently_checks_native_hose_and_immutable_reference():
    route = valid_route()
    validate_catia_route_geometry(route)
    route["segments"][2].pop("reference_segments")
    with pytest.raises(ValueError, match="基准几何"):
        validate_catia_route_geometry(route)


def test_v3_export_rejects_unchecked_environment_even_when_warnings_allowed(tmp_path):
    route = valid_route()
    route.pop("ui_environment_checked")
    with pytest.raises(ValueError, match="environment validation"):
        create_catia_part(route, tmp_path/"not_created.CATPart", 4.5, False, False,
                          allow_constraint_warnings=True)
    assert not (tmp_path/"not_created.CATPart").exists()


def test_v3_obsolete_hose_radius_overrides_cannot_change_export_rule():
    route = valid_route()
    route["engineering_parameters"] = {"hose_bend_radius_minimum": 1000.}
    route["component_segments"][2]["minimum_bend_radius_mm"] = float("nan")
    validate_catia_route_geometry(route)


def test_hollow_dimensions_use_actual_components_and_reject_conflicting_entries():
    component = {"spec_id": "hose_8DE3", "outer_diameter": 16.,
                 "inner_diameter": 9.4, "wall_thickness": 3.3, "outer_radius": 8.}
    assert component_dimensions(component)["outer_diameter"] == 16.
    component["wall_thickness"] = 3.
    with pytest.raises(ValueError, match="OD - ID"):
        component_dimensions(component)


def test_export_rejects_component_geometry_and_dimension_snapshot_mismatches():
    route = valid_route()
    route["component_segments"] = copy.deepcopy(route["component_segments"])
    route["component_segments"][0]["segments"][0]["start"][0] -= 1
    with pytest.raises(ValueError,match="geometry disagree"):
        validate_catia_route_geometry(route)


@pytest.mark.parametrize("tolerance", [.09, 2.01, float("nan"), float("inf")])
def test_export_rejects_invalid_saved_fit_tolerances(tolerance):
    route = valid_route()
    route["segments"][2]["fit_report"]["tolerance_mm"] = tolerance
    with pytest.raises(ValueError,match="0.1.*2"):
        validate_catia_route_geometry(route)


def test_export_rejects_nonfinite_overrides_and_wrong_configured_lengths():
    route = valid_route()
    route["engineering_parameters"]={"hose_outer_diameter":float("nan")}
    with pytest.raises(ValueError,match="finite engineering override"):
        validate_catia_route_geometry(route)
    route = valid_route()
    route["pipe_segments"]=[{"cover_spec":"hose_8DE3","min_length_mm":180.,"sleeve_length_mm":30.}]
    with pytest.raises(ValueError,match="180"):
        validate_catia_route_geometry(route)
    route["pipe_segments"][0]["min_length_mm"]=100.
    route["pipe_segments"][0]["sleeve_length_mm"]=35.
    with pytest.raises(ValueError,match="铝套实际长度"):
        validate_catia_route_geometry(route)
    route = valid_route()
    route["engineering_parameters"]={"hose_outer_diameter":16.}
    with pytest.raises(ValueError,match="engineering override"):
        validate_catia_route_geometry(route)


def test_export_measures_sleeve_back_from_metal_not_saved_reports():
    route = valid_route()
    route["segments"][0]["start"] = [-40,0,0]
    route["component_segments"][1]["back_length"] = 1000.
    route["constraint_report"]={"valid":True,"hard_failures":[]}
    with pytest.raises(ValueError,match="实际直线 10.*极限 15"):
        validate_catia_route_geometry(route)
    route["segments"][0]["start"] = [-45,0,0]
    validate_catia_route_geometry(route)
    assert sleeve_back_reports(route)[0]["status"]=="warning"
    route["segments"][0]["start"] = [-44.9999999,0,0]
    validate_catia_route_geometry(route)  # inclusive SAAA extreme, numerical precision only
    route["engineering_parameters"]={"sleeve_back_minimum":18.,"sleeve_back_recommended":20.}
    with pytest.raises(ValueError,match="极限 18"):
        validate_catia_route_geometry(route)


def _iges(path, controls):
    fields = [126,5,5,0,0,1,0] + [0]*6 + [1]*6 + [1]*6
    fields += [float(x) for p in controls for x in p] + [0,1,0,0,1,0,0]
    raw = ",".join(str(x) for x in fields) + ";"
    lines = [f"{raw[i:i+64]:<64}{7:8d}P{index:7d}" for index,i in enumerate(range(0,len(raw),64),1)]
    path.write_text("\n".join(lines),encoding="ascii")


def test_readback_checks_all_control_points_not_only_endpoints(tmp_path):
    spline = catia_quintic([0,0,0],[100,100,0],[1,0,0],[0,1,0])
    path = tmp_path/"native.igs"
    _iges(path,spline["control_points"])
    assert audit_native_readback(path,[("NativeSpline",spline)])[0]["valid"]
    wrong = copy.deepcopy(spline["control_points"])
    wrong[2][1] += .02
    _iges(path,wrong)
    with pytest.raises(RuntimeError,match="control-net"):
        audit_native_readback(path,[("NativeSpline",spline)])


def test_readback_curvature_uncertainty_is_not_silently_discarded():
    spline = valid_route()["segments"][2]
    assert curvature_with_control_uncertainty(spline,15.,1e-7)["valid"]
    assert not curvature_with_control_uncertainty(spline,15.,100.)["valid"]


@pytest.mark.parametrize("angle,allowed", [(4.99,False),(5.,True),(7.37,True),(10.,True)])
def test_export_preserves_metal_angle_extreme_and_warning_boundary(angle,allowed):
    radians=math.radians(angle)
    arc={"type":"arc","start":[50.,0,0],"end":[50*math.cos(radians),50*math.sin(radians),0],
         "center":[0,0,0],"radius":50.,"angle_deg":angle}
    route={"name":"metal","core_spec":"metal_9","segments":[arc]}
    if allowed:
        validate_catia_route_geometry(route)
    else:
        with pytest.raises(ValueError,match="below 5"):
            validate_catia_route_geometry(route)
