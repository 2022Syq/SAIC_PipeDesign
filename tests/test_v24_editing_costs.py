import copy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from test_pipe_ui import straight_pipe, curved_hose_pipe, open_model
from pipe_config import RunConfig
from pipe_ui.editing import (apply_waypoints, waypoint_report, optimize_route, bounded_deviation,
                             edit_settings, _optimization_stages)
from pipe_ui.engineering import edit_route, refresh_route, hose_entry
from pipe_ui.geometry import RouteCurve
from pipe_ui.costing import build_costs, default_prices, export_xlsx, route_version, validate_prices


def test_multiple_points_keep_xyz_targets_and_previous_waypoint_after_reopen():
    pipe,route=straight_pipe()
    before=copy.deepcopy(route)
    changed=edit_route(route,pipe,{"kind":"batch","points":[
        {"id":"first","station":130,"point":[133,6,4]},
        {"id":"second","station":260,"point":[262,-4,3]}],
        "settings":{"influence_mm":90}})
    assert route==before
    assert waypoint_report(changed)["valid"]
    assert changed["segments"][0]==RouteCurve(route["segments"]).clip(0,40)[0]
    np.testing.assert_allclose(changed["segments"][-1]["end"],route["segments"][-1]["end"])
    reopened=json.loads(json.dumps(changed))
    second=reopened["editor_waypoints"][1]
    updated=edit_route(reopened,pipe,{"kind":"batch","points":[{**second,"point":[262,-2,5]}]})
    assert len(updated["editor_waypoints"])==2
    assert updated["editor_waypoints"][0]["point"]==[133,6,4]
    assert waypoint_report(updated)["valid"]


def test_delete_waypoint_does_not_change_geometry_and_guardian_is_protected():
    pipe,route=straight_pipe(guardian=True)
    with pytest.raises(ValueError,match="挂点"):
        apply_waypoints(route,pipe,{"points":[{"station":300,"point":[300,5,0]}]})
    result=apply_waypoints(route,pipe,{"points":[{"id":"p","station":130,"point":[130,3,0]}]})
    deleted=apply_waypoints(result,pipe,{"remove_ids":["p"],"points":[]})
    assert deleted["segments"]==result["segments"]
    assert deleted["editor_waypoints"]==[]


def test_waypoint_tolerance_and_order_are_checked_against_real_arcs():
    route={"segments":[dict(type="arc",center=[0,0,0],radius=100,angle_deg=90,start=[100,0,0],end=[0,100,0])],
        "editor_waypoints":[dict(id="p",point=[101.5,0,0])],"edit_settings":{"tolerance_mm":1}}
    assert not waypoint_report(route)["valid"]
    route["edit_settings"]["tolerance_mm"]=2
    assert waypoint_report(route)["valid"]
    route["editor_waypoints"]=[dict(id="a",point=[0,100,0]),dict(id="b",point=[100,0,0])]
    assert not waypoint_report(route)["valid"]


def test_waypoint_tolerance_default_and_optimizer_relaxation_stages():
    assert edit_settings()["tolerance_mm"] == 0.1
    stages = _optimization_stages(edit_settings(), 600.)
    assert stages == [
        {"tolerance_mm": 0.1, "max_deviation_mm": 10., "influence_mm": 200.},
        {"tolerance_mm": 0.5, "max_deviation_mm": 15., "influence_mm": 400.},
        {"tolerance_mm": 1., "max_deviation_mm": 25., "influence_mm": 600.},
        {"tolerance_mm": 2., "max_deviation_mm": 40., "influence_mm": 600.},
        {"tolerance_mm": 5., "max_deviation_mm": 40., "influence_mm": 600.},
    ]
@pytest.mark.parametrize("offset,influence", [(10,100),(3,60)])
def test_local_optimizer_success_cancel_and_fixed_outside(offset,influence):
    pipe,route=straight_pipe()
    model=open_model()
    changed=edit_route(route,pipe,{"kind":"batch","points":[{"id":"p","station":150,"point":[150,offset,0]}],
        "settings":{"influence_mm":influence}},model)
    original=copy.deepcopy(changed)
    with pytest.raises(ValueError,match="取消"):
        optimize_route(changed,pipe,model,[changed],RunConfig((pipe,)),{},lambda:True,lambda _:None)
    assert changed==original
    result=optimize_route(changed,pipe,model,[changed],RunConfig((pipe,)),{"influence_mm":influence,"tolerance_mm":1},lambda:False,lambda _:None)
    assert result["formal_valid"] and result["exportable"]
    assert waypoint_report(result)["valid"]
    assert result["optimization_report"]["after_bends"] < result["optimization_report"]["before_bends"]
    report=result["optimization_report"]
    assert report["requested_settings"]["tolerance_mm"] == 1
    assert report["effective_settings"]["tolerance_mm"] >= 1
    assert report["path_issues_after"] <= report["path_issues_before"]
    assert report["all_warnings_after_count"] <= report["all_warnings_before_count"]
    assert report["constraint_warnings_after"] == (
        len(result["constraint_report"]["warnings"])+len(result["constraint_report"]["hard_failures"]))
    before_curve=RouteCurve(changed["segments"])
    low,high=result["optimization_report"]["source_intervals_mm"][0]
    if offset==3:
        applied_low,applied_high=changed["editor_edit"]["intervals_mm"][0]
        assert low <= applied_low+1e-6 and high >= applied_high-1e-6
        assert high-low > applied_high-applied_low+1e-6
    assert result["segments"][:len(before_curve.clip(0,low))]==before_curve.clip(0,low)
    assert result["segments"][-len(before_curve.clip(high,before_curve.length)):]==before_curve.clip(high,before_curve.length)


def test_optimizer_never_relaxes_environment_hard_conflicts(monkeypatch):
    import pipe_ui.engineering as engineering
    pipe,route=straight_pipe()
    model=open_model()
    changed=edit_route(route,pipe,{"kind":"batch","points":[
        {"id":"p","station":150,"point":[150,3,0]}]},model)
    original=copy.deepcopy(changed)
    refresh=engineering.refresh_route
    def conflicting_refresh(*args,**kwargs):
        candidate=refresh(*args,**kwargs)
        candidate["hard_conflicts"]=[{"segment_index":0}]
        return candidate
    monkeypatch.setattr(engineering,"refresh_route",conflicting_refresh)
    with pytest.raises(ValueError,match="环境或管间冲突"):
        optimize_route(changed,pipe,model,[changed],RunConfig((pipe,)),{},lambda:False,lambda _:None)
    assert changed==original


def test_deviation_limit_checks_both_directions():
    a=RouteCurve([dict(type="line",start=[0,0,0],end=[100,0,0])])
    b=RouteCurve([dict(type="line",start=[0,11,0],end=[100,11,0])])
    assert not bounded_deviation(a,b,10)[0]
    assert bounded_deviation(a,b,12)[0]


def test_costs_use_exact_nonoverlapping_components_and_immutable_price_snapshot(tmp_path):
    pipe,route=straight_pipe()
    prices=default_prices()
    prices["quantities"]={"A":{"weld":0,"assembly":2}}
    report=build_costs([route],RunConfig((pipe,)),prices)
    assert sum(r["length_mm"] for r in report["materials"])==pytest.approx(600)
    assert sum(r["length_mm"] for r in report["materials"] if r["kind"]=="aluminum")==440
    assert report["total"]==33.42
    prices["rows"][0]["price"]=999
    assert report["price_snapshot"]["rows"][0]["price"]==18
    assert report["price_version"]!=build_costs([route],RunConfig((pipe,)),prices)["price_version"]
    export_xlsx(report,tmp_path/"costs.xlsx")
    from openpyxl import load_workbook
    book=load_workbook(tmp_path/"costs.xlsx",data_only=False)
    assert book.sheetnames==["材料参数表","成本明细","汇总"]
    assert book["材料参数表"].max_row==7


def test_missing_price_quantity_and_formula_like_labels(tmp_path):
    pipe,route=straight_pipe()
    prices=default_prices();prices["rows"][0]["price"]=None;prices["rows"][0]["label"]="=1+1"
    report=build_costs([route],RunConfig((pipe,)),prices)
    assert report["total"] is None
    assert any(r["status"]=="待定价" for r in report["details"])
    export_xlsx(report,tmp_path/"costs.xlsx")
    from openpyxl import load_workbook
    ws=load_workbook(tmp_path/"costs.xlsx")["成本明细"]
    assert ws["D3"].data_type=="s"
    prices["rows"][0]["unit"]="件"
    with pytest.raises(ValueError):validate_prices(prices)


def test_legacy_short_hose_viewable_but_v3_conversion_rejects_it():
    pipe,route=straight_pipe()
    # Legacy viewing is handled by Workbench without reconstruction; attempting
    # v3 conversion must not inherit that old 30 mm geometry as acceptable.
    legacy_route={"pipe_id":"A","segments":[dict(type="line",start=[0,0,0],end=[600,0,0])]}
    legacy={**hose_entry(route,pipe),"min_length_mm":30,"hose_length_mm":30}
    before=copy.deepcopy(legacy_route)
    with pytest.raises(ValueError,match="真实弧长.*100"):
        refresh_route(legacy_route,pipe,legacy,open_model())
    assert legacy_route==before


def test_upstream_edit_keeps_downstream_hose_boundaries_and_updates_stations():
    model=open_model()
    pipe,route=straight_pipe(model=model)
    # Keep a positional point after the hose: it must follow the new arc-length
    # coordinate while its physical position and the hose itself stay fixed.
    route["editor_waypoints"]=[dict(id="after_hose",station=550.,point=[550.,0.,0.])]
    before_hose=next(c for c in route["component_segments"] if c["kind"]=="hose")
    changed=edit_route(route,pipe,{"kind":"batch","points":[dict(id="upstream",station=150.,point=[150.,10.,0.])],
                                  "settings":{"influence_mm":100.}},model)
    after_hose=next(c for c in changed["component_segments"] if c["kind"]=="hose")
    length_change=changed["engineered_length"]-route["engineered_length"]
    assert length_change>1.
    assert after_hose["segments"]==before_hose["segments"]
    assert after_hose["start_s"]==pytest.approx(before_hose["start_s"]+length_change)
    assert after_hose["end_s"]==pytest.approx(before_hose["end_s"]+length_change)
    point=next(p for p in changed["editor_waypoints"] if p["id"]=="after_hose")
    assert point["station"]==pytest.approx(550.+length_change)
    assert point["point"]==[550.,0.,0.]
    assert changed["ui_environment_checked"] and not changed.get("hard_conflicts")
    reopened=refresh_route(changed,pipe,hose_entry(changed,pipe),model)
    assert next(c for c in reopened["component_segments"] if c["kind"]=="hose")["segments"]==before_hose["segments"]


def test_real_spline_counts_once_in_parameters_and_zero_metal_bend_fees():
    from pipe_ui.engineering import parameter_rows
    pipe,route=curved_hose_pipe(open_model())
    assert route["formal_valid"] and route["exportable"]
    hose=next(c for c in route["component_segments"] if c["kind"]=="hose")
    assert len(hose["segments"])==1 and hose["segments"][0]["type"]=="spline"
    assert not hose["spline_report"]["is_straight"]
    count=next(r for r in parameter_rows(pipe,route) if r["label"]=="弯曲数量（含胶管）")
    assert count["actual"]==1
    costs=build_costs([route],RunConfig((pipe,)),default_prices())
    assert next(item for item in costs["details"] if item["key"]=="bend")["quantity"]==0
    assert next(item for item in costs["materials"] if item["kind"]=="hose")["length_mm"]==pytest.approx(hose["length_mm"])


def test_catia_save_does_not_close_same_name_in_another_folder(tmp_path):
    from main4 import close_existing_document_for_path
    closed=[]
    doc=SimpleNamespace(FullName=str(tmp_path/"old"/"PIPE_01.CATPart"),Name="PIPE_01.CATPart",Saved=True,Close=lambda:closed.append(True))
    catia=SimpleNamespace(Documents=SimpleNamespace(Count=1,Item=lambda _:doc))
    close_existing_document_for_path(catia,tmp_path/"new"/"PIPE_01.CATPart")
    assert not closed
    doc.Saved=False
    with pytest.raises(ValueError,match="未保存"):
        close_existing_document_for_path(catia,Path(doc.FullName))
    assert not closed
