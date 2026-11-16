"""Native feature checks complement, rather than replace, real CATIA probes."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from catia_v3 import create_native_connect, validate_native_connect
from hose_spline import catia_quintic


def native_objects(feature_type="HybridShapeConnect"):
    left = SimpleNamespace(Name="PIPE_01_sleeve_02_centerline")
    right = SimpleNamespace(Name="PIPE_01_sleeve_04_centerline")
    part = Mock()
    part.CreateReferenceFromObject.side_effect = lambda obj: SimpleNamespace(DisplayName="ref:"+obj.Name)
    curve = SimpleNamespace(Name="PIPE_01_hose_ConnectCurve", FirstContinuity=1,
                            SecondContinuity=1, FirstOrientation=1, SecondOrientation=1,
                            Trim=False, ConnectType=0,
                            FirstCurve=part.CreateReferenceFromObject(left),
                            SecondCurve=part.CreateReferenceFromObject(right), _oleobj_=Mock())
    curve._oleobj_.GetTypeInfo.return_value.GetDocumentation.return_value = (feature_type,)
    return part, curve, left, right


def test_native_validation_reports_real_type_and_sleeve_dependencies():
    part, curve, left, right = native_objects()
    report = validate_native_connect(part,curve,left,right)
    assert report["feature_type"] == "HybridShapeConnect"
    assert report["continuity"] == [1,1]
    assert report["orientations"] == [1,1]
    assert report["trim"] is False
    assert report["sleeve_references"] == ["ref:"+left.Name,"ref:"+right.Name]


@pytest.mark.parametrize("feature_type", ["HybridShapeSpline", "HybridShapeAssemble", "HybridShapeLinePtPt"])
def test_native_validation_rejects_other_types_even_with_connect_name(feature_type):
    part, curve, left, right = native_objects(feature_type)
    with pytest.raises(RuntimeError):
        validate_native_connect(part,curve,left,right)


@pytest.mark.parametrize("property_name,value", [
    ("FirstContinuity",0), ("SecondContinuity",0),
    ("FirstContinuity",2), ("SecondContinuity",2),
    ("FirstOrientation",-1), ("SecondOrientation",-1),
    ("Trim",True), ("ConnectType",1),
])
def test_native_validation_rejects_changed_feature_settings(property_name,value):
    part, curve, left, right = native_objects()
    setattr(curve,property_name,value)
    with pytest.raises(RuntimeError):
        validate_native_connect(part,curve,left,right)


@pytest.mark.parametrize("property_name", ["FirstCurve","SecondCurve"])
def test_native_validation_rejects_unrelated_sleeve_reference(property_name):
    part, curve, left, right = native_objects()
    setattr(curve,property_name,SimpleNamespace(DisplayName="ref:unrelated_line"))
    with pytest.raises(RuntimeError):
        validate_native_connect(part,curve,left,right)


def test_creation_attaches_to_inner_sleeve_endpoints_with_g1_without_trim():
    part, curve, left, right = native_objects()
    factory = Mock()
    points = [SimpleNamespace(Name="first_point"),SimpleNamespace(Name="second_point")]
    factory.AddNewPointOnCurveFromPercent.side_effect = points
    factory.AddNewConnect.return_value = curve
    nodes, curves = Mock(), Mock()
    segment = catia_quintic([0,0,0],[100,100,0],[1,0,0],[0,1,0],(.8,1.4))
    created = create_native_connect(factory,part,nodes,curves,segment,"Hose_ConnectCurve",left,right)
    assert created is curve
    point_calls = factory.AddNewPointOnCurveFromPercent.call_args_list
    assert len(point_calls) == 2
    assert [(call.args[0].DisplayName,call.args[1],call.args[2]) for call in point_calls] == [
        ("ref:"+left.Name,1.,False), ("ref:"+right.Name,0.,False)]
    args = factory.AddNewConnect.call_args.args
    assert args[0].DisplayName == "ref:"+left.Name
    assert args[1].DisplayName == "ref:"+points[0].Name
    assert args[2:5] == (1,1,.8)
    assert args[5].DisplayName == "ref:"+right.Name
    assert args[6].DisplayName == "ref:"+points[1].Name
    assert args[7:10] == (1,1,1.4)
    assert args[10] is False
    factory.AddNewSpline.assert_not_called()
    factory.AddNewJoin.assert_not_called()
    curves.AppendHybridShape.assert_called_once_with(curve)


def test_creation_failure_never_falls_back_to_spline_or_join():
    part, _, left, right = native_objects()
    factory = Mock()
    factory.AddNewPointOnCurveFromPercent.side_effect = [SimpleNamespace(Name="p1"),SimpleNamespace(Name="p2")]
    factory.AddNewConnect.side_effect = RuntimeError("CATIA rejected connection")
    segment = catia_quintic([0,0,0],[100,100,0],[1,0,0],[0,1,0])
    with pytest.raises(RuntimeError,match="CATIA rejected connection"):
        create_native_connect(factory,part,Mock(),Mock(),segment,"Hose_ConnectCurve",left,right)
    factory.AddNewSpline.assert_not_called()
    factory.AddNewJoin.assert_not_called()


@pytest.mark.parametrize("feature_type", ["HybridShapeSpline","HybridShapeAssemble"])
def test_creation_rejects_wrong_native_type_before_returning(feature_type):
    part, curve, left, right = native_objects(feature_type)
    factory = Mock()
    factory.AddNewPointOnCurveFromPercent.side_effect = [SimpleNamespace(Name="p1"),SimpleNamespace(Name="p2")]
    factory.AddNewConnect.return_value = curve
    segment = catia_quintic([0,0,0],[100,100,0],[1,0,0],[0,1,0])
    with pytest.raises(RuntimeError):
        create_native_connect(factory,part,Mock(),Mock(),segment,"Hose_ConnectCurve",left,right)
    factory.AddNewSpline.assert_not_called()
    factory.AddNewJoin.assert_not_called()
