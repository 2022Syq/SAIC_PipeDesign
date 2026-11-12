from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest
from shapely.geometry import box

import hose_spline
import main3
import settings


def model_with_axis_distance(distance):
    component = {'name': 'axis_wall', 'lines': [[[-1000., distance], [1000., distance]]]}
    raw = {'hard_obstacle_section_lines': [component]}
    return SimpleNamespace(
        x_values=np.array([0.]), y_values=np.array([0.]),
        x_sections=[{'polys': [box(-2000, -2000, 2000, 2000)], 'raw': raw}],
        y_sections=[{'polys': [box(-2000, -2000, 2000, 2000)], 'raw': raw}],
        reserved_routes=[], required_clearance=0.)


def layout_at(center, model):
    segments = [{'type': 'line', 'start': [0., 0., 0.], 'end': [300., 0., 0.]}]
    return main3._build_hose_layout_for_route(np.array([[0., 0., 0.], [300., 0., 0.]]),
        [{'core_spec': 'metal_9', 'cover_spec': 'hose_8DE3', 'position_s_mm': center}],
        settings.PIPE_SPECS, segments, {'pipe_radius': 4.5}, model)


def test_known_short_back_rejects_before_fitting_or_axis_measurement():
    # 80 mm half assembly plus 10 mm available metal leaves only 10 mm back.
    with (patch.object(hose_spline, 'fit_planar_hose', side_effect=AssertionError('fit must not run')),
          patch.object(main3, '_sleeve_axis_distance', side_effect=AssertionError('axis must not run'))):
        result = layout_at(90., model_with_axis_distance(100.))
    failure = next(f for f in result['hard_failures'] if f['rule'] == 'aluminum_sleeve_back_length')
    assert not result['valid']
    assert failure['actual_mm'] == pytest.approx(10.)
    assert failure['stage'] == 'sleeve_prefilter'


def test_witnessed_axis_failure_rejects_before_fitting():
    with patch.object(hose_spline, 'fit_planar_hose', side_effect=AssertionError('fit must not run')):
        result = layout_at(150., model_with_axis_distance(64.9))
    failure = next(f for f in result['hard_failures'] if f['rule'] == 'aluminum_sleeve_axis_clearance')
    assert not result['valid']
    assert failure['actual_mm'] == pytest.approx(64.9)
    assert failure['measurement'] == 'first_hard_failure_witness'


def test_exact_65_boundary_survives_prefilter_and_still_gets_full_final_report():
    with (patch.object(hose_spline, 'fit_planar_hose', wraps=hose_spline.fit_planar_hose) as fitter,
          patch.object(main3, '_sleeve_axis_distance', wraps=main3._sleeve_axis_distance) as distance,
          patch.object(main3, 'validate_route_constraints', wraps=main3.validate_route_constraints) as full_check):
        result = layout_at(150., model_with_axis_distance(65.))
    assert result['valid']
    assert fitter.call_count == 1
    assert full_check.call_count == 1
    assert any(call.kwargs.get('stop_at_minimum') == 65. for call in distance.call_args_list)
    assert any('stop_at_minimum' not in call.kwargs for call in distance.call_args_list)
    assert full_check.call_args.kwargs['sleeve_specs'][0]['back_length'] == pytest.approx(70.)


def test_early_witness_does_not_replace_true_minimum_in_final_measurement():
    model = model_with_axis_distance(60.)
    model.x_sections[0]['raw']['hard_obstacle_section_lines'][0]['lines'].append([[-1000., 20.], [1000., 20.]])
    early, _ = main3._sleeve_axis_distance([0., 0., 0.], model, stop_at_minimum=65.)
    full, _ = main3._sleeve_axis_distance([0., 0., 0.], model)
    assert early == pytest.approx(60.)
    assert full == pytest.approx(20.)
