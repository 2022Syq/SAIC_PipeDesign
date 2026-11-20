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


def test_prepared_sections_match_scalar_distance_with_separate_and_degenerate_lines():
    model = model_with_axis_distance(100.)
    model.x_sections[0]['raw']['hard_obstacle_section_lines'][0]['lines'] = [
        [[-100., 120.], [-100., 120.]], [[-30., 200.], [20., -50.], [100., 200.]]]
    raw = model.x_sections[0]['raw']['hard_obstacle_section_lines'][0]
    for xyz in [[2., 5., 1.], [20., -120., 96.], [200., 300., -90.]]:
        distances = [main3.distance_to_component_lines([v, xyz[2]], raw) for v in (xyz[1], xyz[0])]
        assert main3._sleeve_axis_distance(xyz, model)[0] == pytest.approx(min(distances))
        scalar = [main3.distance_to_component_lines([v, xyz[2]], raw, stop_at_minimum=65.)
                  for v in (xyz[1], xyz[0])]
        expected = next((value for value in scalar if value < 65.), min(scalar))
        assert main3._sleeve_axis_distance(xyz, model, stop_at_minimum=65.)[0] == pytest.approx(expected)
    assert '_distance_segments' not in raw


def test_recovery_only_moves_an_interior_point_and_honors_a_fixed_hose():
    path = [[float(x), 0., 0.] for x in [0, 10, 30, 250, 520, 550, 570, 580]]
    route = {'path': path, 'search': {'endpoint_tangency': {
        'start': {'curve_point_count': 3}, 'goal': {'curve_point_count': 3}}}}
    profile = {'pipe_segments': [{'hose_length_mm': 100., 'sleeve_length_mm': 30.}],
               'sleeve_axis_clearance_minimum': 65.}
    params = {'constraint_profile': profile, 'hard_waypoints': [path[4]]}
    model = model_with_axis_distance(1000.)
    variants = list(main3._sleeve_recovery_guides(route, params, model))
    assert variants
    for candidate, change in variants:
        assert change['guide_point_index'] == 3
        assert change['original_point'] == path[3]
        assert candidate[3] == change['adjusted_point'] != path[3]
        assert candidate[:3] == path[:3]
        assert candidate[4:] == path[4:]
    params['ordered_waypoints'] = [{'id': 'E', 'point': path[3], 'source': 'editor'}]
    assert not list(main3._sleeve_recovery_guides(route, params, model))


def test_full_recovery_constructs_bent_hose_between_nonparallel_sleeves():
    from multi_pipeline import _engineering_is_formally_valid
    from pipe_ui.geometry import RouteCurve
    from route_clearance import sample_engineered_envelope
    # Both arms are shorter than 100 mm hose + two 30 mm sleeves. Endpoint
    # tangent anchors from the lattice are linked by a diagonal shortcut.
    side = 120.
    start, goal = [0., 0., 0.], [side, side, 0.]
    pipe = {'pipe_id': 'ELBOW', 'start': start, 'goal': goal,
            'engineering_parameters': {'hose_slack_preferred': False},
            'start_dir': [10., 0., 0.], 'goal_dir': [side, side+10., 0.],
            'pipe_spec': 'metal_9', 'outer_radius': 4.5, 'pipe_segments': [
                {'core_spec': 'metal_9', 'cover_spec': 'hose_8DE3', 'hose_length_mm': 100.,
                 'sleeve_length_mm': 30.}]}
    guide = {'path': [start, [35., 0., 0.], [side, side-35., 0.], goal],
             'search': {'endpoint_tangency': {'applied': True,
                        'start': {'curve_point_count': 2}, 'goal': {'curve_point_count': 2}}}}
    section = {'value': 0., 'polys': [box(-300., -300., 300., 300.)], 'raw': {}}
    model = main3.DualSectionModel([{**section, 'axis': 'x'}], [{**section, 'axis': 'y'}], pipe_radius=4.5)
    route = main3.engineer_pipe_route(guide, pipe, '#000', model, recover_sleeves=True)
    assert _engineering_is_formally_valid(route)
    assert route['sleeve_recovery']['method'] == 'intersect_endpoint_tangents'
    assert route['constraint_report']['valid'] and route['geometry_report']['valid']
    sleeves = [c for c in route['component_segments'] if c['kind'] == 'sleeve']
    axes = [np.array(c['segments'][0]['end'])-c['segments'][0]['start'] for c in sleeves]
    assert all(c['segments'][0]['type'] == 'line' and c['length_mm'] == pytest.approx(30.) for c in sleeves)
    assert np.dot(*axes) == pytest.approx(0., abs=1e-7)
    hose = next(c for c in route['component_segments'] if c['kind'] == 'hose')
    spline = hose['segments'][0]
    assert hose_spline.is_native_family(spline) and RouteCurve([spline]).length >= 100.
    assert hose['spline_report']['valid'] and hose['spline_report']['assembly_plane_error_mm'] < 1e-6
    assert sample_engineered_envelope([spline])['collision_envelope_error_mm'] > 0


def test_tangent_intersection_keeps_ordered_points_on_their_actual_arms():
    route = {'path': [[0., 0., 0.], [35., 0., 0.], [120., 85., 0.], [120., 120., 0.]]}
    first, last = [20., 0., 0.], [120., 100., 0.]
    ordered = [{'id': key, 'source': 'editor', 'point': q} for key, q in [('A', first), ('B', last)]]
    params = {'constraint_profile': {'pipe_segments': [{}], 'sleeve_axis_clearance_minimum': 65.},
              'ordered_waypoints': ordered}
    model = model_with_axis_distance(1000.)
    direct, _ = next(main3._sleeve_recovery_guides(route, params, model))
    assert direct == [route['path'][0], first, [120., 0., 0.], last, route['path'][-1]]
    params['ordered_waypoints'] = ordered[::-1]
    assert all(change['method'] != 'intersect_endpoint_tangents'
               for _, change in main3._sleeve_recovery_guides(route, params, model))
