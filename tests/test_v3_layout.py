import copy

import pytest

import hose_spline
import settings
from hose_segments import build_hose_layout
from pipe_ui.geometry import RouteCurve
from v3_geometry import construct_layout, effective_specs, sleeve_checks


def component_layout(segments, kinds):
    curve = RouteCurve(segments)
    components = []
    for index, (segment, kind) in enumerate(zip(segments, kinds)):
        components.append({'kind': kind, 'spec_id': 'metal_9' if kind == 'aluminum' else 'hose_8DE3',
                           'start_s': float(curve.marks[index]), 'end_s': float(curve.marks[index+1])})
    return {'enabled': True, 'valid': True, 'components': components, 'hard_failures': []}


def line(start, end):
    return {'type': 'line', 'start': start, 'end': end}


def test_curved_old_hose_cannot_become_metal_after_material_relocation():
    curved = hose_spline.catia_quintic([0, 0, 0], [100, 100, 0], [1, 0, 0], [0, 1, 0])
    source = [curved]
    before = copy.deepcopy(source)
    with pytest.raises(ValueError, match='发生弯曲'):
        construct_layout(source, component_layout(source, ['aluminum']),
                         effective_specs('metal_9', 'hose_8DE3'))
    assert source == before


def test_straight_old_hose_can_become_exact_metal_line_without_length_change():
    source = [hose_spline.catia_quintic([0, 0, 0], [100, 0, 0], [1, 0, 0], [1, 0, 0])]
    result = construct_layout(source, component_layout(source, ['aluminum']),
                              effective_specs('metal_9', 'hose_8DE3'))
    assert result['valid']
    assert result['engineered_segments'] == [line([0., 0., 0.], [100., 0., 0.])]
    assert result['path_length_mm'] == pytest.approx(RouteCurve(source).length)


@pytest.mark.parametrize('kind', ['sleeve', 'aluminum'])
def test_collinear_backtracking_spline_cannot_be_silently_straightened(kind):
    # Endpoints have forward order but the interior doubles back. Replacing it
    # with their straight chord would erase geometry and shorten the component.
    source = [hose_spline.make_segment([[0., 0., 0.], [150., 0., 0.],
                                        [-50., 0., 0.], [100., 0., 0.]])]
    assert RouteCurve(source).length > 100.
    with pytest.raises(ValueError, match='反向控制段'):
        construct_layout(source, component_layout(source, [kind]),
                         effective_specs('metal_9', 'hose_8DE3'))


@pytest.mark.parametrize('kink_at_end', [False, True])
def test_coplanar_connected_sleeves_still_require_g1_at_each_hose_end(kink_at_end):
    if kink_at_end:
        source = [line([-30, 0, 0], [0, 0, 0]), line([0, 0, 0], [110, 0, 0]),
                  line([110, 0, 0], [110, 30, 0])]
    else:
        source = [line([-30, 0, 0], [0, 0, 0]), line([0, 0, 0], [0, 110, 0]),
                  line([0, 110, 0], [0, 140, 0])]
    # Each source is connected and planar; only its interface tangent fails.
    with pytest.raises(ValueError, match='端点或切向不连续'):
        construct_layout(source, component_layout(source, ['sleeve', 'hose', 'sleeve']),
                         effective_specs('metal_9', 'hose_8DE3'))


@pytest.mark.parametrize('prefix', ['metal', 'hose'])
def test_conflicting_engineer_dimensions_block_without_overwriting_inputs(prefix):
    overrides = {f'{prefix}_outer_diameter': 16., f'{prefix}_inner_diameter': 10.,
                 f'{prefix}_wall_thickness': 2.5}
    before = copy.deepcopy(overrides)
    with pytest.raises(ValueError, match='矛盾'):
        effective_specs('metal_9', 'hose_8DE3', overrides)
    assert overrides == before


def test_engineer_overrides_reach_hollow_components_and_dynamic_hose_threshold():
    baseline = copy.deepcopy(settings.PIPE_SPECS)
    overrides = {'metal_outer_diameter': 10., 'metal_inner_diameter': 7., 'metal_wall_thickness': 1.5,
                 'hose_outer_diameter': 16., 'hose_inner_diameter': 10., 'hose_wall_thickness': 3.}
    specs = effective_specs('metal_9', 'hose_8DE3', overrides)
    source = [line([0., 0., 0.], [300., 0., 0.])]
    layout = build_hose_layout(300., [{'core_spec': 'metal_9', 'cover_spec': 'hose_8DE3',
                                      'minimum_bend_radius_mm': 999., 'hose_length_mm': 105.}], specs, source)
    result = construct_layout(source, layout, specs)
    assert result['valid']
    assert [c['kind'] for c in result['components']] == ['aluminum', 'sleeve', 'hose', 'sleeve', 'aluminum']
    for component in result['components']:
        expected = (10., 7., 1.5) if component['kind'] == 'aluminum' else (16., 10., 3.)
        assert tuple(component[k] for k in ('outer_diameter', 'inner_diameter', 'wall_thickness')) == expected
        assert component['outer_radius'] == expected[0]/2
    hose = next(c for c in result['components'] if c['kind'] == 'hose')
    assert hose['spline_report']['minimum_mm'] == 48.
    assert hose['minimum_bend_radius'] == 48.
    assert settings.PIPE_SPECS == baseline


@pytest.mark.parametrize('plane', [
    {'origin': [0., 0., 0.], 'normal': [0., 0., 0.]},
    {'origin': [float('nan'), 0., 0.], 'normal': [0., 0., 1.]},
    {'origin': [0., 0., 0.], 'normal': [0., float('inf'), 1.]},
])
def test_malformed_saved_plane_cannot_bypass_continuous_validation(plane):
    segment = hose_spline.catia_quintic([0, 0, 0], [100, 100, 0], [1, 0, 0], [0, 1, 0], plane=plane)
    with pytest.raises(ValueError, match='支撑平面'):
        hose_spline.validate_spline(segment, 15.)


def test_pure_metal_planning_keeps_all_actual_dimensions_for_export():
    from main3 import engineer_pipe_route
    from main4 import validate_catia_route_geometry
    pipe = {'pipe_id': 'PURE_DIMENSIONS', 'pipe_spec': 'metal_9', 'outer_radius': 5.,
            'start': [0, 0, 0], 'goal': [300, 0, 0], 'start_dir': [10, 0, 0], 'goal_dir': [310, 0, 0],
            'pipe_segments': [], 'engineering_parameters': {
                'metal_outer_diameter': 10., 'metal_inner_diameter': 7., 'metal_wall_thickness': 1.5}}
    route = engineer_pipe_route({'name': 'dimensions', 'path': [[0, 0, 0], [300, 0, 0]], 'search': {}},
                                pipe, '#fff')
    assert len(route['component_segments']) == 1
    component = route['component_segments'][0]
    assert (component['outer_diameter'], component['inner_diameter'], component['wall_thickness']) == (10., 7., 1.5)
    validate_catia_route_geometry(route)


def sleeve_components(left_metal=None, right_metal=None):
    result = []
    if left_metal is not None:
        result.append({'kind': 'aluminum', 'segments': left_metal})
    result.extend([
        {'kind': 'sleeve', 'spec_id': 'hose_8DE3', 'start_s': 60., 'end_s': 90.,
         'segments': [line([-30., 0., 0.], [0., 0., 0.])]},
        {'kind': 'hose', 'segments': [line([0., 0., 0.], [100., 0., 0.])]},
        {'kind': 'sleeve', 'spec_id': 'hose_8DE3', 'start_s': 190., 'end_s': 220.,
         'segments': [line([100., 0., 0.], [130., 0., 0.])]},
    ])
    if right_metal is not None:
        result.append({'kind': 'aluminum', 'segments': right_metal})
    return result


def test_sleeve_back_length_uses_adjacent_straight_metal_until_first_bend():
    left = [line([-100., -20., 0.], [-80., -20., 0.]),
            {'type': 'arc', 'start': [-80., -20., 0.], 'end': [-60., 0., 0.],
             'center': [-80., 0., 0.], 'radius': 20., 'angle_deg': 90.},
            line([-60., 0., 0.], [-45., 0., 0.]), line([-45., 0., 0.], [-30., 0., 0.])]
    right = [line([130., 0., 0.], [142., 0., 0.]), line([142., 0., 0.], [155., 0., 0.]),
             {'type': 'arc', 'start': [155., 0., 0.], 'end': [175., 20., 0.],
              'center': [155., 20., 0.], 'radius': 20., 'angle_deg': 90.},
             line([175., 20., 0.], [200., 20., 0.])]
    reports = sleeve_checks(sleeve_components(left, right), 'metal_9')
    assert [item['back_length'] for item in reports] == [30., 25.]
    assert [item['spec'] for item in reports] == ['hose_8DE3', 'hose_8DE3']
    assert [(item['start_s'], item['end_s']) for item in reports] == [(60., 90.), (190., 220.)]


def test_sleeve_without_adjacent_metal_has_known_zero_not_missing_measurement():
    reports = sleeve_checks(sleeve_components(), 'metal_19_05')
    assert [item['back_length'] for item in reports] == [0., 0.]
    assert all(item['spec'] == 'metal_19_05' for item in reports)


@pytest.mark.parametrize('left', [
    [line([-60., 0., 0.], [-31., 0., 0.])],  # gap before sleeve
    [line([-60., 10., 0.], [-30., 0., 0.])],  # connected but not on the sleeve axis
])
def test_sleeve_back_length_stops_at_gap_or_noncollinear_segment(left):
    report = sleeve_checks(sleeve_components(left, [line([130., 0., 0.], [160., 0., 0.])]), 'metal_9')
    assert report[0]['back_length'] == 0.
    assert report[1]['back_length'] == 30.


@pytest.mark.parametrize('overrides', [
    {'bend_angle_minimum': 4.9}, {'bend_angle_recommended': 9.9},
    {'bend_angle_minimum': float('nan')},
])
def test_saaa_bend_angle_rules_cannot_be_lowered_by_config(overrides):
    with pytest.raises(ValueError, match='SAAA'):
        effective_specs('metal_9', 'hose_8DE3', overrides)


def test_measured_sleeve_back_length_obeys_engineer_thresholds():
    from main3 import active_constraint_profile, validate_route_constraints
    components = sleeve_components([line([-60., 0., 0.], [-30., 0., 0.])],
                                   [line([130., 0., 0.], [160., 0., 0.])])
    profile = active_constraint_profile('metal_9', pipe_segments=[], overrides={
        'sleeve_back_minimum': 31., 'sleeve_back_recommended': 35.})
    report = validate_route_constraints([[-60., 0., 0.], [160., 0., 0.]],
        {'segments': [line([-60., 0., 0.], [160., 0., 0.])]}, profile,
        sleeve_specs=sleeve_checks(components, 'metal_9'))
    assert len([f for f in report['hard_failures'] if f['rule'] == 'aluminum_sleeve_back_length']) == 2
    assert all(s['actual_mm'] == 30. for s in report['aluminum_sleeve_back_lengths'])


def test_layout_search_continues_when_initial_hose_covers_fixed_hanger():
    import numpy as np
    from main3 import _build_hose_layout_for_route, validate_hard_waypoint_geometry
    segments = [line([0., 0., 0.], [600., 0., 0.])]
    layout = _build_hose_layout_for_route(np.asarray([[0., 0., 0.], [600., 0., 0.]]),
        [{'core_spec': 'metal_9', 'cover_spec': 'hose_8DE3'}], settings.PIPE_SPECS, segments,
        {'pipe_radius': 4.5, 'hard_waypoints': [[300., 0., 0.]]}, None)
    assert layout['valid']
    assert layout['position_search']['positions_tested'] > 1
    assert layout['position_search']['rejection_counts']['hose_protected_waypoint'] > 0
    assert validate_hard_waypoint_geometry(layout['engineered_segments'], [[300., 0., 0.]], 15.)['valid']


@pytest.mark.parametrize('length,valid', [(99.99999999999997, True), (99.9, False)])
def test_saved_exact_hose_length_roundoff_is_not_a_short_hose(length, valid):
    layout = build_hose_layout(400., [{'core_spec': 'metal_9', 'cover_spec': 'hose_8DE3',
        'hose_length_mm': length}], settings.PIPE_SPECS,
        [line([0., 0., 0.], [400., 0., 0.])], allow_constraint_warnings=True)
    assert layout['valid'] is valid


@pytest.mark.parametrize('key,value', [('weld_spacing_minimum', 24.),
    ('valve_straight_minimum', 4.), ('sleeve_axis_clearance_minimum', 64.),
    ('sleeve_back_minimum', 14.)])
def test_editable_hard_limits_cannot_lower_saaa(key, value):
    with pytest.raises(ValueError, match='SAAA'):
        effective_specs('metal_9', 'hose_8DE3', {key: value})
