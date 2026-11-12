from types import SimpleNamespace

import numpy as np

import hose_spline
from pipe_ui.geometry import RouteCurve
from route_clearance import (check_route_clearance, component_paths,
                             local_radius_at_point, sample_engineered_envelope)


def curved_component(radius=1.):
    spline = hose_spline.make_segment([[0., 0., 0.], [50., 40., 0.], [100., 0., 0.]])
    length = hose_spline.arc_length(spline)
    component = {'kind': 'hose', 'start_s': 0., 'end_s': length, 'outer_radius': radius,
                 'segments': [spline], 'path': [spline['start'], spline['end']]}
    return spline, component


def test_clearance_ignores_cached_chord_and_blocks_curve_intersection():
    spline, component = curved_component()
    route = {'component_segments': [component]}
    obstacle = [[50., 20., -5.], [50., 20., 5.]]
    assert check_route_clearance(component['path'], 1., obstacle, 1.)['valid']
    part = component_paths(route, 1.)[0]
    assert not check_route_clearance(part['path'], part['radius'], obstacle, 1.)['valid']
    assert 0. < part['collision_envelope_error_mm'] <= .010000001
    assert part['radius'] == 1.+part['collision_envelope_error_mm']
    assert local_radius_at_point(route, [50., 20., 0.], 1.) == 1.


def test_envelope_blocks_exact_curve_between_display_chords():
    spline, component = curved_component(0.)
    part = component_paths({'component_segments': [component]}, 0.)[0]
    point = hose_spline.evaluate(spline, .173)
    crossing = [point-[0., 0., 1.], point+[0., 0., 1.]]
    raw = check_route_clearance(part['path'], 0., crossing, 0.)
    conservative = check_route_clearance(part['path'], part['radius'], crossing, 0.)
    assert raw['minimum_clearance'] > 1e-5
    assert conservative['minimum_clearance'] < 0.
    assert not conservative['valid']


def test_static_section_margin_includes_spline_chord_envelope(monkeypatch):
    import main3
    spline, component = curved_component(7.5)
    monkeypatch.setattr(main3, '_section_boundary_distance', lambda model, point: .0001)
    model = SimpleNamespace(reserved_routes=[], required_clearance=0.)
    layout = {'enabled': True, 'components': [component]}
    report = main3._hose_local_clearance_report(
        np.asarray(component['path']), layout, model, 7.5, [spline])
    assert not report['valid']
    local = report['components'][0]
    assert abs(local['required_extra_radius_mm']-local['collision_envelope_error_mm']) < 1e-12
    assert local['collision_radius_mm'] > local['physical_radius_mm']


def test_editor_adaptive_samples_keep_exact_arc_length_stations():
    spline, _ = curved_component()
    curve = RouteCurve([spline])
    path, stations = curve.sample(step=8.)
    assert len(path) > 10
    assert stations[0] == 0.
    assert abs(stations[-1]-curve.length) < 1e-8
    for point, station in zip(path, stations):
        np.testing.assert_allclose(point, curve.at(station)[0], atol=1e-8)
    envelope = sample_engineered_envelope([spline], step=8.)
    np.testing.assert_allclose(path, envelope['path'], atol=1e-12)
