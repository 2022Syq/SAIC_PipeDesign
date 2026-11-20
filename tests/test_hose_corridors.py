import numpy as np
import pytest

from hose_corridors import iter_hose_corridor_guides


def corridor_input():
    path = [[0., 0., 0.], [30., 0., 0.], [45., 125., 0.], [110., 140., 0.], [140., 140., 0.]]
    fixed = {'id': 'inspection', 'source': 'editor', 'point': path[2]}
    profile = {'core_spec': 'metal_9', 'minimum_bend_radius': 15., 'bend_angle_maximum': 90.,
               'sleeve_axis_clearance_minimum': 65., 'pipe_segments': [{'cover_spec': 'hose_8DE3'}]}
    params = {'constraint_profile': profile, 'ordered_waypoints': [fixed]}
    def line(a, b):
        return {'kind': 'sleeve', 'segments': [{'type': 'line', 'start': a, 'end': b}]}
    previous = {'component_segments': [line([0., 30., 0.], [30., 30., 0.]), {'kind': 'hose'},
                                      line([130., 30., 0.], [160., 30., 0.])]}
    return {'path': path}, params, [(object(), previous)]


def test_neighbor_corridor_retains_fixed_leg_boundary_with_different_endpoint_axes():
    source, params, reserved = corridor_input()
    path, change = next(iter_hose_corridor_guides(source, params, reserved, lambda p: 70.))
    assert change['method'] == 'hose_corridor' and change['guide_leg'] == [0, 2]
    assert path[-3:] == source['path'][-3:] and path[0] == source['path'][0]
    assert np.allclose(np.cross(np.subtract(path[1], path[0]), [1., 0., 0.]), 0.)
    fixed_index = len(path)-3
    incoming = np.subtract(path[fixed_index], path[fixed_index-1])
    assert np.allclose(np.cross(incoming, np.subtract(source['path'][2], source['path'][1])), 0.)


def test_corridor_search_honors_cancellation_before_axis_queries():
    source, params, reserved = corridor_input()
    params['cancelled'] = lambda: True
    with pytest.raises(RuntimeError, match='已取消'):
        next(iter_hose_corridor_guides(source, params, reserved, lambda p: pytest.fail('cancelled search')))


def test_two_point_upload_finds_space_without_a_neighbour_and_keeps_both_tangents():
    source, params, _ = corridor_input()
    start = np.array([314., -127., 58.])
    direction = np.array([.6, .64, .48])
    goal = start+350.*direction
    source["path"] = [start.tolist(), goal.tolist()]
    params.pop("ordered_waypoints")
    paths = list(iter_hose_corridor_guides(source, params, [], lambda p: 70.))
    assert 0 < len(paths) <= 24
    for control, _ in paths:
        points = np.asarray(control)
        np.testing.assert_allclose(points[[0, -1]], [start, goal])
        for delta in (points[1]-points[0], points[-1]-points[-2]):
            np.testing.assert_allclose(delta/np.linalg.norm(delta), direction, atol=1e-7)
