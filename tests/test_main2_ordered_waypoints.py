import numpy as np
import pytest

import settings
from main2 import RouteProfile, joint_astar_path


class GridCollisionModel:
    def __init__(self, blocked=None):
        self.x_values = np.asarray([0., 2., 4., 6., 8., 10.])
        self.y_values = np.asarray([-4., -2., 0., 2., 4.])
        self.blocked = blocked or (lambda _point: False)

    def point_status(self, point):
        return bool(self.blocked(np.asarray(point))), False, []

    def segment_check(self, start, end, sample_step=10.):
        start, end = np.asarray(start), np.asarray(end)
        count = max(2, int(np.ceil(np.linalg.norm(end-start) / .1)) + 1)
        hard = any(self.blocked(start + (end-start)*t) for t in np.linspace(0., 1., count))
        return {"hard_bad": int(hard), "soft_bad": 0, "inter_pipe_bad": 0,
                "total": count}


def _plan(monkeypatch, waypoints, blocked=None, cancelled=None):
    monkeypatch.setattr(settings, "JOINT_ENDPOINT_TANGENT_LENGTH", 2.)
    model = GridCollisionModel(blocked)
    profile = RouteProfile("test", "", False, .5, joint_length_w=1., joint_turn_w=0.)
    space = {"ranges": {"z": [0., 0.]}}
    path, info = joint_astar_path(
        profile, space, model, np.array([0., 0., 0.]), np.array([10., 0., 0.]),
        np.array([1., 0., 0.]), np.array([1., 0., 0.]), waypoints=waypoints,
    )
    return path, info, model


def test_search_routes_around_obstacle_to_exact_waypoint(monkeypatch):
    def obstacle(point):
        return 4.0 < point[0] < 6.0 and point[1] < 1.5

    waypoint = np.array([5., 2., 0.])
    path, info, _model = _plan(monkeypatch, [waypoint], obstacle)

    assert any(np.allclose(point, waypoint, atol=1e-8) for point in path)
    assert info["ordered_waypoints"] == [waypoint.tolist()]
    assert all(not obstacle(point) for point in path)


def test_search_visits_multiple_waypoints_in_requested_order(monkeypatch):
    first = np.array([6., 2., 0.])
    second = np.array([4., -2., 0.])
    path, info, _model = _plan(monkeypatch, [first, second])
    first_index = next(i for i, point in enumerate(path) if np.allclose(point, first, atol=1e-8))
    second_index = next(i for i, point in enumerate(path) if np.allclose(point, second, atol=1e-8))

    assert first_index < second_index
    assert info["ordered_waypoints"] == [first.tolist(), second.tolist()]


def test_search_cancels_without_returning_partial_route(monkeypatch):
    monkeypatch.setattr(settings, "JOINT_ENDPOINT_TANGENT_LENGTH", 2.)
    model = GridCollisionModel()
    profile = RouteProfile("test", "", False, .5)
    with pytest.raises(RuntimeError, match="cancel"):
        joint_astar_path(profile, {"ranges": {"z": [0., 0.]}}, model,
                         np.array([0., 0., 0.]), np.array([10., 0., 0.]),
                         np.array([1., 0., 0.]), np.array([1., 0., 0.]),
                         waypoints=[[5., 2., 0.]], cancelled=lambda: True)
