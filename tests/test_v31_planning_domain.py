import json
from types import SimpleNamespace

import pytest

from planning_domain import validate_domain, source_case_domain, domain_from_parts
from common_space import get_x_range, get_yz_range
from multi_pipeline import planning_space_cache_key, _temporary_run_settings

DOMAIN = {"bounds_mm": [[-1000, -1000, -1000], [1000, 1000, 1000]], "ground_enabled": False}


def test_case_domain_does_not_inherit_ground_height_or_pipe_radius():
    settings = SimpleNamespace(PLANNING_DOMAIN=DOMAIN, PIPE_RADIUS=9.5)
    assert get_x_range(settings) == [-1000, 1000]
    assert get_yz_range(settings, 2500) == ([-1000, 1000], [-1000, 1000])


def test_invalid_or_inverted_domain_is_rejected():
    for value in ({"ground_enabled": True}, {**DOMAIN, "bounds_mm": [[1, 1, 1], [0, 0, 0]]},
                  {**DOMAIN, "bounds_mm": [[float("nan"), 0, 0], [1, 1, 1]]}):
        with pytest.raises(ValueError):
            validate_domain(value)


def test_only_profile_entry_model_inherits_case_bounds(tmp_path):
    (tmp_path / "workbench_case.json").write_text(json.dumps({"model": "case.CATProduct", "planning_domain": DOMAIN}))
    assert source_case_domain(tmp_path / "case.CATProduct") == DOMAIN
    assert source_case_domain(tmp_path / "other.CATProduct") is None
    assert domain_from_parts([{"planning_domain": DOMAIN}, {}]) == DOMAIN


def test_cache_and_temporary_settings_include_case_domain(tmp_path):
    import settings
    pipe = {"start": [-500, 0, 0], "goal": [500, 0, 0], "radius": 4.5}
    assert planning_space_cache_key(tmp_path, [pipe]) != planning_space_cache_key(tmp_path, [pipe], planning_domain=DOMAIN)
    old_domain = getattr(settings, "PLANNING_DOMAIN", None)
    with _temporary_run_settings(tmp_path, pipe["start"], pipe["goal"], 4.5, DOMAIN):
        assert get_yz_range(settings, -300) == ([-1000, 1000], [-1000, 1000])
    assert getattr(settings, "PLANNING_DOMAIN", None) == old_domain


def test_real_sections_apply_case_bounds_without_ground_but_keep_hard_obstacle(tmp_path, monkeypatch):
    """Exercise mesh slicing and collision space, not only reported metadata."""
    from concurrent.futures import ThreadPoolExecutor
    import common_space
    from main2 import DualSectionModel, section_polygons
    from test_environment_cache import _box_stl, _settings

    models = tmp_path / "models"
    models.mkdir()
    _box_stl(models / "obstacle.stl", (-10, -10, -610), 20)
    _box_stl(models / "ground.stl", (-20, -20, -900), 40)
    config = _settings(tmp_path, models)
    config.PLANNING_DOMAIN = DOMAIN
    config.SECTION_DX = config.SECTION_DY = 1000
    config.SPECIAL_COMPONENT_RULES = {"ground.stl": {"role": "ground"}}
    monkeypatch.setattr(common_space, "ProcessPoolExecutor", ThreadPoolExecutor)
    monkeypatch.setattr(common_space, "infer_ground_z", lambda *_: pytest.fail("no-ground mode must skip ground inference"))
    space = common_space.compute_planning_space(config)
    assert space["ranges"] == {axis: [-1000, 1000] for axis in "xyz"}
    assert space["axes"] == {"xs": [-1000, 0, 1000], "ys": [-1000, 0, 1000]}
    assert space["meta"]["ground_z"] is None
    model = DualSectionModel(section_polygons(space, "x"), section_polygons(space, "y"), allow_hard=False)
    assert model.point_status([500, 500, -600])[0] is False, "below production ground remains available"
    assert model.point_status([0, 0, -600])[0] is True, "hard obstacle remains blocked"
    for point in ([1001, 500, 0], [0, 1001, 0], [0, 500, -1001]):
        assert model.point_status(point)[0] is True, "case bounds constrain actual collision space"
