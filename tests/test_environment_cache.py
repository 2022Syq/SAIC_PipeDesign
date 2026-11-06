from __future__ import annotations

import shutil
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import pytest
from shapely.geometry import Polygon

import common_space
import occ_mesh
import settings
from environment_cache import GeometryCache, mesh_cache_key, worker_mesh


def _box_stl(path, origin=(0, -10, 0), size=20):
    vertices = [(origin[0] + x * size, origin[1] + y * size, origin[2] + z * size)
                for x, y, z in [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0),
                                (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]]
    triangles = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
                 (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    lines = ["solid box"]
    for triangle in triangles:
        lines.extend(["facet normal 0 0 0", "outer loop"])
        lines.extend("vertex " + " ".join(str(value) for value in vertices[index]) for index in triangle)
        lines.extend(["endloop", "endfacet"])
    lines.append("endsolid box")
    path.write_text("\n".join(lines), encoding="ascii")


def _settings(tmp_path, model_dir):
    config = SimpleNamespace(**{key: value for key, value in vars(settings).items() if key.isupper()})
    config.BASE_STEP_DIR = model_dir
    config.ENVIRONMENT_CACHE_DIR = tmp_path / "geometry_cache"
    config.SPACE_JSON = tmp_path / "planning_space.json"
    config.SPACE_CHECKPOINT_JSON = tmp_path / "checkpoint.json"
    config.ENABLE_SPACE_CHECKPOINT = False
    config.X_RANGE = [-10, 60]
    config.SECTION_WIDTH_Y = 60
    config.SECTION_CENTER_Y = 0
    config.SECTION_HEIGHT_ABOVE_GROUND = 350
    config.SECTION_DX = config.SECTION_DY = 10
    config.SECTION_PARALLEL_WORKERS = 2
    config.PIPE_RADIUS = 1
    config.DEFAULT_OBSTACLE_CLEARANCE = 1
    config.MIN_FREE_REGION_AREA = 0.01
    config.POLYGON_SIMPLIFY_TOLERANCE = 0
    config.SPECIAL_COMPONENT_RULES = {}
    return config


def _assert_geometry_equal(actual, expected):
    for family in ("x_sections", "y_sections"):
        assert len(actual[family]) == len(expected[family])
        for left, right in zip(actual[family], expected[family]):
            assert left["value"] == right["value"]
            assert len(left["free_regions"]) == len(right["free_regions"])
            for a, b in zip(left["free_regions"], right["free_regions"]):
                assert Polygon(a["polygon"], a["holes"]).equals_exact(Polygon(b["polygon"], b["holes"]), 1e-10)


def test_rules_and_snapshot_change_reuse_all_geometry(tmp_path, monkeypatch):
    models = tmp_path / "original"
    models.mkdir()
    _box_stl(models / "first.stl")
    _box_stl(models / "second.stl", (35, -5, 5), 10)
    config = _settings(tmp_path, models)
    monkeypatch.setattr(common_space, "ProcessPoolExecutor", ThreadPoolExecutor)
    initial = common_space.compute_planning_space(config)
    assert initial["meta"]["environment_cache"] == {
        "mesh_hits": 0, "mesh_misses": 2, "section_hits": 0, "section_misses": 30,
    }

    snapshot = tmp_path / "next_snapshot"
    shutil.copytree(models, snapshot)
    config.BASE_STEP_DIR = snapshot
    config.SPECIAL_COMPONENT_RULES = {"first.stl": {"clearance": 5, "solid": True}}

    def unexpected(*args, **kwargs):
        pytest.fail("unchanged geometry must not be read or sectioned again")

    with monkeypatch.context() as reuse:
        reuse.setattr(occ_mesh, "read_cad_shape", unexpected)
        reuse.setattr(common_space, "section_mesh_to_yz_lines", unexpected)
        reuse.setattr(common_space, "section_mesh_to_xz_lines", unexpected)
        changed = common_space.compute_planning_space(config)
    assert changed["meta"]["environment_cache"] == {
        "mesh_hits": 2, "mesh_misses": 0, "section_hits": 30, "section_misses": 0,
    }
    initial_area = sum(r["area"] for s in initial["x_sections"] for r in s["free_regions"])
    changed_area = sum(r["area"] for s in changed["x_sections"] for r in s["free_regions"])
    assert changed_area < initial_area

    config.ENVIRONMENT_CACHE_DIR = tmp_path / "clean_cache"
    _assert_geometry_equal(changed, common_space.compute_planning_space(config))


def test_updating_one_part_recomputes_only_that_part(tmp_path, monkeypatch):
    models = tmp_path / "models"
    models.mkdir()
    _box_stl(models / "first.stl")
    _box_stl(models / "second.stl", (35, -5, 5), 10)
    config = _settings(tmp_path, models)
    monkeypatch.setattr(common_space, "ProcessPoolExecutor", ThreadPoolExecutor)
    common_space.compute_planning_space(config)
    _box_stl(models / "second.stl", (35, -5, 5), 15)
    actual_reads = []
    reader = occ_mesh.read_cad_shape

    def record_read(path):
        actual_reads.append(path.name)
        return reader(path)

    monkeypatch.setattr(occ_mesh, "read_cad_shape", record_read)
    changed = common_space.compute_planning_space(config)
    assert actual_reads == ["second.stl"]
    assert changed["meta"]["environment_cache"] == {
        "mesh_hits": 1, "mesh_misses": 1, "section_hits": 15, "section_misses": 15,
    }
    config.ENVIRONMENT_CACHE_DIR = tmp_path / "clean_cache"
    _assert_geometry_equal(changed, common_space.compute_planning_space(config))


def test_mesh_settings_invalidate_geometry_and_corrupt_cache_is_rebuilt(tmp_path, monkeypatch):
    models = tmp_path / "models"
    models.mkdir()
    source = models / "first.stl"
    _box_stl(source)
    config = _settings(tmp_path, models)
    cache = GeometryCache(config.ENVIRONMENT_CACHE_DIR)
    original, _ = occ_mesh.load_components(config, with_shape=False, geometry_cache=cache)
    key = original[0].geometry_cache_key
    assert key != mesh_cache_key(source, config.MESH_LINEAR_DEFLECTION / 2, config.MESH_ANGULAR_DEFLECTION)
    cache.mesh_path(key).write_bytes(b"interrupted file")
    rebuilt, _ = occ_mesh.load_components(config, with_shape=False, geometry_cache=cache)
    assert not rebuilt[0].mesh_cache_hit
    assert rebuilt[0].mesh == original[0].mesh
    assert cache.load_mesh(key) == original[0].mesh


def test_missing_worker_mesh_fails_instead_of_dropping_obstacle(tmp_path):
    worker_mesh.cache_clear()
    comp = {"name": "required", "file": "required.stl", "cache_root": str(tmp_path), "mesh_cache_key": "missing", "boundary": "hard"}
    with pytest.raises(RuntimeError, match="required"):
        common_space.compute_axis_section("x", 0, [comp], [-10, 10], [-10, 10], {})


def test_real_iges_mesh_and_sections_reused(tmp_path, monkeypatch):
    pytest.importorskip("OCC.Core.IGESControl")
    from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCC.Core.IGESControl import IGESControl_Writer
    from OCC.Core.gp import gp_Pnt

    models = tmp_path / "models"
    models.mkdir()
    writer = IGESControl_Writer()
    assert writer.AddShape(BRepPrimAPI_MakeBox(gp_Pnt(0, -10, 0), 20, 20, 20).Shape())
    assert writer.Write(str(models / "box.igs"))
    config = _settings(tmp_path, models)
    monkeypatch.setattr(common_space, "ProcessPoolExecutor", ThreadPoolExecutor)
    initial = common_space.compute_planning_space(config)
    with monkeypatch.context() as reuse:
        reuse.setattr(occ_mesh, "read_cad_shape", lambda _: pytest.fail("IGES must not be parsed again"))
        again = common_space.compute_planning_space(config)
    assert again["meta"]["environment_cache"] == {
        "mesh_hits": 1, "mesh_misses": 0, "section_hits": 15, "section_misses": 0,
    }
    _assert_geometry_equal(initial, again)
