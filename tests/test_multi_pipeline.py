from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import pytest

from multi_pipeline import (
    StageAdapterRequired,
    _channel_width_report,
    _point_conflict_reports,
    _double_clamp_reports,
    cli_main,
    planning_space_cache_key,
    run_pipeline,
)
from main4 import create_catia_part
from shapely.geometry import Polygon


@dataclass
class Pipe:
    pipe_id: str
    priority: int


@dataclass
class Config:
    pipes: list[Pipe]


def test_run_pipeline_orders_pipes_and_writes_isolated_artifacts(tmp_path):
    config = Config([Pipe("slow", 20), Pipe("fast", 1)])
    calls: list[tuple[str, str]] = []

    def planning(pipe, context):
        calls.append(("planning", pipe.pipe_id))
        return {"planned": pipe.pipe_id}

    def engineering(pipe, context):
        calls.append(("engineering", pipe.pipe_id))
        assert context.results["planning"] == {"planned": pipe.pipe_id}
        return {"engineered": pipe.pipe_id}

    def export(pipe, context):
        calls.append(("export", pipe.pipe_id))
        assert context.results["engineering"] == {"engineered": pipe.pipe_id}
        return {"exported": pipe.pipe_id}

    result = run_pipeline(
        config,
        planning=planning,
        engineering=engineering,
        export=export,
        output_root=tmp_path,
        run_id="test-run",
    )

    assert calls == [
        ("planning", "fast"),
        ("engineering", "fast"),
        ("export", "fast"),
        ("planning", "slow"),
        ("engineering", "slow"),
        ("export", "slow"),
    ]
    run_dir = tmp_path / "test-run"
    assert result["run_dir"] == run_dir.resolve()
    assert (run_dir / "fast" / "planning.json").exists()
    assert (run_dir / "slow" / "export.json").exists()
    assert json.loads((run_dir / "aggregate.json").read_text(encoding="utf-8"))["status"] == "completed"


def test_default_stage_explains_required_injection(tmp_path):
    with pytest.raises(StageAdapterRequired, match="injected per-pipe callable"):
        run_pipeline(
            Config([Pipe("one", 1)]),
            output_root=tmp_path,
            run_id="adapter-error",
        )

    manifest = json.loads((tmp_path / "adapter-error" / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["status"] == "failed"
    assert manifest["error"]["type"] == "StageAdapterRequired"


def test_cli_passes_points_file_to_multi_run(monkeypatch, tmp_path):
    calls = []

    def fake_run(config, **kwargs):
        calls.append((config, kwargs))
        return {"run_dir": tmp_path / "run-001"}

    monkeypatch.setattr("multi_pipeline.run_multi_pipe", fake_run)
    assert cli_main(
        [
            "config.json",
            "--points",
            "measured.json",
            "--output-root",
            str(tmp_path),
            "--run-id",
            "run-001",
            "--skip-catia",
        ]
    ) == 0
    assert calls == [
        (
            Path("config.json"),
            {
                "points_path": Path("measured.json"),
                "output_root": tmp_path,
                "run_id": "run-001",
                "centerline_only": False,
                "catia_visible": False,
                "skip_catia": True,
                "reuse_space_json": None,
            },
        )
    ]


def test_point_conflicts_identify_input_measurements_before_routing():
    left = SimpleNamespace(
        pipe_id="A",
        outer_radius=5.0,
        start=(0.0, 0.0, 0.0),
        goal=(100.0, 0.0, 0.0),
        required_hangers=(),
    )
    right = SimpleNamespace(
        pipe_id="B",
        outer_radius=4.0,
        start=(8.0, 0.0, 0.0),
        goal=(100.0, 50.0, 0.0),
        required_hangers=(),
    )

    reports = _point_conflict_reports([left, right])

    assert reports[0]["type"] == "point_conflict"
    assert reports[0]["point_a"] == "A.start"
    assert reports[0]["point_b"] == "B.start"
    assert reports[0]["center_distance"] == pytest.approx(8.0)
    assert reports[0]["required_center_distance"] == pytest.approx(9.0)


def test_catia_export_blocks_diagnostic_route_before_connecting_to_catia(tmp_path):
    with pytest.raises(ValueError, match="diagnostic or non-exportable"):
        create_catia_part(
            {"name": "diagnostic", "diagnostic_only": True},
            tmp_path / "diagnostic.CATPart",
            4.0,
            False,
            False,
        )


def test_channel_report_exposes_available_required_and_gap_widths():
    model = SimpleNamespace(
        x_values=[0.0],
        y_values=[0.0],
        x_sections=[{"polys": [Polygon([(-10, -10), (10, -10), (10, 10), (-10, 10)])]}],
        y_sections=[{"polys": [Polygon([(-10, -10), (10, -10), (10, 10), (-10, 10)])]}],
        _nearest_index=lambda _values, _value: 0,
    )
    pipe = SimpleNamespace(outer_radius=4.0, required_clearance=0.0)

    report = _channel_width_report(model, [[0.0, 0.0, 0.0]], pipe)

    assert report["available_width_mm"] == pytest.approx(20.0)
    assert report["required_width_mm"] == pytest.approx(8.0)
    assert report["gap_mm"] == pytest.approx(12.0)


def test_exhausted_search_retains_strict_and_diagnostic_timings(monkeypatch, tmp_path):
    from main2 import make_profiles
    from multi_pipeline import run_multi_pipe
    from pipe_config import RunConfig

    config = RunConfig.from_dict({"pipes": [{
        "pipe_id": "A", "pipe_spec": "metal_9", "allow_hard_conflicts": True,
        "start": [0, 0, 0], "goal": [300, 0, 0],
        "start_dir": [10, 0, 0], "goal_dir": [310, 0, 0],
    }]})
    section = {"free_regions": [{"polygon": [[-400,-400], [400,-400], [400,400], [-400,400]]}]}
    monkeypatch.setattr("main1.build_shared_space", lambda *args: {"x_sections": [section], "y_sections": [section]})

    def fail_search(*args, **kwargs):
        raise RuntimeError("unreachable")

    monkeypatch.setattr("main2.build_joint_route", fail_search)
    result = run_multi_pipe(config, output_root=tmp_path, skip_catia=True, write_html=False)
    run_dir = result["run_dir"]
    record = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))["pipes"][0]
    planning = json.loads((run_dir / "A" / "planning.json").read_text(encoding="utf-8"))
    assert planning["routes"] == []
    assert planning["profile_timings"] == record["planning_profile_timings"]
    for timings in (record["planning_profile_timings"], record["diagnostic_profile_timings"]):
        assert [entry["name"] for entry in timings] == [p.name for p in make_profiles()]
        assert all(entry["status"] == "failed" and entry["seconds"] >= 0 for entry in timings)
    assert result["routes"][0]["exportable"] is False


def test_planning_space_cache_key_tracks_cad_and_space_inputs(tmp_path):
    source = tmp_path / "body.igs"
    source.write_text("v1", encoding="utf-8")
    pipe = SimpleNamespace(
        pipe_id="A",
        start=[0.0, 0.0, 0.0],
        goal=[100.0, 0.0, 0.0],
        planning_radius=4.5,
    )

    first = planning_space_cache_key(tmp_path, [pipe])
    source.write_text("version-two", encoding="utf-8")
    changed_model = planning_space_cache_key(tmp_path, [pipe])
    moved_pipe = SimpleNamespace(**{**vars(pipe), "goal": [101.0, 0.0, 0.0]})
    changed_space = planning_space_cache_key(tmp_path, [moved_pipe])

    assert first != changed_model
    assert first != changed_space


def test_double_clamp_report_keeps_angle_details_and_reads_local_radii():
    from pipe_config import RunConfig
    pipes = [{
        'pipe_id': name, 'start': [0, y, 0], 'goal': [100, y, 0],
        'start_dir': [10, y, 0], 'goal_dir': [110, y, 0], 'pipe_spec': 'metal_9',
        'required_hangers': [{'name': 'G' + name, 'point': [50, y, 0]}],
        'pipe_segments': [{'cover_spec': 'hose_8DE3'}],
    } for name, y in [('A', 0), ('B', 20)]]
    config = RunConfig.from_dict({'pipes': pipes, 'double_clamps': [{
        'name': 'AB', 'pipe_a': 'A', 'pipe_b': 'B', 'guardian_a': 'GA', 'guardian_b': 'GB',
    }]})
    report = _double_clamp_reports(config, {p.pipe_id: p for p in config.pipes}, {
        'A': {'path': [[0, 0, 0], [100, 0, 0]]},
        'B': {'path': [[0, 20, 0], [100, 20, 0]]},
    })[0]
    assert report['valid']
    assert report['pipe_a']['perpendicular_deviation_deg'] == 0
    assert report['pipe_id_a'] == 'A'
    assert report['radius_a_mm'] == 4.5


def test_catia_rejects_invalid_double_clamp_before_com(tmp_path):
    with pytest.raises(ValueError, match='invalid double clamps'):
        create_catia_part({'double_clamp_reports': [{'valid': False}]},
                          tmp_path / 'blocked.CATPart', 4.5, False, False)


@pytest.mark.parametrize('second_valid,recovery_valid', [(True, False), (False, True), (False, False)])
def test_sleeve_recovery_runs_after_original_guides_and_preserves_acceptance(
    monkeypatch, tmp_path, second_valid, recovery_valid
):
    from main3 import SleeveLayoutSearchError
    from multi_pipeline import run_multi_pipe
    from pipe_config import RunConfig

    path = [[0., 0., 0.], [300., 0., 0.]]
    config = RunConfig.from_dict({'pipes': [{
        'pipe_id': 'A', 'start': path[0], 'goal': path[1], 'pipe_spec': 'metal_9',
        'start_dir': [10., 0., 0.], 'goal_dir': [310., 0., 0.],
    }]})
    section = {'free_regions': [{'polygon': [[-400, -400], [400, -400], [400, 400], [-400, 400]]}]}
    space = {'x_sections': [section], 'y_sections': [section]}
    guides = [{'name': name, 'path': path, 'pipe_id': 'A'} for name in ('first', 'second')]
    monkeypatch.setattr('main1.build_shared_space', lambda *args: space)
    monkeypatch.setattr('main2.plan_pipe_routes', lambda *args: {'routes': guides})
    calls = []

    def engineer(guide, pipe, color, collision_model, recover_sleeves=False):
        calls.append((guide['name'], recover_sleeves))
        if not recover_sleeves and guide['name'] == 'first':
            raise SleeveLayoutSearchError('short sleeve back length', {'aluminum_sleeve_back_length': 1})
        if not recover_sleeves and not second_valid:
            raise RuntimeError('invalid bend')
        return {**guide, 'guide_path': path, 'engineered_path': path,
                'constraint_report': {'valid': (not recover_sleeves or recovery_valid)}}

    monkeypatch.setattr('main3.engineer_pipe_route', engineer)
    result = run_multi_pipe(config, output_root=tmp_path, skip_catia=True, write_html=False)
    assert calls == [('first', False), ('second', False)] + ([] if second_valid else [('first', True)])
    assert result['routes'][0]['exportable'] is (second_valid or recovery_valid)
    if second_valid or recovery_valid:
        assert result['routes'][0]['name'] == ('second' if second_valid else 'first')
    assert result['manifest']['pipes'][0]['failed_candidates'][0]['hose_candidate_rejections'] == {
        'aluminum_sleeve_back_length': 1}


@pytest.mark.parametrize("enabled,slacks,lengths,chosen", [(True, [0., 36., 45.], [301., 302., 303.], 1),
    (True, [0., 21., 12.], [301., 302., 303.], 1), (False, [0., 36., 45.], [301., 302., 303.], 0),
    (None, [35., 4., 8.], [340., 320., 300.], 2)])
def test_installation_slack_preference_among_formal_guides(monkeypatch, tmp_path, enabled, slacks, lengths, chosen):
    from multi_pipeline import run_multi_pipe
    from pipe_config import RunConfig
    path = [[0., 0., 0.], [300., 0., 0.]]
    config = RunConfig.from_dict({"pipes": [{"pipe_id": "A", "pipe_spec": "metal_9",
        "start": path[0], "goal": path[1], "start_dir": [10.,0.,0.], "goal_dir": [310.,0.,0.],
        "engineering_parameters": {} if enabled is None else {"hose_slack_preferred": enabled}}]})
    section = {"free_regions": [{"polygon": [[-400,-400],[400,-400],[400,400],[-400,400]]}]}
    monkeypatch.setattr("main1.build_shared_space", lambda *args: {"x_sections":[section], "y_sections":[section]})
    guides = [{"name": str(i), "path": path, "pipe_id": "A"} for i in range(len(slacks))]
    monkeypatch.setattr("main2.plan_pipe_routes", lambda *args: {"routes": guides})
    def engineer(guide, pipe, **kwargs):
        report = {"kind": "hose", "spline_report": {"slack_mm": slacks[int(guide["name"])]}}
        return {**guide, "guide_path": path, "engineered_path": path, "constraint_report": {"valid": True},
                "engineered_length": lengths[int(guide["name"])],
                "hose_layout": {"components": [report]}}
    monkeypatch.setattr("main3.engineer_pipe_route", engineer)
    result = run_multi_pipe(config, output_root=tmp_path, skip_catia=True, write_html=False)
    assert result["routes"][0]["name"] == str(chosen)


def test_natural_hose_turn_can_trade_limited_length_without_rewarding_detours_or_extra_slack():
    from multi_pipeline import finished_route_rank

    def route(length, turn, *, natural=True, soft=0):
        radians = math.radians(turn)
        controls = [[0, 0, 0], [1, 0, 0], [10, 0, 0], [10+math.cos(radians), math.sin(radians), 0]]
        part = {"kind": "hose", "segments": [{"control_points": controls}],
                "spline_report": {"is_straight": False, "slack_mm": 51., "minimum_mm": 45.}}
        return {"engineered_length": length, "metal_bend_count": 4, "collision_report": {"soft_bad_segments": soft},
                "hose_layout": {"components": [part], "position_search": {
                    "termination": "natural_bend" if natural else "slack_reshape", "source_bends_replaced": 1}}}

    direct = finished_route_rank(route(1186., 0.))
    assert finished_route_rank(route(1209., 60.)) < direct
    assert finished_route_rank(route(1250., 8.)) > direct
    assert finished_route_rank(route(1209., 60., natural=False)) > direct
    assert finished_route_rank(route(1170., 60., soft=1)) > direct


def test_corridor_search_receives_certified_neighbours_after_all_local_retries(monkeypatch, tmp_path):
    from main3 import SleeveLayoutSearchError
    from multi_pipeline import run_multi_pipe
    from pipe_config import RunConfig

    config = RunConfig.from_dict({'pipes': [
        {'pipe_id': name, 'pipe_spec': 'metal_9', 'start': [0., y, 0.], 'goal': [300., y, 0.],
         'start_dir': [10., y, 0.], 'goal_dir': [310., y, 0.]}
        for name, y in [('A', 0.), ('B', 50.)]]})
    section = {'free_regions': [{'polygon': [[-400,-400], [400,-400], [400,400], [-400,400]]}]}
    monkeypatch.setattr('main1.build_shared_space', lambda *a: {'x_sections': [section], 'y_sections': [section]})
    def plan(space, pipe, **kwargs):
        return {'routes': [{'name': name, 'path': [pipe.start, pipe.goal]} for name in ('first', 'same')]}
    monkeypatch.setattr('main2.plan_pipe_routes', plan)
    stages = []
    def engineer(guide, pipe, color, collision_model, *, recover_sleeves=False,
                 recovery_stage=None, reserved_hose_routes=()):
        if pipe.pipe_id == 'B':
            stages.append(recovery_stage)
            if recovery_stage != 'corridor':
                raise SleeveLayoutSearchError('直套邻近空间不足')
            assert [(p.pipe_id, r['formal_valid']) for p, r in reserved_hose_routes] == [('A', True)]
        return {**guide, 'pipe_id': pipe.pipe_id, 'guide_path': guide['path'], 'engineered_path': guide['path'],
                'constraint_report': {'valid': True}}
    monkeypatch.setattr('main3.engineer_pipe_route', engineer)
    result = run_multi_pipe(config, output_root=tmp_path, skip_catia=True, write_html=False)
    assert stages == [None, None, 'short', 'short', 'extended', 'extended', 'corridor']
    assert result['manifest']['status'] == 'completed'
