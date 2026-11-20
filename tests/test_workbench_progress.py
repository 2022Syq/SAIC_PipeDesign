"""Progress is based on completed objects and cannot complete an unsuccessful job."""
from contextlib import nullcontext
from types import SimpleNamespace
import threading

from pipe_ui import app, catia_references as refs
from pipe_ui.progress import job_reporter, report


def test_planner_counts_finished_sections_before_route_and_save(tmp_path):
    bench = app.Workbench.__new__(app.Workbench)
    bench.lock = threading.RLock()
    bench.job = {"status": "running"}
    manifest = tmp_path / "manifest.json"
    log = tmp_path / "planning.log"
    app.write_json(manifest, {"pipe_count": 2, "pipes": []})
    log.write_bytes(b"[SECTION]   2/10\r[SECTION]   4/10")
    bench.update_planning_progress(manifest, log)
    assert bench.job["progress"] == {"message": "正在构建环境规划截面", "completed": 4, "total": 10}
    assert bench.job["progress_unit"] == "个截面"
    first = bench.job["percent"]
    app.write_json(manifest, {"pipe_count": 2, "pipes": [
        {"pipe_id": "A", "status": "completed"}, {"pipe_id": "B", "status": "running",
         "progress": {"message": "搜索少转折方案", "fraction": .28}}]})
    bench.update_planning_progress(manifest, log)
    assert bench.job["progress"]["completed"] == 1
    assert bench.job["progress"]["message"] == "B · 搜索少转折方案"
    assert bench.job["percent"] == int(35+45*(1+.28)/2)
    assert first < bench.job["percent"] < 100


def test_measurement_counts_distinct_features_across_overlapping_scopes(monkeypatch):
    context = SimpleNamespace(occurrence="Part")
    child = SimpleNamespace(HybridShapes=["P", "Q"])
    parent = SimpleNamespace(HybridShapes=["R"])
    scopes = [({"id": "all", "tree_path": "Part"}, context, parent),
              ({"id": "set", "tree_path": "Part/Set"}, context, child)]
    monkeypatch.setattr(refs, "_document", lambda path: nullcontext(object()))
    monkeypatch.setattr(refs, "_source", lambda _: {})
    monkeypatch.setattr(refs, "_scopes", lambda *args, **kwargs: iter(scopes))
    monkeypatch.setattr(refs, "_sets", lambda container, path: [(child, "Part/Set")] if container is parent else [])
    monkeypatch.setattr(refs, "_count", len)
    monkeypatch.setattr(refs, "_item", lambda shapes, index: shapes[index-1])
    monkeypatch.setattr(refs, "_measure_candidate", lambda source, context, shape, path, scan: shape)
    messages = []
    token = job_reporter.set(lambda *fields: messages.append(fields))
    try:
        result = refs.read_references(None, ["all", "set"])
    finally:
        job_reporter.reset(token)
    assert result["candidates"] == ["R", "P", "Q"]
    assert [(m[2], m[3]) for m in messages if m[4] == "个几何对象"] == [(0, 3), (1, 3), (2, 3), (3, 3)]


def test_save_error_preserves_last_checkpoint_and_start_time(tmp_path, monkeypatch):
    bench = app.Workbench.__new__(app.Workbench)
    bench.lock = threading.RLock()
    bench.job = {"status": "running", "started_at": 10., "action": "plan"}
    bench.revision = 7
    monkeypatch.setattr(app, "OUTPUT", tmp_path)

    def failed(_):
        report("正在保存工程", 96)
        raise OSError("保存失败")

    bench.do_plan = failed
    bench._execute("plan", {})
    assert bench.job["status"] == "error" and bench.job["percent"] == 96
    assert bench.job["progress"]["message"] == "正在保存工程"
    assert bench.job["started_at"] == 10. and bench.revision == 7
    assert not bench.job["cancelled"]
