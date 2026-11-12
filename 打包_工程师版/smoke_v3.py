"""Exercise the published v3 executable through HTTP and its real planner worker.

This records checks of the supplied project; it never calls CATIA. Use a new
output directory for each build. --keep-service leaves only this test server
running so the CATIA validation owner can finish a real export via the API.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import time
import urllib.error
import urllib.request


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def write(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    for name in ("exe", "config", "routes", "model-dir", "space", "output"):
        parser.add_argument("--"+name, type=Path, required=True)
    parser.add_argument("--port", type=int, default=18835)
    parser.add_argument("--skip-worker", action="store_true")
    parser.add_argument("--skip-optimization", action="store_true")
    parser.add_argument("--keep-service", action="store_true")
    args = parser.parse_args()
    for name in ("exe", "config", "routes", "model_dir", "space", "output"):
        setattr(args, name, getattr(args, name).resolve())
    args.output.mkdir(parents=True, exist_ok=True)
    package = args.exe.parent
    project = {"schema_version": "3.0", "config": read(args.config),
               "routes": read(args.routes)["routes"], "model_dir": str(args.model_dir),
               "space_path": str(args.space), "constraint_version": "v3"}
    project_path = args.output / "input_project.json"
    write(project_path, project)
    empty = args.output / "empty_model"
    empty.mkdir(exist_ok=True)
    url = f"http://127.0.0.1:{args.port}"
    report = {"exe": str(args.exe), "exe_sha256": hashlib.sha256(args.exe.read_bytes()).hexdigest(),
              "mode": "frozen HTTP plus fresh planner search; no CATIA calls",
              "project": str(project_path), "checks": {}}
    checks = report["checks"]

    def get(path):
        with urllib.request.urlopen(url+path, timeout=60) as response:
            return json.load(response)

    def state():
        return get("/api/state")

    def action(name, payload=None, *, expect_failure=False, timeout=600):
        current = state()
        request = urllib.request.Request(url+"/api/"+name,
            json.dumps({**(payload or {}), "revision": current["revision"]}).encode(),
            headers={"Content-Type": "application/json", "X-Workbench-Token": current["token"]})
        with urllib.request.urlopen(request, timeout=60) as response:
            json.load(response)
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            job = get("/api/job")
            if job["status"] != "running":
                if expect_failure:
                    assert job["status"] == "error", job
                else:
                    assert job["status"] == "done", job
                return job
            time.sleep(.25)
        raise TimeoutError(f"{name} exceeded {timeout} seconds; inspect service log")

    log = (args.output / "http.log").open("w", encoding="utf-8")
    process = subprocess.Popen([str(args.exe), "--no-browser", "--port", str(args.port),
        "--config", str(args.config), "--model-dir", str(empty)], cwd=package,
        stdout=log, stderr=subprocess.STDOUT,
        creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
    report["service"] = {"pid": process.pid, "url": url}
    success = False
    try:
        for _ in range(240):
            try:
                state()
                break
            except (OSError, urllib.error.URLError):
                if process.poll() is not None:
                    raise RuntimeError("frozen HTTP process exited; inspect http.log")
                time.sleep(.25)
        else:
            raise TimeoutError("frozen HTTP startup timed out")
        action("open_project", {"path": str(project_path)})
        opened = state()
        write(args.output / "opened_state.json", opened)
        route = opened["routes"][0]
        pipe_id = route["pipe_id"]
        assert route["constraint_version"] == "v3" and route["exportable"], route.get("warnings")
        parameters = {row["label"]: row for row in route["parameters"]}
        assert "弯曲数量（含胶管）" in parameters
        assert parameters["胶管内径"]["actual"] > 0
        assert parameters["胶管曲率校核状态"]["actual"] == "通过"
        checks["real_project_open"] = {"pipe_id": pipe_id, "route_version": route["route_version"],
            "bend_count": parameters["弯曲数量（含胶管）"]["actual"]}

        # A nonzero hose slide changes real material boundaries on a straight
        # region while leaving fixed engineering interfaces intact.
        hose = route["hose"]
        action("edit", {"pipe_id": pipe_id, "edit": {"kind": "hose",
               "center": hose["position_s_mm"]-1., "length": hose["hose_length_mm"]}})
        applied = state()
        assert applied["routes"][0]["exportable"]
        assert applied["routes"][0]["route_version"] != route["route_version"]
        checks["legal_hose_slide"] = {"delta_mm": -1., "length_change_mm": 0., "saved": applied["saved"]}
        failed = action("edit", {"pipe_id": pipe_id, "edit": {"kind": "hose",
            "center": hose["position_s_mm"]-1., "length": 99.}}, expect_failure=True)
        rejected = state()
        assert rejected["routes"] == applied["routes"] and rejected["saved"] == applied["saved"]
        checks["illegal_edit_atomic_rejection"] = {"message": failed["message"], "unchanged": True}

        if not args.skip_optimization:
            # Use a genuine position change on the real PIPE_01 aluminium span.
            # This preference can legitimately exhaust; record that explicitly.
            current_route = applied["routes"][0]
            station = 420.
            geometry = current_route["editGeometry"]
            segment = next(s for s in geometry if s["type"] == "line" and
                           s["startStation"] <= station <= s["startStation"]+s["length"])
            fraction = (station-segment["startStation"])/segment["length"]
            point = [a+fraction*(b-a) for a, b in zip(segment["start"], segment["end"])]
            point[2] += 3.
            draft = {"kind": "batch", "points": [{"id": "frozen-waypoint", "station": station, "point": point}],
                     "remove_ids": [], "settings": {"influence_mm": 60., "tolerance_mm": .1, "max_deviation_mm": 10.}}
            try:
                action("optimize", {"pipe_id": pipe_id, "edit": draft, "settings": draft["settings"]})
            except AssertionError as exc:
                assert state()["routes"] == applied["routes"]
                checks["real_draft_optimization"] = {"status": "exhausted", "reason": str(exc)}
            else:
                candidate = state()
                assert candidate["routes"] == applied["routes"]
                assert candidate["optimization_candidate"]["route"]["exportable"]
                action("accept_optimization", {"edit": draft})
                checks["real_draft_optimization"] = {"status": "accepted", "report": candidate["optimization_candidate"]["report"]}

        costs = action("cost_export")["result"]
        with urllib.request.urlopen(url+costs["download"], timeout=60) as response:
            data = response.read()
        (args.output / "material_costs.xlsx").write_bytes(data)
        from openpyxl import load_workbook
        book = load_workbook(io.BytesIO(data), data_only=True)
        assert book.sheetnames == ["材料参数表", "成本明细", "汇总"]
        saved_state = state()
        saved_project = Path(saved_state["saved"]) / "ui_project.json"
        saved = read(saved_project)
        assert saved["constraint_version"] == "v3"
        for component in saved["routes"][0]["component_segments"]:
            assert abs(component["outer_diameter"]-component["inner_diameter"]-2*component["wall_thickness"]) < 1e-6
        checks["cost_xlsx"] = {"bytes": len(data), "sheets": book.sheetnames, "project": str(saved_project)}
        action("open_project", {"path": str(saved_project)})
        reopened = state()
        assert reopened["routes"][0]["route_version"] == saved_state["routes"][0]["route_version"]
        assert reopened["routes"][0]["exportable"]
        checks["save_reopen"] = {"route_version": reopened["routes"][0]["route_version"], "same": True}
        write(args.output / "final_state.json", reopened)

        if not args.skip_worker:
            run_id = "frozen_pipe01"
            with (args.output / "worker.log").open("w", encoding="utf-8") as worker_log:
                subprocess.run([str(args.exe), "-m", "pipe_ui.plan_worker", "--config", str(args.config),
                    "--model-dir", str(args.model_dir), "--output-root", str(args.output), "--run-id", run_id,
                    "--reuse-space-json", str(args.space)], cwd=package, stdout=worker_log,
                    stderr=subprocess.STDOUT, check=True,
                    creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
            manifest = read(args.output / run_id / "manifest.json")
            assert manifest["status"] == "completed" and all(p["formal_valid"] for p in manifest["pipes"])
            routes = read(args.output / run_id / "routes_engineered.json")["routes"]
            assert all(r["constraint_version"] == "v3" for r in routes)
            assert all(len(c["segments"]) == 1 and c["segments"][0]["type"] == "spline"
                       for r in routes for c in r["component_segments"] if c["kind"] == "hose")
            checks["fresh_frozen_planning"] = {"status": manifest["status"], "timing": manifest.get("timing"),
                "pipes": [{"pipe_id": p["pipe_id"], "formal_valid": p["formal_valid"],
                           "timing": p.get("timing_seconds")} for p in manifest["pipes"]]}
        report["status"] = "completed"
        success = True
    except Exception as exc:
        report.update(status="failed", error=str(exc))
        raise
    finally:
        report["service"]["left_running"] = bool(success and args.keep_service)
        write(args.output / "report.json", report)
        if not (success and args.keep_service) and process.poll() is None:
            process.terminate()
            process.wait(timeout=30)
        log.close()
        print(json.dumps({"status": report.get("status"), "report": str(args.output / "report.json"),
                          "service": report["service"]}, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
