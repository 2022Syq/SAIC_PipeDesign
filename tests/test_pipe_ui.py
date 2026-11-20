"""Editing invariants: fixed constraints, material intervals and truthful export gates."""
import copy
import json
import math
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import numpy as np

from pipe_config import PipeInstance, RunConfig
from pipe_ui.engineering import (default_hose, refresh_route, edit_route, hose_entry,
                                 fixed_intervals, parameter_rows, check_pairs, route_view, with_specs)
from pipe_ui.geometry import RouteCurve
from main4 import create_catia_part


def open_model():
    from main2 import DualSectionModel
    from shapely.geometry import box
    return DualSectionModel(
        [{"axis":"x","value":0.,"polys":[box(-2000,-2000,2000,2000)],"raw":{}}],
        [{"axis":"y","value":0.,"polys":[box(-2000,-2000,2000,2000)],"raw":{}}])


def straight_pipe(pipe_id="A", y=0, guardian=False, model=None):
    pipe = PipeInstance.from_dict(dict(pipe_id=pipe_id, pipe_spec="metal_9",
        start=[0,y,0], goal=[600,y,0], start_dir=[10,y,0], goal_dir=[610,y,0],
        required_hangers=[dict(name="GUADIAN_01#1", point=[300,y,0])] if guardian else [],
        pipe_segments=[default_hose("metal_9")]))
    segments = [dict(type="line", start=[0,y,0], end=[300,y,0]),
                dict(type="line", start=[300,y,0], end=[600,y,0])]
    route = dict(pipe_id=pipe_id, name=pipe_id, segments=segments)
    entry = {**default_hose("metal_9"), "position_s_mm": 450.}
    return pipe, refresh_route(route, pipe, entry, model)


def curved_hose_pipe(model=None):
    pipe = PipeInstance.from_dict(dict(pipe_id="A", pipe_spec="metal_9",
        start=[0,0,0], goal=[300,300,0], start_dir=[10,0,0], goal_dir=[300,310,0],
        pipe_segments=[default_hose("metal_9")]))
    segments = [dict(type="line",start=[0,0,0],end=[200,0,0]),
                dict(type="arc",start=[200,0,0],end=[300,100,0],center=[200,100,0],radius=100.,angle_deg=90.),
                dict(type="line",start=[300,100,0],end=[300,300,0])]
    entry = {**default_hose("metal_9"), "position_s_mm": 200+25*math.pi, "hose_length_mm": 50*math.pi}
    return pipe, refresh_route(dict(pipe_id="A",segments=segments),pipe,entry,model)


class PipeUiTests(unittest.TestCase):
    def test_hose_installation_slack_is_an_optional_per_pipe_preference(self):
        pipe, _ = straight_pipe()
        other, _ = straight_pipe("B")
        config = RunConfig((pipe, other))
        selections = {"A": "metal_9", "B": "metal_9"}
        result = with_specs(config, selections, {"A": {"hose_slack_preferred": True}})
        choices = [next(row for row in parameter_rows(p) if row["actual_key"] == "hose_slack_preferred")
                   for p in result.pipes]
        self.assertEqual([row["actual"] for row in choices], [True, False])
        self.assertEqual(choices[0]["input_type"], "checkbox")
        with self.assertRaisesRegex(ValueError, "开或关"):
            with_specs(config, selections, {"A": {"hose_slack_preferred": "false"}})

    def test_catpart_model_imports_as_one_whole_environment_object(self):
        from pipe_ui.app import Workbench
        app = Workbench.__new__(Workbench)
        app.stage = "configure"
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "front.CATPart"
            source.touch()
            parts = [{"name": "front.igs", "id": "part", "label": "front"}]
            with patch("pipe_ui.app.OUTPUT", Path(directory) / "output"), \
                    patch("pipe_ui.catia_environment.export_flat_catpart", return_value={"parts": parts}) as export, \
                    patch.object(app, "_adopt_environment") as adopt:
                result = app.do_choose_model({"path": str(source)})
            self.assertTrue(result["reset_models"])
            self.assertNotIn("selection_required", result)
            self.assertIn("整体", result["message"])
            self.assertIsNone(app.pending_environment_source)
            self.assertEqual(export.call_args.args[0], source.resolve())
            self.assertEqual(adopt.call_args.args[1], parts)

    def test_flat_iges_import_keeps_one_file_without_component_discovery(self):
        from pipe_ui.app import Workbench
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "flat.igs"
            source.write_bytes(b"whole neutral geometry")
            output = Path(directory) / "out"
            output.mkdir()
            parts = Workbench._import_environment_source(source, output)
            self.assertEqual(len(parts), 1)
            self.assertEqual(parts[0]["name"], "flat.igs")
            self.assertEqual((output / "flat.igs").read_bytes(), source.read_bytes())

    def test_catpart_update_keeps_only_explicit_legacy_body_compatibility(self):
        from pipe_ui.app import Workbench
        source = Path("replacement.CATPart").resolve()
        parts = [{"name": "part.igs"}]
        with patch("pipe_ui.catia_environment.export_flat_catpart", return_value={"parts": parts}) as whole, \
                patch("pipe_ui.catia_environment.export_environment_parts", return_value={"parts": parts}) as legacy:
            refs = [f"{source}::Body/ExistingBody"]
            self.assertEqual(Workbench._import_environment_source(source, "out", selected_refs=refs), parts)
            legacy.assert_called_once_with(source, Path("out"), selected_refs=refs)
            whole.assert_not_called()
            self.assertEqual(Workbench._import_environment_source(source, "out", selected_refs=[f"{source}::Part"]), parts)
            whole.assert_called_once_with(source, Path("out"))

    def test_parameter_edits_are_saved_and_reach_engineering_profile(self):
        from main3 import make_engineering_params
        pipe, _ = straight_pipe()
        config = with_specs(RunConfig((pipe,)), {"A": "metal_9"}, {"A": {
            "metal_outer_diameter": 10,
            "metal_inner_diameter": 7.5,
            "metal_bend_radius_minimum": 18,
            "bend_angle_minimum": 8,
            "required_clearance": 2,
        }})
        edited = config.pipes[0]
        self.assertEqual(edited.planning_radius, 5)
        self.assertEqual(edited.required_clearance, 2)
        profile = make_engineering_params(edited)["constraint_profile"]
        self.assertEqual(profile["minimum_bend_radius"], 18)
        self.assertEqual(profile["bend_angle_minimum"], 8)
        self.assertTrue(any(row["actual_key"] == "metal_outer_diameter" for row in parameter_rows(edited)))

    def test_max_bend_angle_and_sampling_parameters_are_per_pipe_and_bounded(self):
        pipe, _ = straight_pipe()
        config = with_specs(RunConfig((pipe,)), {"A": "metal_9"}, {"A": {
            "bend_angle_maximum": 75,
            "display_sample_step_mm": 12,
            "collision_sample_step_mm": 8,
        }})
        values = config.pipes[0].engineering_parameters
        self.assertEqual(values["bend_angle_maximum"], 75)
        self.assertEqual(values["display_sample_step_mm"], 12)
        self.assertEqual(values["collision_sample_step_mm"], 8)
        rows = parameter_rows(config.pipes[0])
        self.assertTrue(any(row["actual_key"] == "bend_angle_maximum" for row in rows))
        for key, value in (("bend_angle_maximum", 0), ("bend_angle_maximum", 180), ("display_sample_step_mm", 2),
                           ("collision_sample_step_mm", 9)):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                with_specs(RunConfig((pipe,)), {"A": "metal_9"}, {"A": {key: value}})

    def test_metal_saaa_radius_and_hose_strict_3d_are_separate(self):
        pipe, _ = straight_pipe()
        with self.assertRaisesRegex(ValueError, "SAAA"):
            with_specs(RunConfig((pipe,)), {"A": "metal_9"}, {"A": {"metal_bend_radius_minimum": 14}})
        for key in ("hose_bend_radius_minimum", "hose_bend_radius_recommended"):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "不支持.*"+key):
                with_specs(RunConfig((pipe,)), {"A": "metal_9"}, {"A": {key: 999}})
        from v3_geometry import effective_specs
        specs = effective_specs("metal_9", "hose_8DE3", {"hose_outer_diameter":16.,
            "hose_inner_diameter":10., "hose_wall_thickness":3., "hose_bend_radius_minimum":999.})
        self.assertEqual(specs["hose_8DE3"]["minimum_bend_radius"],48.)

    def test_refresh_replaces_stale_maximum_bend_limit_for_cad_export(self):
        pipe, route = straight_pipe()
        configured = with_specs(RunConfig((pipe,)), {"A": "metal_9"}, {"A": {"bend_angle_maximum": 120}}).pipes[0]
        route["physical_max_bend_angle_deg"] = 90.0
        refreshed = refresh_route(route, configured, hose_entry(route, configured))
        self.assertEqual(refreshed["physical_max_bend_angle_deg"], 120.0)

    def test_pair_check_keeps_bend_failures_non_exportable_but_preserves_other_warnings(self):
        pipe, route = straight_pipe()
        route["constraint_report"]["hard_failures"] = [{"rule": "bend_angle_maximum", "actual_deg": 120, "maximum_deg": 90}]
        route["exportable"] = True
        check_pairs([route], RunConfig((pipe,)))
        self.assertFalse(route["exportable"])
        route["constraint_report"]["hard_failures"] = [{"rule": "hose_length"}]
        check_pairs([route], RunConfig((pipe,)))
        self.assertFalse(route["exportable"])

    def test_display_sampling_is_sparser_than_collision_sampling(self):
        pipe = PipeInstance.from_dict(dict(pipe_id="A", pipe_spec="metal_9",
            start=[-100, 0, 0], goal=[50, 450, 0], start_dir=[-90, 0, 0], goal_dir=[50, 460, 0],
            required_hangers=[], pipe_segments=[default_hose("metal_9")]))
        segments = [
            dict(type="line", start=[-100,0,0], end=[0,0,0]),
            dict(type="arc", center=[0, 50, 0], radius=50., angle_deg=90.,
                 start=[0, 0, 0], end=[50, 50, 0]),
            dict(type="line", start=[50, 50, 0], end=[50, 450, 0]),
        ]
        route = {"pipe_id": "A", "name": "A", "segments": segments}
        entry = {**default_hose("metal_9"), "position_s_mm": 350., "hose_length_mm": 120.}
        checked = refresh_route(route, pipe, entry)
        view = route_view(checked, pipe)
        self.assertLess(len(view["path"]), len(checked["collision_path"]))
        self.assertEqual(len(checked["collision_path"]), len(RouteCurve(checked["segments"]).sample(8., 2.)[0]))
        self.assertEqual(checked["engineered_path"], checked["collision_path"])
        self.assertEqual(len(view["path"]), len(RouteCurve(checked["segments"]).sample(8., 4.)[0]))
        for component in checked["component_segments"]:
            np.testing.assert_allclose(component["path"][0], component["segments"][0]["start"], atol=1e-10)
            np.testing.assert_allclose(component["path"][-1], component["segments"][-1]["end"], atol=1e-10)
            self.assertEqual(len(component["path"]), len(RouteCurve(component["segments"]).sample(8., 2.)[0]))

    def test_planning_progress_reports_only_recorded_completions(self):
        from pipe_ui.app import Workbench, write_json
        app = Workbench.__new__(Workbench)
        app.lock = threading.RLock(); app.job = {"status": "running"}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "manifest.json"
            write_json(path, {"pipe_count": 4, "pipes": [
                {"pipe_id": "A", "status": "completed"},
                {"pipe_id": "B", "status": "diagnostic_failed"},
                {"pipe_id": "C", "status": "running"}]})
            app.update_planning_progress(path)
            self.assertEqual(app.job["progress"], {"message": "正在规划 C", "completed": 1, "total": 4})
            # The manifest can briefly be incomplete while the worker writes it.
            path.write_text('{"pipes":', encoding="utf-8")
            app.update_planning_progress(path)
            self.assertEqual(app.job["progress"]["completed"], 1)

    def test_failed_plan_names_only_affected_pipes_and_the_failure_stage(self):
        from pipe_ui.app import Workbench, write_json
        complete = {"pipe_id": "PIPE_01", "segments": [{"type": "line"}]}
        pipe = straight_pipe("PIPE_02")[0]
        config = with_specs(RunConfig((pipe,)), {pipe.pipe_id: pipe.pipe_spec},
                            {pipe.pipe_id: {"sleeve_axis_clearance_minimum": 73.0}})
        with tempfile.TemporaryDirectory() as directory:
            run_dir = Path(directory)
            Workbench._require_editable_plan([complete], run_dir, config)
            write_json(run_dir / "manifest.json", {"pipes": [
                {"pipe_id": "PIPE_02", "failed_candidates": [
                    {"stage": "engineering", "reason": "old; hose_candidate_rejections={'铝套所在区间不是直线': 144}"},
                    {"stage": "engineering", "reason": "old; hose_candidate_rejections={}"},
                    {"stage": "engineering", "hose_candidate_rejections": {"aluminum_sleeve_axis_clearance": 81}},
                    {"stage": "engineering", "hose_candidate_rejections": {
                        "aluminum_sleeve_axis_clearance": 90, "aluminum_sleeve_back_length": 65}},
                    {"name": "candidate_5", "stage": "engineering", "reason": "candidate_5: 挂点顺序不符"}]},
                {"pipe_id": "PIPE_04", "blocking_reasons": ["inter_pipe_conflict"]}]})
            routes = [complete, {"pipe_id": "PIPE_02", "segments": [{"type": "line"}],
                                 "diagnostic_only": True, "engineering_fallback_reason": "铝套所在区间不是直线"},
                      {"pipe_id": "PIPE_03", "segments": [], "reason": "指定挂点不可达"},
                      {"pipe_id": "PIPE_04", "diagnostic_only": True}]
            with self.assertRaises(ValueError) as failure:
                Workbench._require_editable_plan(routes, run_dir, config)
            message = str(failure.exception)
            self.assertNotIn("PIPE_01", message)
            self.assertIn("PIPE_02 工程曲线重建失败：铝套所在区间不是直线", message)
            self.assertEqual(message.count("铝套轴线净距低于 73 mm"), 1)
            self.assertIn("铝套背部直线不足", message)
            self.assertIn("挂点顺序不符", message)
            self.assertNotIn("hose_candidate_rejections", message)
            self.assertIn("PIPE_03 引导路径规划失败：指定挂点不可达", message)
            self.assertIn("PIPE_04 工程校核失败：管间净距不足", message)
            self.assertIn(str(run_dir), message)

    def test_step_navigation_preserves_completed_geometry_and_collision_context(self):
        from pipe_ui.app import Workbench, read_json
        pipe, route = straight_pipe(guardian=True)
        app = Workbench.__new__(Workbench)
        app.point_source = "original-points.json"
        app.config = RunConfig((pipe,)); app.routes = [route]; app.stage = "edit"
        app.space_path = "original-space.json"; app.models_by_pipe = {"A": "model"}
        app.model_dir = Path("original-model-dir"); app.saved = None
        app.result_project = None
        app.lock = threading.RLock(); app.token = "test"; app.revision = 0
        app.job = {"status": "idle"}
        original_config = app.config
        original_routes, original_models = app.routes, app.models_by_pipe
        with tempfile.TemporaryDirectory() as directory, patch("pipe_ui.app.OUTPUT", Path(directory)):
            app.do_configure({})
            saved = read_json(Path(app.saved) / "ui_project.json")
            self.assertEqual(saved["routes"], [route])
            self.assertEqual(saved["space_path"], "original-space.json")
            self.assertEqual(saved["config"]["pipes"][0]["required_hangers"][0]["name"], "GUADIAN_01#1")
            state = app.snapshot()
            self.assertEqual(state["stage"], "configure")
            self.assertEqual(state["routes"], [])
            self.assertTrue(state["has_result"])
            # Refresh/repeated step-1 selection must not overwrite the completed result.
            saved_path = app.result_project
            app.do_configure({})
            self.assertEqual(app.result_project, saved_path)
            with patch.object(app, "do_open_project", side_effect=AssertionError("unneeded reload")):
                app.do_resume_result({})
            state = app.snapshot()
            self.assertEqual(state["stage"], "edit")
            self.assertEqual(len(state["routes"]), 1)
        self.assertIs(app.config, original_config)
        self.assertEqual(app.model_dir, Path("original-model-dir"))
        self.assertIs(app.routes, original_routes)
        self.assertEqual(app.space_path, "original-space.json")
        self.assertIs(app.models_by_pipe, original_models)

    def test_new_endpoint_input_can_return_to_complete_original_project(self):
        from pipe_ui.app import Workbench
        pipe, route = straight_pipe()
        app = Workbench.__new__(Workbench)
        app.point_source = "original-points.json"
        app.config = RunConfig((pipe,)); app.routes = [route]; app.stage = "edit"
        app.space_path = "original-space.json"; app.models_by_pipe = {}
        app.model_dir = Path("original-model-dir"); app.saved = None
        app.result_project = None
        points = {"pipes": [dict(pipe_id="B",start=[0,50,0],goal=[600,50,0],
                  start_dir=[10,50,0],goal_dir=[610,50,0])], "guardians": []}
        with tempfile.TemporaryDirectory() as directory, patch("pipe_ui.app.OUTPUT", Path(directory)):
            app.do_configure({})
            saved_path = app.result_project
            with patch("pipe_ui.app.measure_sources", return_value=points):
                app.do_import_catia({"sources": [{"document": "new-points.CATPart"}]})
            self.assertEqual(app.config.pipes[0].pipe_id, "B")
            self.assertEqual(app.point_source, "new-points.CATPart")
            self.assertEqual(app.routes, [])
            self.assertEqual(app.result_project, saved_path)
            with patch.object(app, "_load_collision_models", return_value={}):
                app.do_resume_result({})
            self.assertEqual(app.stage, "edit")
            self.assertEqual(app.config.pipes[0].pipe_id, "A")
            self.assertEqual(app.point_source, "original-points.json")
            self.assertEqual(app.space_path, "original-space.json")
            self.assertEqual(app.routes[0]["segments"], route["segments"])

    def test_importing_old_single_hanger_keeps_it_as_a_candidate(self):
        from pipe_ui.app import Workbench
        pipes = [straight_pipe("PIPE_01", guardian=True)[0]]
        pipes.extend(straight_pipe(f"PIPE_0{index}", y=index * 50)[0] for index in range(2, 5))
        app = Workbench.__new__(Workbench)
        app.stage = "configure"
        app.config = RunConfig(tuple(pipes))
        app.routes = []
        app.space_path = None
        app.models_by_pipe = {}
        app.point_source = "original-points.json"
        points = {
            "pipes": [{
                "pipe_id": "PIPE_01",
                "start": [10, 0, 0],
                "goal": [610, 0, 0],
                "start_dir": [20, 0, 0],
                "goal_dir": [620, 0, 0],
            }],
            "guardians": [{"name": "GUADIAN_01#1", "point": [310, 0, 0]}],
        }
        with tempfile.TemporaryDirectory() as directory, patch("pipe_ui.app.OUTPUT", Path(directory)), \
                patch("pipe_ui.app.measure_sources", return_value=points):
            app.do_import_catia({"sources": [{"document": "product.CATPart"}]})
        self.assertEqual([pipe.pipe_id for pipe in app.config.pipes], ["PIPE_01"])
        self.assertEqual(app.config.pipes[0].required_hangers, ())
        self.assertEqual(app.config.pipes[0].clamp_segments, ())
        candidate = next(p for p in app.endpoint_draft["candidates"] if p["name"] == "GUADIAN_01#1")
        self.assertEqual(candidate["point"], [310., 0., 0.])

    def test_importing_unbound_named_point_does_not_assign_a_clamp(self):
        from pipe_ui.app import Workbench
        pipe = straight_pipe("PIPE_01", guardian=True)[0]
        other = straight_pipe("PIPE_02", y=50)[0]
        app = Workbench.__new__(Workbench)
        app.stage = "configure"
        app.config = RunConfig((pipe, other))
        app.routes = []
        app.space_path = None
        app.models_by_pipe = {}
        points = {
            "pipes": [{
                "pipe_id": "PIPE_01",
                "start": [10, 0, 0],
                "goal": [610, 0, 0],
                "start_dir": [20, 0, 0],
                "goal_dir": [620, 0, 0],
            }],
            "guardians": [{"name": "GUADIAN_99#1", "point": [310, 0, 0]}],
        }
        with tempfile.TemporaryDirectory() as directory, patch("pipe_ui.app.OUTPUT", Path(directory)), \
                patch("pipe_ui.app.measure_sources", return_value=points):
            app.do_import_catia({"sources": [{"document": "product.CATPart"}]})
        self.assertEqual([item.pipe_id for item in app.config.pipes], ["PIPE_01"])
        self.assertEqual(app.config.pipes[0].clamp_segments, ())
        self.assertIn("GUADIAN_99#1", [p["name"] for p in app.endpoint_draft["candidates"]])

    def test_step_three_is_unavailable_before_any_completed_result(self):
        from pipe_ui.app import Workbench
        app = Workbench.__new__(Workbench)
        app.point_source = "original-points.json"
        app.routes = []; app.result_project = None; app.stage = "configure"
        with self.assertRaisesRegex(ValueError, "尚无已完成"):
            app.do_resume_result({})
        self.assertEqual(app.stage, "configure")

    def test_failed_archive_keeps_current_editing_session(self):
        from pipe_ui.app import Workbench
        app = Workbench.__new__(Workbench)
        app.point_source = "original-points.json"
        app.routes = [{"pipe_id": "A"}]; app.stage = "edit"
        app.space_path = "original-space.json"; app.models_by_pipe = {"A": "model"}
        with patch.object(app, "save_project", side_effect=OSError("disk full")):
            with self.assertRaisesRegex(OSError, "disk full"):
                app.do_configure({})
        self.assertEqual(app.stage, "edit")
        self.assertEqual(app.routes, [{"pipe_id": "A"}])
        self.assertEqual(app.space_path, "original-space.json")
        self.assertEqual(app.models_by_pipe, {"A": "model"})

    def test_failed_open_keeps_existing_collision_space(self):
        from pipe_ui.app import Workbench
        from pipe_ui.engineering import config_payload
        pipe,route=straight_pipe()
        route["constraint_version"] = "v3"
        app=Workbench.__new__(Workbench)
        app.config=RunConfig((pipe,));app.routes=[route];app.stage="edit"
        app.space_path="original-space.json";app.models_by_pipe={"A":"original-model"}
        app.model_dir=Path("original-model-dir");app.saved="original-saved"
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"ui_project.json"
            path.write_text(json.dumps(dict(config=config_payload(app.config),routes=[route],
                model_dir=str(app.model_dir),space_path="new-space.json")),encoding="utf-8")
            with patch.object(app,"_load_collision_models",return_value={"A":"new-model"}), \
                 patch("pipe_ui.app.refresh_route",side_effect=ValueError("invalid route")):
                with self.assertRaisesRegex(ValueError,"invalid route"):
                    app.do_open_project({"path":str(path)})
        self.assertEqual(app.space_path,"original-space.json")
        self.assertEqual(app.models_by_pipe,{"A":"original-model"})
        self.assertEqual(app.routes,[route])
        self.assertEqual(app.saved,"original-saved")

    def test_drag_changes_only_local_geometry_and_keeps_guardian_bridge(self):
        pipe, route = straight_pipe(guardian=True)
        changed = edit_route(route, pipe, dict(kind="route", station=130, delta=[0,12,0], influence=200))
        self.assertTrue(changed["geometry_report"]["valid"])
        self.assertTrue(changed["protected_waypoint_geometry"]["valid"])
        self.assertLess(RouteCurve(changed["segments"]).at(0)[0].dot([1,0,0]), 1e-6)
        self.assertEqual(changed["segments"][-1]["end"], [600,0,0])
        before_hose = next(c for c in route["component_segments"] if c["kind"]=="hose")
        after_hose = next(c for c in changed["component_segments"] if c["kind"]=="hose")
        self.assertEqual(after_hose["segments"],before_hose["segments"])
        self.assertAlmostEqual(hose_entry(changed,pipe)["position_s_mm"],
            450+changed["engineered_length"]-route["engineered_length"])
        self.assertGreater(changed["engineered_length"],route["engineered_length"])
        self.assertEqual(fixed_intervals(route,pipe),[[285,315]])
        # The complete frozen interval remains on the same straight line.
        points=np.array(changed["engineered_path"])
        fixed=points[(points[:,0]>=285)&(points[:,0]<=600)]
        self.assertLess(np.max(np.abs(fixed[:,1:])),1e-8)

    def test_fixed_guardian_drag_is_rejected_without_mutating_route(self):
        pipe, route = straight_pipe(guardian=True)
        original=copy.deepcopy(route)
        with self.assertRaisesRegex(ValueError,"挂点"):
            edit_route(route,pipe,dict(kind="route",station=300,delta=[0,20,0],influence=200))
        self.assertEqual(route,original)

    def test_hose_resize_and_slide_preserves_sleeve_lengths(self):
        pipe,route=straight_pipe()
        changed=edit_route(route,pipe,dict(kind="hose",center=440,length=180,sleeve_length_mm=999))
        parts=[p for p in changed["component_segments"] if p["kind"]!="aluminum"]
        self.assertEqual([(p["kind"],p["start_s"],p["end_s"]) for p in parts],
                         [("sleeve",320,350),("hose",350,530),("sleeve",530,560)])
        self.assertAlmostEqual(sum(p["length_mm"] for p in changed["component_segments"]),600)

    def test_hose_slide_can_reuse_certified_straight_spline_for_new_sleeve(self):
        model=open_model()
        pipe,route=straight_pipe(model=model)
        original=copy.deepcopy(route)
        changed=edit_route(route,pipe,dict(kind="hose",center=400,length=120),model)
        self.assertEqual(route,original)
        self.assertTrue(changed["formal_valid"] and changed["exportable"])
        parts=[p for p in changed["component_segments"] if p["kind"]!="aluminum"]
        self.assertEqual([p["kind"] for p in parts], ["sleeve","hose","sleeve"])
        np.testing.assert_allclose([(p["start_s"],p["end_s"]) for p in parts],
                                   [(310,340),(340,460),(460,490)], atol=1e-8, rtol=0)
        self.assertTrue(all(s["type"]=="line" for c in parts if c["kind"]=="sleeve" for s in c["segments"]))
        np.testing.assert_allclose(parts[-1]["segments"][0]["start"],[460,0,0],atol=1e-9)
        np.testing.assert_allclose(parts[-1]["segments"][0]["end"],[490,0,0],atol=1e-9)

    def test_short_hose_blocks_export_and_out_of_bounds_is_not_silently_changed(self):
        pipe,route=straight_pipe()
        original=copy.deepcopy(route)
        with self.assertRaisesRegex(ValueError,"真实弧长.*100"):
            edit_route(route,pipe,dict(kind="hose",center=400,length=10))
        self.assertEqual(route,original)
        for edit in (dict(kind="hose",center=5,length=30),dict(kind="hose",center=300,length=590)):
            with self.assertRaises(ValueError):edit_route(route,pipe,edit)

    def test_hose_only_bend_does_not_become_metal_bend(self):
        pipe,r=curved_hose_pipe(open_model())
        row=next(x for x in parameter_rows(pipe,r) if x["label"]=="金属最小弯曲半径")
        self.assertEqual(row["actual"],"直线段")
        rules={x["rule"] for x in r["constraint_report"]["hard_failures"]}
        self.assertNotIn("bend_radius",rules)
        self.assertNotIn("hose_bend_radius",rules)
        self.assertEqual(r["metal_bend_count"],0)
        self.assertEqual(r["hose_bend_count"],1)
        count_row=next(x for x in parameter_rows(pipe,r) if x["label"]=="弯曲数量（含胶管）")
        self.assertEqual(count_row["actual"],1)
        self.assertTrue(r["formal_valid"] and r["exportable"])

    def test_bent_sleeve_interval_is_rejected_without_moving_inputs(self):
        pipe,route=curved_hose_pipe()
        original=copy.deepcopy(route)
        # The right sleeve would lie inside the curved hose.
        with self.assertRaisesRegex(ValueError,"铝套.*(弯曲|不是直线)"):
            edit_route(route,pipe,dict(kind="hose",center=255,length=110))
        self.assertEqual(route,original)

    def test_geometry_without_environment_is_not_formally_exportable(self):
        pipe,route=straight_pipe()
        self.assertTrue(route["geometry_report"]["valid"])
        self.assertFalse(route["ui_environment_checked"])
        self.assertFalse(route["formal_valid"] or route["exportable"])
        checked=refresh_route(route,pipe,hose_entry(route,pipe),open_model())
        self.assertTrue(checked["ui_environment_checked"] and checked["formal_valid"] and checked["exportable"])

    def test_pair_status_recomputed_after_other_pipe_moves(self):
        model=open_model()
        a,ra=straight_pipe("A",0,model=model);b,rb=straight_pipe("B",3,model=model)
        config=RunConfig((a,b));check_pairs([ra,rb],config)
        self.assertFalse(ra["formal_valid"])
        moved,new_rb=straight_pipe("B",50,model=model)
        check_pairs([ra,new_rb],RunConfig((a,moved)))
        self.assertTrue(ra["formal_valid"])
        self.assertFalse(ra["inter_pipe_conflicts"])

    def test_export_warning_permission_does_not_forge_reports(self):
        pipe,r=straight_pipe()
        r["formal_valid"]=False;r["hard_conflicts"]=[{"component":"fixture"}]
        before=copy.deepcopy(r)
        with patch("main4.import_catia_client",side_effect=RuntimeError("COM boundary reached")):
            with self.assertRaises(ValueError):create_catia_part(r,Path("unused.CATPart"),4.5,False,False)
            with self.assertRaisesRegex(ValueError,"hard or inter-pipe"):
                create_catia_part(r,Path("unused.CATPart"),4.5,False,False,allow_constraint_warnings=True)
        self.assertEqual(r,before)
        r["geometry_report"]["valid"]=False
        with self.assertRaises(ValueError):
            create_catia_part(r,Path("unused.CATPart"),4.5,False,False,allow_constraint_warnings=True)


if __name__ == "__main__":
    unittest.main()
