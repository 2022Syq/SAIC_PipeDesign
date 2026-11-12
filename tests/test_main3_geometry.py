import copy
import unittest
from unittest.mock import patch

import numpy as np
from shapely.geometry import box

import main3


class EngineeringGeometryTests(unittest.TestCase):
    def setUp(self):
        self.guide = np.asarray([
            [0.0, 0.0, 0.0], [30.0, 0.0, 0.0], [100.0, 20.0, 0.0],
            [200.0, 20.0, 0.0], [270.0, 0.0, 0.0], [300.0, 0.0, 0.0],
        ])
        self.direction = [1.0, 0.0, 0.0]

    def build(self, guide=None, max_arc_angle=90):
        return main3.build_line_arc_route(
            self.guide if guide is None else guide, 28.575, max_arc_angle, 4, 90,
        )

    def geometry(self, segments):
        return main3.validate_engineered_geometry(
            segments, self.guide[0], self.guide[-1], self.direction, self.direction,
        )

    def test_endpoint_corners_are_filleted_and_tangent_continuous(self):
        # 原实现跳过两端锚点，各遗留 15.9454 度的直线尖角。
        route = self.build()
        report = self.geometry(route["segments"])
        self.assertEqual(route["turn_count"], 4)
        self.assertTrue(report["valid"], report)
        self.assertLess(report["max_joint_tangent_error_deg"], 1e-8)
        self.assertLess(report["max_joint_gap_mm"], 1e-8)
        self.assertAlmostEqual(report["start_position_error_mm"], 0)
        self.assertAlmostEqual(report["goal_position_error_mm"], 0)
        self.assertLess(report["start_straight_length_mm"], 30)
        constraints = main3.validate_route_constraints(
            route["sampled_path"], route, main3.active_constraint_profile(),
        )
        self.assertTrue(constraints["valid"], constraints)

    def test_old_sharp_polyline_is_rejected(self):
        segments = [
            {"type": "line", "start": a.tolist(), "end": b.tolist()}
            for a, b in zip(self.guide[:-1], self.guide[1:])
        ]
        report = self.geometry(segments)
        self.assertFalse(report["valid"])
        self.assertAlmostEqual(report["max_joint_tangent_error_deg"], 15.9453959009)
        self.assertTrue(all(item["rule"] == "joint_tangent" for item in report["violations"]))

    def test_hard_waypoint_gets_local_straight_bridge(self):
        waypoint = self.guide[2]
        route = main3.build_line_arc_route(
            self.guide,
            28.575,
            90,
            4,
            90,
            protected_points=[waypoint],
            protected_straight_min_mm=15,
        )
        geometry = self.geometry(route["segments"])
        protected = route["protected_waypoint_geometry"]
        self.assertTrue(geometry["valid"], geometry)
        self.assertTrue(protected["valid"], protected)
        item = protected["points"][0]
        self.assertEqual(item["left_segment_type"], "line")
        self.assertEqual(item["right_segment_type"], "line")
        self.assertGreaterEqual(item["left_segment_length_mm"], 15)
        self.assertGreaterEqual(item["right_segment_length_mm"], 15)
        self.assertLessEqual(item["direction_error_deg"], 1e-4)

    def test_hard_waypoint_must_remain_an_interior_point(self):
        with self.assertRaisesRegex(RuntimeError, "interior engineering control point"):
            main3.build_line_arc_route(
                self.guide,
                28.575,
                90,
                4,
                90,
                protected_points=[self.guide[0]],
            )

    def test_double_clamp_tangent_forces_bridge_perpendicular_to_connector(self):
        guide = np.asarray([
            [0.0, 0.0, 0.0], [0.0, 40.0, 0.0], [0.0, 100.0, 0.0],
        ])
        waypoint = guide[1]
        route = main3.build_line_arc_route(
            guide,
            15.0,
            90,
            4,
            90,
            protected_points=[waypoint],
            protected_straight_min_mm=15,
            protected_tangent_directions=[[1.0, 0.0, 0.0]],
            protected_tangent_tolerance_deg=1.0,
        )
        report = route["protected_waypoint_geometry"]
        self.assertTrue(report["valid"], report)
        self.assertTrue(report["points"][0]["tangent_constraint"]["valid"])

    def test_double_clamp_projection_changes_oblique_bridge(self):
        guide = np.asarray([[-100., -60., 0.], [0., 0., 0.], [100., 60., 0.]])
        bridge = main3._insert_hard_waypoint_bridges(
            guide, [guide[1]], 15, tangent_directions=[[0., 1., 0.]],
        )
        np.testing.assert_allclose(bridge[1], [-30, 0, 0])
        np.testing.assert_allclose(bridge[3], [30, 0, 0])

    def test_joint_gap_and_changed_endpoint_are_rejected(self):
        segments = copy.deepcopy(self.build()["segments"])
        segments[1]["start"][2] += 0.1
        segments[0]["start"][2] += 0.2
        report = self.geometry(segments)
        rules = {item["rule"] for item in report["violations"]}
        self.assertFalse(report["valid"])
        self.assertIn("joint_gap", rules)
        self.assertIn("endpoint_position", rules)
        self.assertIn("endpoint_direction", rules)

    def test_small_turn_merge_keeps_prescribed_endpoint_directions(self):
        guide = self.guide.copy()
        guide[2:4, 1] = 1
        reduced = main3.merge_small_turns(guide, 5)
        np.testing.assert_array_equal(reduced[1], guide[1])
        np.testing.assert_array_equal(reduced[-2], guide[-2])
        report = self.geometry(self.build(reduced)["segments"])
        self.assertTrue(report["valid"], report)

    def test_split_arcs_preserve_exact_tangent_continuity(self):
        route = self.build(max_arc_angle=10)
        self.assertGreater(route["arc_count"], route["turn_count"])
        self.assertTrue(self.geometry(route["segments"])["valid"])

    def test_actual_bends_below_five_degrees_are_rejected(self):
        guide = self.guide.copy()
        guide[2:4, 1] = 3
        route = self.build(guide)
        report = main3.validate_route_constraints(
            route["sampled_path"], route, main3.active_constraint_profile(),
        )
        self.assertFalse(report["valid"])
        self.assertIn("bend_angle", {item["rule"] for item in report["hard_failures"]})
        self.assertLess(report["minimum_actual_bend_angle_deg"], 5)

    def test_split_arcs_are_one_bend_for_angle_and_spacing_acceptance(self):
        route = self.build(max_arc_angle=4)
        self.assertLess(max(s["angle_deg"] for s in route["segments"] if s["type"] == "arc"), 5)
        report = main3.validate_route_constraints(
            route["sampled_path"], route, main3.active_constraint_profile(),
        )
        self.assertTrue(report["valid"], report)
        self.assertAlmostEqual(report["minimum_actual_bend_angle_deg"], 15.9453959009)

    def test_split_arc_pieces_cannot_hide_a_physical_bend_over_the_maximum(self):
        center = [0.0, 0.0, 0.0]
        radius = 50.0
        angles = [0.0, 40.0, 80.0, 120.0]
        points = [
            [radius * np.cos(np.radians(angle)), radius * np.sin(np.radians(angle)), 0.0]
            for angle in angles
        ]
        segments = [
            {"type": "arc", "center": center, "radius": radius, "angle_deg": 40.0,
             "start": points[index], "end": points[index + 1]}
            for index in range(3)
        ]
        route = {"segments": segments}
        profile = main3.active_constraint_profile(overrides={"bend_angle_maximum": 90.0})
        report = main3.validate_route_constraints(np.asarray(points), route, profile)
        self.assertFalse(report["valid"])
        failure = next(item for item in report["hard_failures"] if item["rule"] == "bend_angle_maximum")
        self.assertAlmostEqual(failure["actual_deg"], 120.0)
        self.assertEqual(failure["maximum_deg"], 90.0)
        self.assertAlmostEqual(report["maximum_actual_bend_angle_deg"], 120.0)

    def test_large_control_turn_cannot_bypass_maximum_by_the_old_exception(self):
        guide = np.asarray([[0., 0., 0.], [100., 0., 0.], [50., 86.60254038, 0.]])
        route = main3.build_line_arc_route(guide, 15.0, 90.0, 4.0, 90.0)
        self.assertFalse(route["corner_angle_valid"])
        self.assertAlmostEqual(route["corner_angle_violations"][0]["physical_turn_deg"], 120.0)

    def test_engineer_maximum_is_per_pipe_and_sets_the_supplementary_corner_limit(self):
        pipe = {
            "pipe_id": "PIPE_LIMIT",
            "pipe_spec": "metal_9",
            "outer_radius": 4.5,
            "engineering_parameters": {"bend_angle_maximum": 65.0},
        }
        params = main3.make_engineering_params(pipe)
        self.assertEqual(params["physical_max_bend_angle_deg"], 65.0)
        self.assertEqual(params["min_corner_angle_deg"], 115.0)
        with self.assertRaisesRegex(ValueError, "less than 180"):
            main3.active_constraint_profile(overrides={"bend_angle_maximum": 180.0})

    def test_initial_engineering_uses_per_pipe_collision_sampling_without_changing_geometry(self):
        model = main3.DualSectionModel(
            [{"axis": "x", "value": 0.0, "polys": [box(-1000, -1000, 1000, 1000)], "raw": {}}],
            [{"axis": "y", "value": 0.0, "polys": [box(-1000, -1000, 1000, 1000)], "raw": {}}],
        )
        pipe = {
            "pipe_id": "SAMPLE", "pipe_spec": "metal_9", "outer_radius": 4.5,
            "start": [0., 0., 0.], "goal": [100., 0., 0.],
            "start_dir": [10., 0., 0.], "goal_dir": [110., 0., 0.],
            "pipe_segments": [],
        }
        source = {"name": "SAMPLE", "path": [pipe["start"], pipe["goal"]], "search": {}}
        default = main3.engineer_route(source, "red", main3.make_engineering_params(pipe, model))
        fine_pipe = {**pipe, "engineering_parameters": {"collision_sample_step_mm": 2.0}}
        fine = main3.engineer_route(source, "red", main3.make_engineering_params(fine_pipe, model))
        self.assertGreater(fine["collision_report"]["total_samples"], default["collision_report"]["total_samples"])
        self.assertEqual(default["collision_sample_step_mm"], 8.0)
        self.assertEqual(fine["collision_sample_step_mm"], 2.0)
        self.assertEqual(default["segments"], fine["segments"])
        self.assertEqual(default["engineered_path"], fine["engineered_path"])
        self.assertEqual(fine["collision_path"], fine["engineered_path"])

    def test_metal_specs_use_saaa_straight_recommendations_and_limits(self):
        expected = {
            "metal_9": (15.0, 13.5, 9.0),
            "metal_12": (20.0, 18.0, 12.0),
            "metal_16": (25.0, 20.0, 16.0),
            "metal_19_05": (27.5, 25.0, 20.0),
        }
        for spec_id, (bend_radius, straight_recommended, straight_minimum) in expected.items():
            profile = main3.active_constraint_profile(spec_id)
            self.assertEqual(profile["minimum_bend_radius"], bend_radius)
            self.assertEqual(profile["straight_recommended"], straight_recommended)
            self.assertEqual(profile["straight_minimum"], straight_minimum)
        profile = main3.active_constraint_profile(
            "metal_9",
            overrides={"metal_bend_radius_minimum": 10.0, "straight_minimum": 5.0},
        )
        self.assertEqual(profile["minimum_bend_radius"], 15.0)
        self.assertEqual(profile["straight_minimum"], 9.0)

    def test_adjust_small_end_bends_keeps_endpoints_and_directions(self):
        guide = np.asarray([
            [0., 0, 0], [30., 0, 0], [80., 3, 0],
            [320., 3, 0], [370., 0, 0], [400., 0, 0],
        ])
        corrected = main3.adjust_endpoint_small_turns(guide, 5)
        np.testing.assert_array_equal(corrected[[0, -1]], guide[[0, -1]])
        route = self.build(corrected)
        geometry = main3.validate_engineered_geometry(
            route["segments"], guide[0], guide[-1], self.direction, self.direction,
        )
        constraints = main3.validate_route_constraints(
            route["sampled_path"], route, main3.active_constraint_profile(),
        )
        self.assertTrue(geometry["valid"], geometry)
        self.assertTrue(constraints["valid"], constraints)
        self.assertAlmostEqual(constraints["minimum_actual_bend_angle_deg"], 5)
        self.assertGreater(geometry["start_straight_length_mm"], 30)
        self.assertGreater(geometry["goal_straight_length_mm"], 30)

    def test_bend_spacing_under_twenty_is_rejected_even_with_valid_radius(self):
        guide = np.asarray([[0., 0, 0], [100., 0, 0], [100., 70, 0], [200., 70, 0]])
        route = self.build(guide)
        report = main3.validate_route_constraints(
            route["sampled_path"], route, main3.active_constraint_profile(),
        )
        self.assertAlmostEqual(report["minimum_arc_radius"], 28.575)
        self.assertFalse(report["valid"])
        self.assertIn("bend_spacing", {item["rule"] for item in report["hard_failures"]})

    def test_short_adjacent_bends_do_not_bypass_minimum_radius(self):
        guide = np.asarray([[0., 0, 0], [30., 0, 0], [30., 10, 0], [60., 10, 0]])
        with self.assertRaisesRegex(RuntimeError, "uniform bend radius"):
            self.build(guide)

    def test_mixed_arc_radii_are_rejected_by_constraints(self):
        route = self.build()
        arc_indices = [
            index for index, segment in enumerate(route["segments"])
            if segment.get("type") == "arc"
        ]
        self.assertGreaterEqual(len(arc_indices), 2)
        route["segments"][arc_indices[0]]["radius"] -= 1.0
        report = main3.validate_route_constraints(
            route["sampled_path"], route, main3.active_constraint_profile(),
        )
        self.assertFalse(report["valid"])
        self.assertIn("uniform_bend_radius", {item["rule"] for item in report["hard_failures"]})

    def test_distance_profile_uses_route_radius_and_keeps_signed_clearance(self):
        space = {
            "sections": [{
                "x": 0.0,
                "hard_obstacle_section_lines": [{"name": "obstacle", "lines": [[[0.0, 0.0], [0.0, 0.0]]]}],
            }],
        }
        route = {
            "name": "signed-clearance",
            "color": "#000000",
            "engineered_path": [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            "route_max_envelope_radius": 2.0,
        }
        profile = main3.distance_profile_for_route(space, route, "parts")
        self.assertEqual(profile["route_envelope_radius"], 2.0)
        self.assertTrue(all(value == -2.0 for value in profile["clearance"]))

    def test_engineer_route_exports_final_geometry_report(self):
        source = {
            "name": "endpoint_corner_regression", "path": self.guide.tolist(),
            "search": {"endpoint_tangency": {
                "applied": True,
                "start": {"curve_point_count": 3}, "goal": {"curve_point_count": 3},
            }},
        }
        params = {
            "constraint_profile": main3.active_constraint_profile(),
            "z_tolerance": 0, "simplify_tolerance": 25, "min_segment_length": 40,
            "s_bend_min_turn_deg": 110, "s_bend_max_span": 420, "s_bend_min_detour": 60,
            "wiggle_smooth_route_names": set(), "max_turn_count": 10,
            "bend_radius_step": 10, "max_bend_angle_deg": 90,
            "arc_sample_angle_deg": 4, "min_corner_angle_deg": 90, "tube_segments": 16,
        }
        with patch.multiple(
            main3.settings, START=self.guide[0].tolist(), GOAL=self.guide[-1].tolist(),
            START_DIR_POINT=[30., 0, 0], GOAL_DIR_POINT=[330., 0, 0],
        ):
            result = main3.engineer_route(source, "red", params)
        self.assertTrue(result["constraint_report"]["valid"])
        self.assertTrue(result["geometry_report"]["valid"])
        self.assertEqual(result["turn_count"], 4)
        self.assertIn("collision_report", result)
        self.assertIsNone(result["collision_report"])

    def test_large_turn_is_accepted_only_when_per_pipe_cap_allows_it(self):
        # 该历史管3路径包含超过90度、但不超过120度的物理弯。
        guide = np.asarray([
            [-6.8618677, 396.8954579, 392.9177502],
            [-6.8618660, 404.5685038, 363.9156060],
            [-6.8618677, 410.0, 354.5],
            [93.1381323, 370.0, 394.5],
            [193.1381323, 190.0, 394.5],
            [238.4519063, 31.9997761, 330.2254978],
            [213.1381323, 10.0, 414.5],
            [273.4519063, -18.0002245, 440.2254431],
            [303.4519063, -18.0002250, 440.2253962],
        ])
        guardian = guide[5].tolist()
        source = {
            "name": "PIPE_03_large_turn",
            "path": guide.tolist(),
            "search": {"endpoint_tangency": {
                "applied": True,
                "start": {"curve_point_count": 3},
                "goal": {"curve_point_count": 3},
            }},
        }
        params = main3.make_engineering_params({
            "pipe_id": "PIPE_03",
            "pipe_spec": "metal_9",
            "outer_radius": 4.5,
            "engineering_parameters": {"bend_angle_maximum": 120.0},
            "required_hangers": [{"name": "GUADIAN_03#1", "point": guardian}],
            "start": guide[0].tolist(),
            "goal": guide[-1].tolist(),
            "start_dir": guide[1].tolist(),
            "goal_dir": [333.4519063, -18.0002254, 440.2253494],
        })
        result = main3.engineer_route(source, "#2563eb", params)
        self.assertGreater(result["bend_radius"], 15.0)
        self.assertEqual(result["radius_selection"], "largest_feasible_for_large_turn")
        self.assertGreater(result["arc_count"], 0)
        self.assertTrue(result["geometry_report"]["valid"])
        self.assertTrue(result["constraint_report"]["valid"])
        self.assertTrue(result["protected_waypoint_geometry"]["valid"])
        self.assertNotIn(guide[2].tolist(), result["control_path"])
        self.assertAlmostEqual(result["physical_max_bend_angle_deg"], 120.0)

    def test_endpoint_recovery_uses_distinct_bends_and_preserves_fixed_geometry(self):
        control = np.array([[0, 0, 0], [30, 0, 0], [40, 0, 0],
                            [20, 100, 0], [20, 200, 0], [20, 300, 0]], dtype=float)
        guardian = control[4]
        variants = main3._endpoint_transition_variants(
            control, 15, [1, 0, 0], [0, 1, 0], [guardian], 9,
            repair_large_turns=True, maximum_turn_deg=90,
        )
        self.assertTrue(variants)
        self.assertLessEqual(len(variants), 54)
        accepted = []
        for variant in variants:
            np.testing.assert_array_equal(variant[0], control[0])
            np.testing.assert_array_equal(variant[-1], control[-1])
            self.assertTrue(any(np.array_equal(point, guardian) for point in variant))
            np.testing.assert_allclose(main3.norm(variant[1] - variant[0]), [1, 0, 0])
            np.testing.assert_allclose(main3.norm(variant[-1] - variant[-2]), [0, 1, 0])
            try:
                built = main3.build_line_arc_route(
                    variant, 15, 90, 4, 90, protected_points=[guardian],
                    protected_straight_min_mm=15, minimum_straight_mm=9,
                )
            except main3.UniformBendRadiusError:
                continue
            profile = main3.active_constraint_profile("metal_9", 4.5, [])
            report = main3.validate_route_constraints(built["sampled_path"], built, profile)
            geometry = main3.validate_engineered_geometry(
                built["segments"], control[0], control[-1], [1, 0, 0], [0, 1, 0],
            )
            if report["valid"] and geometry["valid"] and built["protected_waypoint_geometry"]["valid"]:
                accepted.append((variant, built))
        self.assertTrue(accepted)
        variant, built = accepted[0]
        bends = main3.physical_bends(built["segments"])
        self.assertTrue(all(bend["angle_deg"] <= 90.0 + 1e-6 for bend in bends))
        middle_lines = built["segments"][bends[0]["last_segment"] + 1:bends[1]["first_segment"]]
        self.assertGreaterEqual(sum(main3.dist(item["start"], item["end"]) for item in middle_lines), 9.0)
        strict = main3.build_line_arc_route(
            variant, 15, 90, 4, 120, protected_points=[guardian],
            protected_straight_min_mm=15, minimum_straight_mm=9,
        )
        self.assertFalse(strict["corner_angle_valid"], "A per-pipe 60-degree cap must still reject the 90-degree recovery")
        self.assertEqual(main3._endpoint_transition_variants(
            control, 15, [1, 0, 0], [0, 1, 0], [control[1]], 9,
            repair_large_turns=True, maximum_turn_deg=90,
        ), [])

    def test_component_cad_uses_exact_arc_stations_independent_of_sampling(self):
        # Sparse chords underestimate this bend by millimetres. They must not
        # move the material boundaries or shorten the saved CATIA endpoint.
        segments = [
            {"type": "line", "start": [0., 0., 0.], "end": [100., 0., 0.]},
            {"type": "arc", "start": [100., 0., 0.], "end": [150., 50., 0.],
             "center": [100., 50., 0.], "radius": 50., "angle_deg": 90.},
            {"type": "line", "start": [150., 50., 0.], "end": [150., 250., 0.]},
        ]
        exact_length = 300. + np.pi * 25.
        coarse = np.array([segments[0]["start"], *[segment["end"] for segment in segments]])
        fine = main3.sample_engineered_segments(segments, step=2., arc_step_deg=1.)
        self.assertLess(main3.path_length(coarse), exact_length - 5.)
        layouts, outputs = [], []
        for sampled in (coarse, fine):
            layout = main3._build_hose_layout_for_route(
                sampled, [{"core_spec": "metal_9", "cover_spec": "hose_8DE3"}],
                main3.settings.PIPE_SPECS, segments, {"pipe_radius": 4.5}, None,
            )
            layouts.append(layout)
            self.assertAlmostEqual(layout["path_length_mm"], exact_length)
            # V3 may slide the assembly to a straight sleeve-compatible region;
            # the choice must still be independent of display sampling.
            self.assertTrue(layout["valid"])
            self.assertTrue(all(all(s["type"] == "line" for s in c["segments"])
                                for c in layout["components"] if c["kind"] == "sleeve"))
            components = main3.build_component_geometry(sampled, segments, layout, 8)
            outputs.append(components)
            self.assertEqual(components[0]["segments"][0]["start"], segments[0]["start"])
            self.assertEqual(components[-1]["segments"][-1]["end"], segments[-1]["end"])
            self.assertEqual(components[-1]["path"][-1], segments[-1]["end"])
            self.assertAlmostEqual(sum(component["length_mm"] for component in components), exact_length)
            for left, right in zip(components[:-1], components[1:]):
                np.testing.assert_allclose(left["segments"][-1]["end"], right["segments"][0]["start"], atol=1e-12)
        self.assertEqual(layouts[0], layouts[1])
        self.assertEqual(outputs[0], outputs[1])

        all_metal = {"components": [{"kind": "aluminum", "spec_id": "metal_9", "outer_radius": 4.5,
                                     "start_s": 0., "end_s": exact_length}]}
        component = main3.build_component_geometry(coarse, segments, all_metal, 8)[0]
        self.assertEqual(component["segments"][-1]["end"], segments[-1]["end"])
        self.assertAlmostEqual(component["end_s"], exact_length)
        dense_component = main3.build_component_geometry(coarse, segments, all_metal, 8, sample_step=2.)[0]
        self.assertEqual(dense_component["segments"], component["segments"])
        self.assertGreater(len(dense_component["path"]), len(component["path"]))

        # Sleeve clearance samples the same exact arc interval, including
        # boundaries even when the display polyline has no interior points.
        raw = {"hard_obstacle_section_lines": [{"name": "fixture", "lines": []}]}
        model = main3.DualSectionModel(
            [{"axis": "x", "value": 0., "polys": [box(-1000, -1000, 1000, 1000)], "raw": raw}],
            [{"axis": "y", "value": 0., "polys": [box(-1000, -1000, 1000, 1000)], "raw": raw}],
        )
        observed = []
        for sampled in (coarse, fine):
            points = []
            def record_point(point, component):
                points.append(list(point))
                return 100.
            with patch.object(main3, "distance_to_component_lines", side_effect=record_point):
                main3.validate_route_constraints(
                    sampled, {"segments": segments}, main3.active_constraint_profile("metal_9", 4.5, []),
                    collision_model=model, sleeve_specs=[{"spec": "metal_9", "start_s": 110., "end_s": 140.}],
                )
            observed.append(points)
        self.assertTrue(observed[0])
        self.assertEqual(observed[0], observed[1])


if __name__ == "__main__":
    unittest.main()
