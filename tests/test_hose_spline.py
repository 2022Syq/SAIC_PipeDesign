import copy
import json
import math
import unittest

import numpy as np

import hose_spline as spline
from pipe_ui.geometry import Piece, RouteCurve, point_distance


def parabola(radius, vertex=.5, span=100.):
    # x=span*(t-vertex), y=a*(t-vertex)^2. Minimum R is exact at vertex.
    a = span*span/(2*radius)
    return spline.make_segment([
        [-span*vertex, a*vertex*vertex, 0.],
        [span*(.5-vertex), a*(vertex*vertex-vertex), 0.],
        [span*(1-vertex), a*(1-vertex)**2, 0.],
    ])


class HoseSplineTests(unittest.TestCase):
    def test_strict_3d_equality_fails_and_old_saaa50_is_not_applied(self):
        self.assertFalse(spline.curvature_report(parabola(45.), 15.)["valid"])
        report = spline.curvature_report(parabola(46.), 15.)
        self.assertTrue(report["valid"], report)
        self.assertGreater(report["minimum_radius_lower_bound_mm"], 45.)
        self.assertLessEqual(report["minimum_radius_lower_bound_mm"], 46.)
        self.assertFalse(spline.curvature_report(parabola(46.), 16.)["valid"])

    def test_continuous_certificate_catches_peak_between_coarse_samples(self):
        segment = parabola(44.9, vertex=.13)
        for t in (0., .5, 1.):
            first, second = spline.derivatives(segment, t)
            radius = np.linalg.norm(first)**3/np.linalg.norm(np.cross(first, second))
            self.assertGreater(radius, 45.)
        self.assertFalse(spline.curvature_report(segment, 15.)["valid"])

    def test_catia_quintic_matches_observed_native_control_net(self):
        segment = spline.catia_quintic([0, 0, 0], [100, 100, 0], [1, 0, 0], [0, 1, 0])
        expected = [[0, 0, 0], [28.28427125, 0, 0], [56.81980515, 14.39339828, 0],
                    [85.60660172, 43.18019485, 0], [100, 71.71572875, 0], [100, 100, 0]]
        np.testing.assert_allclose(segment["control_points"], expected, atol=1e-8)
        self.assertEqual(segment["degree"], 5)
        self.assertEqual(segment["catia_tensions"], [1., 1.])

    def test_straight_over_100_mm_native_spline_and_reference_survive_refresh(self):
        reference = [{"type": "line", "start": [0., 0., 0.], "end": [101., 0., 0.]}]
        segment, report = spline.fit_planar_hose(reference, 15.)
        self.assertTrue(report["is_straight"])
        self.assertIsNone(report["minimum_actual_radius_mm"])
        self.assertAlmostEqual(report["length_mm"], 101., places=8)
        restored, again = spline.fit_planar_hose([segment], 15.)
        self.assertEqual(restored["reference_segments"], reference)
        self.assertTrue(again["valid"])
        self.assertLess(again["max_deviation_upper_mm"], .02)

    def test_length_equality_is_rejected_and_a_higher_minimum_is_preserved(self):
        axes = ([1., 0., 0.], [1., 0., 0.], [1., 1.], 15.)
        for distance in (100., 100.00000000000003):
            with self.assertRaisesRegex(ValueError, "严格大于 100"):
                spline.build_native_hose([0., 0., 0.], [distance, 0., 0.], *axes)
        with self.assertRaisesRegex(ValueError, "105"):
            spline.build_native_hose([0., 0., 0.], [104., 0., 0.], *axes, minimum_length=105.)
        _, report = spline.build_native_hose([0., 0., 0.], [105., 0., 0.], *axes, minimum_length=105.)
        self.assertTrue(report["valid"])
        near_limit = spline.catia_quintic([0., 0., 0.], [100.000001, 0., 0.], *axes[:2])
        self.assertTrue(spline.hose_length_report(near_limit)["valid"])
        self.assertFalse(spline.hose_length_report(near_limit, control_error_mm=1e-5)["valid"])

    def test_native_connect_can_leave_guide_to_make_slack(self):
        guide = [{"type": "line", "start": [0., 0., 0.], "end": [120., 0., 0.]}]
        segment, report = spline.build_native_hose(guide[0]["start"], guide[0]["end"],
            [1., .3, 0.], [1., -.3, 0.], [1.1, 1.1], 15., reference_segments=guide)
        self.assertTrue(report["valid"])
        self.assertFalse(report["within_shape_preference"])
        self.assertGreater(report["max_deviation_upper_mm"], 1.)
        self.assertEqual(report["chord_mm"], 120.)
        self.assertAlmostEqual(report["slack_mm"], report["length_mm"]-120.)
        self.assertGreater(report["slack_mm"], 0.)
        refreshed, again = spline.fit_planar_hose([segment], 15.)
        self.assertTrue(again["valid"])
        self.assertEqual(refreshed["control_points"], segment["control_points"])
        self.assertEqual(refreshed["reference_segments"], guide)

    def test_arc_fit_preserves_endpoints_tangency_and_continuous_limits(self):
        reference = [{"type": "arc", "start": [0., 0., 0.], "end": [100., 100., 0.],
                      "center": [0., 100., 0.], "radius": 100., "angle_deg": 90.}]
        segment, report = spline.fit_planar_hose(reference, 15.)
        self.assertTrue(report["valid"])
        self.assertLess(report["max_deviation_upper_mm"], 1.)
        self.assertGreater(report["minimum_radius_lower_bound_mm"], 45.)
        self.assertAlmostEqual(report["original_length_mm"], math.pi*50)
        first = spline.derivatives(segment, 0.)[0]
        last = spline.derivatives(segment, 1.)[0]
        np.testing.assert_allclose(first/np.linalg.norm(first), [1., 0., 0.], atol=1e-12)
        np.testing.assert_allclose(last/np.linalg.norm(last), [0., 1., 0.], atol=1e-12)

    def test_skew_axes_and_nonplanar_controls_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "异面"):
            spline.plane_from_axes([0., 0., 0.], [0., 0., 1.], [1., 0., 0.], [0., 1., 0.])
        segment = spline.catia_quintic([0, 0, 0], [100, 100, 0], [1, 0, 0], [0, 1, 0],
                                       plane={"origin": [0, 0, 0], "normal": [0, 0, 1]})
        segment["control_points"][2][2] = .01
        self.assertFalse(spline.validate_spline(segment, 15.)["valid"])

    def test_exact_clipping_true_length_and_point_projection(self):
        segment = parabola(80.)
        clipped = spline.clip(segment, .2, .8)
        for t in np.linspace(0., 1., 7):
            np.testing.assert_allclose(spline.evaluate(clipped, t), spline.evaluate(segment, .2+.6*t), atol=1e-11)
        length = spline.arc_length(segment)
        lower, upper = spline.length_bounds(segment)
        self.assertLessEqual(lower, length)
        self.assertGreaterEqual(upper, length)
        piece = Piece(segment)
        self.assertAlmostEqual(piece.length, length, places=9)
        point, tangent = piece.at(length/2)
        np.testing.assert_allclose(point, [0., 0., 0.], atol=1e-8)
        self.assertAlmostEqual(point_distance(np.array([0., 0., 2.]), [piece]), 2., places=8)
        curve = RouteCurve([segment])
        self.assertAlmostEqual(RouteCurve(curve.clip(length*.2, length*.8)).length, length*.6, places=7)

    def test_partial_native_spline_cannot_reuse_parent_tensions(self):
        segment = spline.catia_quintic([0, 0, 0], [100, 100, 0], [1, 0, 0], [0, 1, 0])
        self.assertTrue(spline.is_native_family(segment))
        self.assertFalse(spline.is_native_family(spline.clip(segment, .1, .9)))
        full = Piece(segment).clipped(1e-10, spline.arc_length(segment)-1e-10)
        self.assertEqual(full, segment)

    def test_large_coordinate_curve_retains_projection_and_curvature(self):
        segment = parabola(46.)
        shift = np.array([100000., -200000., 300000.])
        moved = spline.make_segment(np.asarray(segment["control_points"])+shift)
        report = spline.curvature_report(moved, 15.)
        self.assertTrue(report["valid"], report)
        self.assertGreater(report["minimum_radius_lower_bound_mm"], 45.)
        distance, parameter = spline.project_point(moved, shift+[0., 0., 3.])
        self.assertAlmostEqual(distance, 3., places=8)
        self.assertAlmostEqual(parameter, .5, places=8)

    def test_deviation_bound_covers_known_parallel_translation(self):
        original = parabola(80.)
        shifted = copy.deepcopy(original)
        for key in ("start", "end"):
            shifted[key][2] += .7
        for point in shifted["control_points"]:
            point[2] += .7
        report = spline.deviation_report([shifted], [original], 1.)
        self.assertTrue(report["valid"])
        self.assertGreaterEqual(report["max_deviation_upper_mm"], .7)
        self.assertLess(report["max_deviation_upper_mm"], .72)
        self.assertFalse(spline.deviation_report([shifted], [original], .5)["valid"])
        self.assertIs(json.loads(json.dumps(report))["valid"], True)
        self.assertIs(json.loads(json.dumps(spline.deviation_report([shifted], [original], .5)))["valid"], False)

    def test_cusp_and_short_hose_never_become_valid(self):
        cusp = spline.make_segment([[0., 0., 0.], [100., 0., 0.], [-100., 0., 0.], [100., 0., 0.]])
        self.assertFalse(spline.validate_spline(cusp, 15.)["valid"])
        with self.assertRaisesRegex(ValueError, "真实弧长"):
            spline.fit_planar_hose([{"type": "line", "start": [0., 0., 0.], "end": [99., 0., 0.]}], 15.)

    def test_legacy_sampled_spline_is_viewable_but_not_certifiable(self):
        segment = {"type": "spline", "start": [0., 0., 0.], "end": [100., 0., 0.],
                   "points": [[0., 0., 0.], [100., 0., 0.]]}
        self.assertAlmostEqual(RouteCurve([segment]).length, 100.)
        with self.assertRaisesRegex(ValueError, "精确控制点"):
            spline.validate_spline(segment, 15.)

    def test_mutated_knot_domain_or_weights_cannot_use_polynomial_certificate(self):
        segment = spline.catia_quintic([0, 0, 0], [100, 100, 0], [1, 0, 0], [0, 1, 0])
        for key, value in (("knots", [0., 2.]), ("multiplicities", [4, 4]),
                           ("weights", [1., 1., 2., 1., 1., 1.])):
            changed = copy.deepcopy(segment)
            changed[key] = value
            with self.assertRaises(ValueError):
                spline.validate_spline(changed, 15.)


if __name__ == "__main__":
    unittest.main()
