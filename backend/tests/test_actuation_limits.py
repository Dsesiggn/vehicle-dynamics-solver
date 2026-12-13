"""Physical branch and direction invariance checks for ideal dampers."""
from copy import deepcopy
import math
from pathlib import Path
import sys
import unittest

import numpy as np
from pydantic import ValidationError

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_suspension import fixture
from vehicle_dynamics.kinematics_schemas import AlignmentInput
from vehicle_dynamics.models.suspension import actuator_velocity, corner_velocity, solve_corner


class ActuationLimitTests(unittest.TestCase):
    def test_macpherson_stops_before_its_entered_shaft_reverses(self):
        axle = fixture("macpherson")
        points = axle["hardpoints"]
        top = np.array(points["strut_top"], dtype=float)
        unit = top - points["strut_bottom"]
        unit /= np.linalg.norm(unit)
        points["strut_bottom"] = (top - 80 * unit).tolist()
        for side in ("left", "right"):
            for bump in (-25.4, 0., 70.):
                pose = solve_corner(axle, bump, side=side)
                self.assertTrue(pose["ok"], pose)
                current = pose["points"]
                self.assertAlmostEqual(80 - pose["compression"],
                    math.dist(current["strut_bottom"], current["strut_top"]))
            for bump in (85., 100.):
                pose = solve_corner(axle, bump, side=side)
                self.assertFalse(pose["ok"])
                self.assertIn("strut", pose["reason"].lower())

    def test_one_sided_measured_stops_on_direct_strut_pushrod_pullrod(self):
        for topology, actuation, top, bottom in [
            ("macpherson", "direct", "strut_top", "strut_bottom"),
            ("double-wishbone", "direct", "damper_top", "actuation_outer"),
            ("double-wishbone", "pushrod", "damper_top", "rocker_damper"),
            ("double-wishbone", "pullrod", "damper_top", "rocker_damper"),
            ("multi-link", "pushrod", "damper_top", "rocker_damper"),
        ]:
            with self.subTest(topology=topology, actuation=actuation):
                axle = fixture(topology, actuation)
                points = axle["hardpoints"]
                length = math.dist(points[top], points[bottom])
                for bump, key, label in [(10, "damper_min_length_mm", "compressed"),
                                          (-10, "damper_max_length_mm", "extended")]:
                    allowed = solve_corner(axle, bump, rocker_axis=[1, 0, 0])
                    self.assertTrue(allowed["ok"], allowed)
                    solved_length = math.dist(allowed["points"][top], allowed["points"][bottom])
                    endpoint = solve_corner(axle, bump, rocker_axis=[1, 0, 0], **{key: solved_length})
                    self.assertTrue(endpoint["ok"], endpoint)
                    midway = (length + solved_length) / 2
                    failed = solve_corner(axle, bump, rocker_axis=[1, 0, 0], **{key: midway})
                    self.assertFalse(failed["ok"])
                    self.assertIn(label, failed["reason"])

    def test_unknown_rocker_axis_with_an_explicit_limit(self):
        axle = fixture()
        pose = solve_corner(axle, 10, damper_max_length_mm=200)
        self.assertFalse(pose["ok"])
        self.assertIn("rocker axis", pose["reason"])
        static = solve_corner(axle, damper_max_length_mm=200)
        self.assertTrue(static["ok"], static)
        self.assertFalse(static["actuator"]["ok"])
        self.assertFalse(solve_corner(axle, damper_max_length_mm=100)["ok"])
        self.assertTrue(solve_corner(axle, 10)["ok"])

    def test_direction_normalization_preserves_pose_and_derivative(self):
        axle = fixture()
        base = solve_corner(axle, 10, rocker_axis=[1, 0, 0])
        tangent = corner_velocity(axle, base)
        derivative = actuator_velocity(axle, base, tangent, rocker_axis=[1, 0, 0])["compressionRate"]
        for magnitude in (1e-8, 1e-200, math.ulp(0.0), 10000.):
            with self.subTest(magnitude=magnitude):
                raw = [magnitude, 0, 0]
                original = deepcopy(raw)
                self.assertEqual(AlignmentInput(rockerAxis=raw).rockerAxis, [1., 0., 0.])
                result = solve_corner(axle, 10, rocker_axis=raw)
                self.assertEqual(result["compression"], base["compression"])
                self.assertEqual(actuator_velocity(axle, result, tangent, rocker_axis=raw)["compressionRate"], derivative)
                self.assertEqual(raw, original)
        # One smallest representable component on every axis still normalizes to unit length.
        tiny = math.ulp(0.0)
        np.testing.assert_allclose(AlignmentInput(rockerAxis=[tiny, -tiny, tiny]).rockerAxis,
                                   np.array([1, -1, 1]) / math.sqrt(3))
        self.assertEqual(AlignmentInput(rockerAxis=[None, 0, 0]).rockerAxis, [None, 0, 0])
        with self.assertRaises(ValidationError):
            AlignmentInput(rockerAxis=[0, 0, 0])

    def test_input_limits_match_at_schema_and_solver_boundaries(self):
        for minimum, maximum in [(0, None), (None, -1), (5, 4), (math.nan, None), (None, True)]:
            with self.subTest(minimum=minimum, maximum=maximum):
                with self.assertRaises(ValidationError):
                    AlignmentInput(damperMinLengthMm=minimum, damperMaxLengthMm=maximum)
                pose = solve_corner(fixture(), damper_min_length_mm=minimum, damper_max_length_mm=maximum)
                self.assertFalse(pose["ok"])
        limits = AlignmentInput(damperMinLengthMm=100, damperMaxLengthMm=100)
        self.assertEqual(limits.damperMinLengthMm, limits.damperMaxLengthMm)
