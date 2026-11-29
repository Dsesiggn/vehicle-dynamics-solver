"""Independent interval geometry, frame reflection and singular-row checks."""

import json
import math
import unittest

import numpy as np

from test_suspension import fixture
from vehicle_dynamics.models.suspension import solve_corner


def gap_corner():
    axle = fixture("double-wishbone", "direct")
    p = axle["hardpoints"]
    # With vertical kingpin and equal parallel arms the hub-Z hold leaves pure yaw.
    p.update(lca_front=[150, -300, -100], lca_rear=[-150, -300, -100],
             uca_front=[150, -300, -300], uca_rear=[-150, -300, -300],
             lca_outer=[0, -600, -100], uca_outer=[0, -600, -300],
             wheel_center=[0, -600, -230], tie_rod_inner=[20, -599, -230])
    # Intersection of circles of radii 60 and 39.995 at neutral.
    radius, rod = 60., 39.995
    d = math.hypot(20., 1.)
    angle = math.atan2(1., 20.) - math.acos((d*d + radius*radius - rod*rod) / (2*d*radius))
    p["tie_rod_outer"] = [radius*math.cos(angle), -600 + radius*math.sin(angle), -230]
    return axle


class ReachabilityTests(unittest.TestCase):
    def test_disconnected_endpoint_fails_even_without_interior_plot_rows(self):
        axle = gap_corner()
        # The tie circles cease to intersect at the first solution of
        # 20² + (1+q)² = (60-39.995)².
        first_limit = 1 - math.sqrt((60 - 39.995)**2 - 20**2)
        for side, sign in (("left", -1.), ("right", 1.)):
            for target in (.8, 2., 4.):
                with self.subTest(side=side, target=target):
                    result = solve_corner(axle, rack_mm=target*sign, side=side)
                    self.assertFalse(result["ok"])
                    meta = result["diagnostics"]
                    self.assertIn("discriminant", meta["pathMethod"])
                    self.assertIn("tie_rod", meta["failedConstraint"])
                    last = abs(meta["lastAcceptedCommand"]["rackMm"])
                    failed = abs(meta["failedCommand"]["rackMm"])
                    self.assertLess(last, first_limit)
                    self.assertGreaterEqual(failed, first_limit)
                    self.assertLess(failed - last, .0005)
                    self.assertEqual(meta["requestedCommand"]["rackMm"], sign*target)
            self.assertTrue(solve_corner(axle, rack_mm=-2*sign, side=side)["ok"])
            self.assertTrue(solve_corner(axle, rack_mm=sign*.5, side=side)["ok"])

    def test_general_path_with_equivalent_user_constraint_detects_gap(self):
        axle = gap_corner()
        def driver(fraction):
            return lambda c, r, n: (c[2] + 230., np.array([0., 0., 1., 0., 0., 0.]))
        failed = solve_corner(axle, rack_mm=-2., constraint_factory=driver)
        self.assertFalse(failed["ok"])
        self.assertEqual(failed["diagnostics"]["pathMethod"], "adaptive spatial continuation")
        self.assertAlmostEqual(failed["diagnostics"]["lastAcceptedCommand"]["rackMm"], -.552758, delta=.0005)

    def test_no_fixed_axis_substitution_when_hub_z_can_change(self):
        axle = fixture()
        axle["hardpoints"]["uca_outer"][0] += 10.
        result = solve_corner(axle, rack_mm=8.)
        self.assertTrue(result["ok"], result.get("reason"))
        self.assertEqual(result["diagnostics"]["pathMethod"], "adaptive spatial continuation")
        self.assertGreater(math.dist(result["points"]["lca_outer"], axle["hardpoints"]["lca_outer"]), .001)
        residuals = result["diagnostics"]["constraintResidualsMm"]
        self.assertEqual(len(residuals), 6)
        self.assertAlmostEqual(max(map(abs, residuals.values())), result["diagnostics"]["constraintResidualMm"])

    def test_dependent_rows_identified_at_zero_residual(self):
        axle = fixture()
        axle["hardpoints"]["uca_front"] = axle["hardpoints"]["uca_rear"][:]
        failed = solve_corner(axle)
        self.assertFalse(failed["ok"])
        evidence = failed["diagnostics"]
        self.assertIsNone(evidence["lastAcceptedCommand"])
        self.assertEqual(set(evidence["dependentConstraints"]), {"uca_rear to uca_outer", "uca_front to uca_outer"})
        self.assertLess(max(map(abs, evidence["constraintResidualsMm"].values())), 1e-10)
        json.dumps(failed, allow_nan=False)
