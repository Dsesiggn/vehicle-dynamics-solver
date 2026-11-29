"""A prescribed independent finite assembly, two face datums, and setup limits."""
from copy import deepcopy
import math
import unittest

import numpy as np

from test_suspension import fixture, independent_matrix
from vehicle_dynamics.models.camber_shim import solve_camber_shim


class CamberShimTests(unittest.TestCase):
    def test_independently_constructed_spatial_adjustment_and_face_datum_closure(self):
        axle = fixture()
        p = axle["hardpoints"]
        lower, upper, tie, rack, fore, aft = [np.asarray(p[k], dtype=float) for k in
            ("lca_outer", "uca_outer", "tie_rod_outer", "tie_rod_inner", "uca_front", "uca_rear")]
        # Prescribe the main body's 3-D rotation and the actual upper arm's hinge angle.
        rotation = independent_matrix([.8, 0., .6], .045)
        hinge = (aft - fore) / np.linalg.norm(aft - fore)
        final_upper = fore + independent_matrix(hinge, .01) @ (upper - fore)
        final_tie = lower + rotation @ (tie - lower)
        # Select a stationary rack anchor on the perpendicular bisector of the tie chord.
        chord = final_tie - tie
        rack -= chord * ((rack - (tie + final_tie)/2) @ chord) / (chord @ chord)
        p["tie_rod_inner"] = rack.tolist()
        # Derive the stack direction and change directly from the independently prescribed poses.
        shift = upper - lower - rotation.T @ (final_upper - lower)
        change = float(np.linalg.norm(shift))
        normal = shift / change
        before = deepcopy(axle)
        result = solve_camber_shim(axle, normal.tolist(), change)
        self.assertTrue(result["ok"], result)
        self.assertEqual(before, axle)
        self.assertAlmostEqual(result["steps"][-1]["fraction"], 1.)
        for step in result["steps"]:
            assembled = np.asarray(step["rotationMatrix"])
            coords = step["points"]
            for key in ("uca_front", "uca_rear"):
                self.assertAlmostEqual(math.dist(coords["uca_outer"], p[key]), math.dist(upper, p[key]), delta=1e-8)
            self.assertAlmostEqual(math.dist(coords["tie_rod_outer"], rack), math.dist(tie, rack), delta=1e-8)
            # Check two independent keyed face points at each actual setup thickness.
            baseline = np.cross(normal, [1., 0., 0.])
            for datum in (upper + [2., -5., 3.], upper + [2., -5., 3.] + 15*baseline):
                reference = 3.5
                body_datum = lower + assembled @ (datum - lower)
                block_datum = coords["uca_outer"] + assembled @ (datum - reference*normal - upper)
                target = (reference + step["fraction"]*change) * (assembled @ normal)
                np.testing.assert_allclose(body_datum - block_datum, target, rtol=0, atol=2e-9)
        end = result["steps"][-1]
        np.testing.assert_allclose(end["rotationMatrix"], rotation, rtol=0, atol=1e-9)
        np.testing.assert_allclose(end["points"]["uca_outer"], final_upper, rtol=0, atol=1e-8)
        np.testing.assert_allclose(end["points"]["wheel_center"], lower + rotation @ (p["wheel_center"] - lower),
                                   rtol=0, atol=1e-8)

    def test_zero_change_requires_no_rotational_adjustment_or_alignment(self):
        axle = fixture()
        result = solve_camber_shim(axle, [0, -1, 0], 0.)
        self.assertTrue(result["ok"], result)
        for key, point in result["steps"][0]["points"].items():
            self.assertEqual(point, axle["hardpoints"][key])
        self.assertEqual(result["steps"][0]["rotationMatrix"], np.eye(3).tolist())

    def test_reverse_and_coordinate_translation(self):
        axle = fixture()
        normal = [0., -3., 0.]
        setup = solve_camber_shim(axle, normal, -7.)["steps"][-1]
        shifted = deepcopy(axle)
        shift = np.array([1540., 15., 23.])
        shifted["hardpoints"] = {key: (point+shift).tolist() for key,point in axle["hardpoints"].items()}
        output = solve_camber_shim(shifted, [0., -1e-15, 0.], -7.)["steps"][-1]
        for key, point in setup["points"].items():
            np.testing.assert_allclose(output["points"][key], point+shift, atol=1e-8, rtol=0)
        reversed_axle = deepcopy(axle)
        reversed_axle["hardpoints"].update(setup["points"])
        updated_normal = np.asarray(setup["rotationMatrix"]) @ normal
        reverse = solve_camber_shim(reversed_axle, updated_normal, 7.)["steps"][-1]
        for key, point in reverse["points"].items():
            np.testing.assert_allclose(point, axle["hardpoints"][key], rtol=0, atol=1e-8)

    def test_invalid_inputs_unreachable_stack_and_rank_loss(self):
        for axle, normal, change in ((fixture(), [0, 0, 0], 1.), (fixture("macpherson"), [0,-1,0], 1.),
                                     (fixture(), [0,-1,0], 1e200), (fixture(), [0,-1,0], float("nan"))):
            self.assertFalse(solve_camber_shim(axle, normal, change)["ok"])
        axle = fixture()
        axle["hardpoints"]["uca_rear"] = axle["hardpoints"]["uca_front"][:]
        result = solve_camber_shim(axle, [0, -1, 0], 2.)
        self.assertFalse(result["ok"])
        self.assertIn("resolve", result["reason"])
        self.assertIsNone(result["diagnostics"]["lastAcceptedThicknessChangeMm"])
