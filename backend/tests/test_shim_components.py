"""Fitted-assembly closure across wishbone, main upright, rocker and U-bar."""
import math
from copy import deepcopy
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_suspension import fixture
from vehicle_dynamics.models.arb_kinematics import solve_arb
from vehicle_dynamics.models.shim_setup import prepare_shim_setup
from vehicle_dynamics.models.suspension import solve_corner


class ShimComponentsTests(unittest.TestCase):
    def setUp(self):
        self.axle = fixture()
        self.axle["track"] = 1200
        self.axle["antiRollBar"] = {"enabled": True,
            "points": {"bend": [-80, -250, -400], "arm_tip": [60, -250, -400],
                       "link_pickup": [60, -500, -200], "bearing": [None] * 3}}
        self.settings = {"staticCamberDeg": -1.5, "staticToeInDeg": 1., "rockerAxis": [1., 0., 0.],
            "arbModel": "straight-transverse", "arbAttachment": "rocker",
            "camberShim": {"enabled": True, "referenceThicknessMm": 2., "fittedThicknessMm": 6.,
                           "faceNormal": [0., 1., 0.]}}

    def test_installation_preserves_original_pickup_body_rod_and_bar_lengths(self):
        reference = self.axle["hardpoints"]
        for carrier, markers in (
                ("lower-wishbone", ("lca_front", "lca_rear", "lca_outer")),
                ("upper-wishbone", ("uca_front", "uca_rear", "uca_outer")),
                ("upright", ("wheel_center", "tie_rod_outer", "lca_outer"))):
            self.axle["actuationAttachment"] = carrier
            for arb_carrier in (carrier, "rocker"):
                with self.subTest(carrier=carrier, arb_carrier=arb_carrier):
                    self.settings["arbAttachment"] = arb_carrier
                    original = deepcopy(self.axle)
                    result = prepare_shim_setup(self.axle, self.settings)
                    self.assertTrue(result["ok"], result)
                    self.assertEqual(self.axle, original)
                    installed = result["axle"]["hardpoints"]
                    for key in markers:
                        self.assertAlmostEqual(math.dist(installed[key], installed["actuation_outer"]),
                                               math.dist(reference[key], reference["actuation_outer"]), places=8)
                    for a, b in (("rocker_rod", "actuation_outer"), ("rocker_pivot", "rocker_rod"),
                                 ("rocker_damper", "rocker_rod")):
                        self.assertAlmostEqual(math.dist(installed[a], installed[b]),
                                               math.dist(reference[a], reference[b]), places=8)
                    ref_bar = self.axle["antiRollBar"]["points"]
                    new_bar = result["axle"]["antiRollBar"]["points"]
                    for key in ("bend", "link_pickup"):
                        self.assertAlmostEqual(math.dist(new_bar[key], new_bar["arm_tip"]),
                                               math.dist(ref_bar[key], ref_bar["arm_tip"]), places=8)
                    for side in ("left", "right"):
                        pose = solve_corner(result["axle"], side=side, rocker_axis=self.settings["rockerAxis"])
                        self.assertTrue(pose["ok"], pose)
                        self.assertAlmostEqual(pose["compression"], 0., places=10)
                        new_arb = solve_arb(result["axle"], pose, result["alignment"])
                        self.assertTrue(new_arb["available"], new_arb)
                        self.assertAlmostEqual(new_arb["angleDeg"], 0., places=8)
                        mirror = np.array([1., 1. if side == "left" else -1., 1.])
                        np.testing.assert_allclose(new_arb["pickup"], new_bar["link_pickup"] * mirror)

    def test_measured_limit_can_block_shim_even_at_zero_rig_travel(self):
        installed = prepare_shim_setup(self.axle, self.settings)
        self.assertTrue(installed["ok"])
        original = self.axle["hardpoints"]
        length = math.dist(original["damper_top"], original["rocker_damper"])
        shortening = installed["diagnostics"]["setupDamperCompressionMm"]
        self.assertGreater(shortening, 1e-3)
        self.settings["damperMinLengthMm"] = length - shortening / 2
        result = prepare_shim_setup(self.axle, self.settings)
        self.assertFalse(result["ok"])
        self.assertEqual(result["diagnostics"]["failedConstraint"], "damper_min_length")
        self.assertGreater(result["diagnostics"]["failedSetupFraction"], 0.)

    def test_missing_rocker_information_masks_only_dependent_geometry(self):
        self.settings["rockerAxis"] = [None, None, None]
        result = prepare_shim_setup(self.axle, self.settings)
        self.assertTrue(result["ok"], result)
        self.assertNotIn("rocker_damper", result["axle"]["hardpoints"])
        self.assertNotIn("rocker_rod", result["axle"]["hardpoints"])
        self.assertIn("arbSetupUnavailable", result["diagnostics"])
        self.assertEqual(result["axle"]["antiRollBar"]["points"]["arm_tip"], [None] * 3)
        self.settings["damperMaxLengthMm"] = 200
        result = prepare_shim_setup(self.axle, self.settings)
        self.assertFalse(result["ok"])
        self.assertEqual(result["diagnostics"]["failedConstraint"], "damper_length_unresolved")
