"""Independent held-coordinate tests for the dashboard rack-response channels."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
from pydantic import ValidationError
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_shim_sweep import request
from vehicle_dynamics.kinematics_schemas import KinematicsSweepRequest
from vehicle_dynamics.models.kinematics import sweep_kinematics
from vehicle_dynamics.models.suspension import solve_corner


def sweep(payload):
    parsed = KinematicsSweepRequest.model_validate(payload).model_dump()
    return sweep_kinematics(parsed["design"], parsed["sweep"])["rows"]


class RackResponseTests(unittest.TestCase):
    def test_lower_arm_damper_hold_recovers_exact_physical_kingpin(self):
        payload = request()
        front = payload["design"]["axles"]["front"]
        front["actuationAttachment"] = "lower-wishbone"
        front["hardpoints"]["uca_outer"][0] = -15.
        payload["sweep"] = dict(mode="combined", min=-5., max=5., rackPerBump=.4, samples=3)
        for row in sweep(payload):
            for side in ("left", "right"):
                entity = "front." + side + "."
                values = row["values"]
                for virtual, physical in (("Caster","caster"),("Kpi","kpi"),("Trail","trail"),("Offset","scrub")):
                    self.assertAlmostEqual(values[entity+"responseDamper"+virtual], values[entity+physical], delta=1e-8)
                self.assertAlmostEqual(values[entity+"responseDamperPitch"], 0., delta=1e-8)
                points = row["poses"]["front"][side]["points"]
                lower, upper, outer, inner = (np.array(points[k]) for k in
                    ("lca_outer", "uca_outer", "tie_rod_outer", "tie_rod_inner"))
                kingpin = (upper - lower) / np.linalg.norm(upper - lower)
                tie = outer - inner
                # Constant tie length -> tie dot [theta' kingpin x (outer-lower) - e_y] = 0.
                rad_per_mm = tie[1] / (tie @ np.cross(kingpin, outer-lower))
                self.assertAlmostEqual(values[entity+"responseDamperAngularRate"],
                                       math.degrees(abs(rad_per_mm)), delta=1e-9)
                self.assertGreater(abs(values[entity+"responseHubPitch"]), .1)

    def test_multilink_fixed_damper_agrees_with_independently_matched_positions(self):
        payload = request("multi-link")
        payload["sweep"] = dict(mode="combined", min=3., max=5., samples=3, rackPerBump=.7)
        row = sweep(payload)[1]
        pose = row["poses"]["front"]["left"]
        p = pose["points"]
        length = math.dist(p["actuation_outer"], p["damper_top"])
        axle = payload["design"]["axles"]["front"]
        bump, rack = pose["bumpMm"], pose["rackMm"]

        def independently_held_pose(q):
            # Invert the finite-motion eye-to-eye constraint using Brent's method;
            # the analytic compression derivatives and twist extractor are not used.
            def eye_length_error(b):
                solved = solve_corner(axle, float(b), q)
                self.assertTrue(solved["ok"])
                points = solved["points"]
                return math.dist(points["actuation_outer"], points["damper_top"]) - length

            fitted_bump = brentq(eye_length_error, bump-.2, bump+.2, xtol=1e-12)
            solved = solve_corner(axle, float(fitted_bump), q)
            self.assertLess(abs(eye_length_error(fitted_bump)), 1e-9)
            return solved

        values = row["values"]
        center = np.array(p["wheel_center"])
        contact = np.array([values[f"front.left.contact{k}"] for k in "XYZ"])
        forward = -np.cross(pose["spindle"], [0., 0., 1.])
        forward /= np.linalg.norm(forward)
        outward = -np.cross([0., 0., 1.], forward)
        for h in (.03, .015):
            minus, plus = independently_held_pose(rack-h), independently_held_pose(rack+h)
            v = (np.array(plus["points"]["wheel_center"]) - minus["points"]["wheel_center"]) / (2*h)
            rplus, rminus = (Rotation.from_rotvec(q["rotation"]) for q in (plus, minus))
            w = (rplus * rminus.inv()).as_rotvec() / (2*h)
            speed2 = w @ w
            axispoint = center + np.cross(w, v) / speed2
            ground = axispoint + (contact[2]-axispoint[2])/w[2]*w
            upward = w if w[2] < 0 else -w
            expected = {
                "Caster": math.degrees(math.atan2(-upward[0], -upward[2])),
                "Kpi": math.degrees(math.atan2(upward[1], -upward[2])),
                "AngularRate": math.degrees(math.sqrt(speed2)), "Pitch": w @ v / speed2,
                "Offset": (contact-ground) @ outward, "Trail": (ground-contact) @ forward,
            }
            for channel, value in expected.items():
                with self.subTest(step=h, channel=channel):
                    self.assertAlmostEqual(values["front.left.responseDamper"+channel], value, delta=1e-4)
            self.assertIsNone(values["front.left.caster"])
            self.assertIsNotNone(values["front.left.responseHubCaster"])

    def test_missing_alignment_or_rocker_or_unsteered_axle_gate_only_dependent_fields(self):
        payload = request("multi-link", actuation="pushrod")
        payload["design"]["kinematics"]["axles"]["front"].update(staticToeInDeg=None)
        row = sweep(payload)[1]
        for side in ("left", "right"):
            values = row["values"]
            for metric in ("Caster", "Kpi", "Pitch", "AngularRate"):
                self.assertIsNotNone(values[f"front.{side}.responseHub{metric}"])
            for metric in ("Trail", "Offset"):
                self.assertIsNone(values[f"front.{side}.responseHub{metric}"])
            for metric in ("Caster","Kpi","Pitch","AngularRate","Trail","Offset"):
                self.assertIsNone(values[f"front.{side}.responseDamper{metric}"])
                self.assertIn("rocker", row["unavailable"][f"front.{side}.responseDamper{metric}"].lower())
                for hold in ("Hub", "Damper"):
                    self.assertIsNone(values[f"rear.{side}.response{hold}{metric}"])
                    self.assertIn("fixed rack", row["unavailable"][f"rear.{side}.response{hold}{metric}"])

    def test_constant_length_lower_arm_damper_cannot_specify_unique_hold(self):
        payload = request()
        front = payload["design"]["axles"]["front"]
        front["actuationAttachment"] = "lower-wishbone"
        # Putting the fixed eye on the pivot line preserves length under all arm rotations.
        front["hardpoints"]["damper_top"] = front["hardpoints"]["lca_front"][:]
        row = sweep(payload)[1]
        self.assertIsNone(row["values"]["front.left.responseDamperPitch"])
        self.assertIn("unique", row["unavailable"]["front.left.responseDamperPitch"])
        self.assertIsNotNone(row["values"]["front.left.responseHubPitch"])

    def test_combined_request_requires_signed_gain_and_checks_each_steered_rack(self):
        payload = request()
        for mode, extra, maximum, valid in (
            ("combined", {}, 5, False), ("combined", {"rackPerBump": True}, 5, False),
            ("pitch", {"rackPerBump": .2}, 5, False), ("heave", {"rackPerBump": 0.}, 5, False),
            ("combined", {"rackPerBump": -6.}, 5, True), ("combined", {"rackPerBump": -6.}, 5.1, False),
            ("combined", {"rackPerBump": 0.}, 100, True), ("combined", {"rackPerBump": 0.}, 101, False),
        ):
            payload["sweep"] = dict(mode=mode, min=-5, max=maximum, samples=3, **extra)
            with self.subTest(sweep=payload["sweep"]):
                if valid:
                    KinematicsSweepRequest.model_validate(payload)
                else:
                    with self.assertRaises(ValidationError):
                        KinematicsSweepRequest.model_validate(payload)
        payload["sweep"] = dict(mode="combined", min=-5., max=5., samples=3, rackPerBump=.5)
        rear = payload["design"]["axles"]["rear"]
        rear.update(steered=True, rackTravel=4.)
        with self.assertRaisesRegex(ValidationError, "rack stroke"):
            KinematicsSweepRequest.model_validate(payload)
        rear["steered"] = False
        KinematicsSweepRequest.model_validate(payload)


if __name__ == "__main__":
    unittest.main()
