"""Regression checks for channel definitions, axis observability and sweep connectivity."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_suspension import fixture
from vehicle_dynamics.models.kinematic_geometry import instantaneous_screw_axis, steering_geometry
from vehicle_dynamics.models.kinematics import alignment_rates, front_view_camber, sweep_kinematics
from vehicle_dynamics.models.suspension import solve_corner


def design(topology="double-wishbone", camber=None, toe=None):
    axles = {name: fixture(topology, "direct") for name in ("front", "rear")}
    for axle in axles.values():
        axle["track"] = 1200.
    axles["rear"]["steered"] = False
    return {
        "axles": axles, "wheelDiameter": 460., "wheelbase": 1600.,
        "kinematics": {
            "reference": {"x": -800., "y": 0.},
            "axles": {name: {"staticCamberDeg": camber, "staticToeInDeg": toe, "rockerAxis": None}
                      for name in axles}
        }
    }


class ReviewChannelTests(unittest.TestCase):
    def test_translating_parallelogram_preserves_pose_and_withholds_finite_centers(self):
        d = design(camber=0., toe=0.)
        for axle in d["axles"].values():
            axle["hardpoints"].update(lca_front=[115, -250, -130], lca_rear=[-115, -250, -130],
                                      lca_outer=[0, -550, -130], uca_front=[115, -250, -310],
                                      uca_rear=[-115, -250, -310], uca_outer=[0, -550, -310],
                                      tie_rod_inner=[90, -250, -200], tie_rod_outer=[90, -550, -200])
        response = sweep_kinematics(d, dict(mode="heave", min=0., max=5., samples=3))
        for row in response["rows"]:
            for axle in d["axles"]:
                self.assertTrue(row["poses"][axle]["ok"])
                self.assertIsNone(row["values"][axle + ".rcHeight"])
                for side, sign in (("left", -1), ("right", 1)):
                    values = row["values"]
                    lateral_arc = 300 - math.sqrt(300**2 - row["input"]**2)
                    self.assertAlmostEqual(values[f"{axle}.{side}.wheelY"], sign * (600 - lateral_arc))
                    for channel in ("screwPitch", "frontICY", "sideICZ"):
                        self.assertIsNone(values[f"{axle}.{side}.{channel}"])

    def test_observability_respects_units_parameter_scale_and_reference_point(self):
        center = np.array([0., 600., -230.])
        offsets = np.array([[0., 0., 0.], [80., 25., 130.], [-90., -10., -110.]])
        v = np.array([0.1, 0.02, -1.])
        for rotation, expected in ((1e-18, False), (1e-5, True)):
            omega = np.array([rotation, 0., 0.])
            for q_scale in (-1e-6, 1000.):
                for length_scale in (0.001, 1., 1000.):
                    for new_origin in ([0., 0., 0.], [2., 30., 1000.]):
                        shift = np.array(new_origin)
                        axis = instantaneous_screw_axis(
                            (center + shift) * length_scale,
                            (v + np.cross(omega, shift)) * length_scale * q_scale,
                            omega * q_scale, marker_offsets=(offsets - shift) * length_scale,
                            condition_number=12.)
                        self.assertEqual(axis["available"], expected, axis)

    def test_axis_angles_independent_of_static_alignment_at_both_sides(self):
        for topology, top_key in (("double-wishbone", "uca_outer"), ("macpherson", "strut_top")):
            d = design(topology)
            result = sweep_kinematics(d, dict(mode="heave", min=-1., max=1., samples=3))
            row = result["rows"][1]
            p = d["axles"]["front"]["hardpoints"]
            dx, dy, dz = np.subtract(p[top_key], p["lca_outer"])
            for side in ("left", "right"):
                key = f"front.{side}."
                self.assertAlmostEqual(row["values"][key+"caster"], math.degrees(math.atan2(-dx, -dz)))
                self.assertAlmostEqual(row["values"][key+"kpi"], math.degrees(math.atan2(dy, -dz)))
                for channel in ("camberFrontView", "trail", "scrub", "groundSeparation"):
                    self.assertIsNone(row["values"][key+channel])

    def test_distinct_camber_projections_and_derivatives_during_combined_motion(self):
        d = design(camber=-3., toe=20.)
        sweep = dict(mode="combined", rackPerBump=0.6, min=3.99, max=4.01, samples=3)
        low, center, high = sweep_kinematics(d, sweep)["rows"]
        for axle, rack_gain in (("front", .6), ("rear", 0.)):
            for side in ("left", "right"):
                key = f"{axle}.{side}."
                pose = center["poses"][axle][side]
                self.assertAlmostEqual(pose["rackMm"], center["input"] * rack_gain)
                # From right triangle geometry, tan(front elevation) =
                # tan(true inclination) / cos(wheel heading).
                inclination = math.radians(center["values"][key+"camber"])
                heading = math.radians(center["values"][key+"steer"])
                projected = math.degrees(math.atan(math.tan(inclination)/math.cos(heading)))
                self.assertAlmostEqual(center["values"][key+"camberFrontView"], projected, places=10)
                derived = (high["values"][key+"camberFrontView"] - low["values"][key+"camberFrontView"])/0.02
                self.assertAlmostEqual(center["values"][key+"camberFrontViewModeGain"], derived, delta=1e-7)
                fixed_rack = []
                for bump in (3.99, 4.01):
                    moved = solve_corner(d["axles"][axle], bump, pose["rackMm"], side=side,
                                         static_alignment={"camberDeg": -3., "toeInDeg": 20.})
                    fixed_rack.append(front_view_camber(moved["spindle"], side))
                self.assertAlmostEqual(center["values"][key+"camberFrontViewGain"],
                                       (fixed_rack[1] - fixed_rack[0]) / .02, delta=1e-7)

    def test_front_view_singularity_independent_of_horizontal_heading(self):
        for side in ("left", "right"):
            self.assertIsNone(front_view_camber([1., 0., 0.], side))
            rates = alignment_rates([1., 0., 0.], [0., 1., 0.], side)
            self.assertIsNone(rates["camberFrontView"])
            self.assertIsNotNone(rates["camber"])

    def test_ground_separation_includes_both_signed_components(self):
        for sign, side in ((-1, "left"), (1, "right")):
            # Offset is signed and negative; unsigned 3-4-5 separation is positive.
            result = steering_geometry([0., 0., -50.], [0., 0., -200.],
                                       [-40., -sign*30., 0.], [0., sign, 0.], side)
            self.assertEqual(result["scrubRadiusMm"], -30.)
            self.assertEqual(result["mechanicalTrailMm"], 40.)
            self.assertEqual(result["groundSeparationMm"], 50.)

    def test_one_failed_corner_blocks_only_farther_inputs_on_same_ray(self):
        d = design(camber=0., toe=0.)
        visits = []
        failed_command = {"bumpMm": -0.8, "rackMm": 0.}
        last = {"bumpMm": -0.7, "rackMm": 0.}

        def observed(axle, bump, rack, **kwargs):
            if axle is d["axles"]["front"] and kwargs["side"] == "left":
                visits.append(bump)
                if bump == -1.:
                    return {"ok":False, "error":None, "reason":"synthetic failed control interval",
                            "diagnostics":{"failedCommand":failed_command, "lastAcceptedCommand":last}}
            return solve_corner(axle, bump, rack, **kwargs)

        with patch("vehicle_dynamics.models.kinematics.solve_corner", side_effect=observed):
            rows = sweep_kinematics(d, dict(mode="heave", min=-3., max=1., samples=5))["rows"]
        self.assertEqual(visits, [0., -1., 1.])
        self.assertEqual([row["input"] for row in rows], [-3., -2., -1., 0., 1.])
        for row in rows[:2]:
            pose = row["poses"]["front"]["left"]
            self.assertFalse(pose["ok"])
            self.assertTrue(row["poses"]["front"]["right"]["ok"])
            self.assertTrue(pose["diagnostics"]["blockedByEarlierSample"])
            self.assertEqual(pose["diagnostics"]["failedCommand"], failed_command)
            self.assertEqual(pose["diagnostics"]["lastAcceptedCommand"], last)
            self.assertEqual(pose["diagnostics"]["requestedCommand"]["bumpMm"], row["input"])


if __name__ == "__main__":
    unittest.main()
