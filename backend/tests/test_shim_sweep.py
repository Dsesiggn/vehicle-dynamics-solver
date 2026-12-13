"""Upper-ball-joint shim tests at the same request boundary as the dashboard."""
from copy import deepcopy
import math
import sys
from pathlib import Path
import unittest

from fastapi.testclient import TestClient

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_suspension import fixture
from vehicle_dynamics.app import create_app
from vehicle_dynamics.kinematics_schemas import KinematicsSweepRequest
from vehicle_dynamics.models.kinematics import sweep_kinematics


def request(topology="double-wishbone", actuation="direct"):
    front = fixture(topology, actuation)
    front.update(track=1200., rackLength=440., mounting="direct" if actuation=="direct" else "bell-crank")
    rear = deepcopy(front)
    rear["steered"] = False
    return {
        "design": {
            "version": 2, "coordinateSystem": "SAE_J670_Z_DOWN", "hardpointFrame": "AXLE_LOCAL",
            "lengthUnit": "mm", "name": "Keyed shim test", "wheelbase": 1600., "wheelDiameter": 460.,
            "axles": {"front": front, "rear": rear},
            "kinematics": {"axles": {name: {"staticCamberDeg": -1.3, "staticToeInDeg": .2}
                                     for name in ("front", "rear")}}
        },
        "sweep": {"mode": "heave", "min": -1., "max": 1., "samples": 3}
    }


def shim(**changes):
    return dict({"enabled": True, "fittedThicknessMm": 5., "referenceThicknessMm": 3.,
                 "faceNormal": [0., -1., 0.]}, **changes)


def solve(payload):
    parsed = KinematicsSweepRequest.model_validate(payload).model_dump()
    original = deepcopy(parsed)
    result = sweep_kinematics(parsed["design"], parsed["sweep"])
    assert parsed == original, "Computing the fitted setup mutated the reference assembly"
    return result


class ShimSweepTests(unittest.TestCase):
    def test_enabled_shim_requires_complete_inputs_and_compatible_topology(self):
        client = TestClient(create_app())
        for topology, change, message in [
            ("double-wishbone", {"faceNormal": [None, 1., 0.]}, "normal"),
            ("double-wishbone", {"faceNormal": [0., 0., 0.]}, "normal"),
            ("double-wishbone", {"fittedThicknessMm": None}, "thickness"),
            ("double-wishbone", {"referenceThicknessMm": -1.}, "greater than or equal"),
            ("macpherson", {}, "double-wishbone"),
        ]:
            with self.subTest(topology=topology, change=change):
                payload = request(topology)
                payload["design"]["kinematics"]["axles"]["front"]["camberShim"] = shim(**change)
                response = client.post("/api/v1/kinematics/sweep", json=payload)
                self.assertEqual(response.status_code, 422)
                self.assertIn(message, response.text)

    def test_disabled_draft_and_zero_thickness_change_preserve_reference_results(self):
        payload = request()
        reference = solve(payload)
        self.assertEqual(reference["setup"]["front"], {"enabled": False, "ok": True})
        settings = payload["design"]["kinematics"]["axles"]["front"]
        settings["camberShim"] = shim(enabled=False, faceNormal=[None, None, None], fittedThicknessMm=None)
        draft = solve(payload)
        self.assertEqual(reference["rows"], draft["rows"])
        settings["camberShim"] = shim(fittedThicknessMm=3.)
        unchanged = solve(payload)
        self.assertTrue(unchanged["setup"]["front"]["ok"])
        for actual, expected in zip(unchanged["rows"], reference["rows"]):
            for key in ("wheelX", "wheelY", "wheelZ", "camber", "toe", "compression"):
                self.assertAlmostEqual(actual["values"]["front.left."+key], expected["values"]["front.left."+key], places=9)

    def test_fitted_track_and_alignment_use_the_reassembled_static_pose(self):
        payload = request()
        settings = payload["design"]["kinematics"]["axles"]["front"]
        settings["camberShim"] = shim()
        source = payload["design"]["axles"]["front"]["hardpoints"]
        response = solve(payload)
        self.assertTrue(response["setup"]["front"]["ok"], response["setup"]["front"])
        fitted = response["rows"][1]
        left, right = fitted["poses"]["front"]["left"], fitted["poses"]["front"]["right"]
        self.assertTrue(left["ok"] and right["ok"], fitted["poses"]["front"])
        self.assertAlmostEqual(fitted["values"]["front.trackChange"], 0., places=8)
        self.assertAlmostEqual(fitted["values"]["front.track"], -2 * left["points"]["wheel_center"][1], places=8)
        self.assertGreater(abs(fitted["values"]["front.left.camber"] - settings["staticCamberDeg"]), .01)
        self.assertAlmostEqual(fitted["values"]["front.left.deltaCamber"], 0., places=8)
        for point in ("wheel_center", "lca_outer", "uca_outer", "tie_rod_outer"):
            x,y,z = left["points"][point]
            self.assertLess(math.dist(right["points"][point], [x,-y,z]), 1e-7)
        self.assertLess(math.dist(left["points"]["lca_outer"], source["lca_outer"]), 1e-7)
        for inner, outer in (("uca_front", "uca_outer"), ("uca_rear", "uca_outer"), ("tie_rod_inner", "tie_rod_outer")):
            self.assertAlmostEqual(math.dist(left["points"][inner], left["points"][outer]),
                                   math.dist(source[inner], source[outer]), places=6)

    def test_setup_failure_only_removes_affected_axle(self):
        for first, second in (("uca_front", "uca_rear"), ("lca_front", "lca_outer")):
            with self.subTest(first=first, second=second):
                payload = request()
                front = payload["design"]["axles"]["front"]["hardpoints"]
                front[first] = list(front[second])
                payload["design"]["kinematics"]["axles"]["front"]["camberShim"] = shim()
                result = solve(payload)
                self.assertFalse(result["setup"]["front"]["ok"])
                for row in result["rows"]:
                    self.assertFalse(row["poses"]["front"]["ok"])
                    self.assertTrue(row["poses"]["rear"]["ok"])
                    self.assertIsNone(row["values"]["front.left.camber"])
                    self.assertTrue(row["unavailable"]["front.left.camber"])
                    self.assertIsNotNone(row["values"]["rear.left.camber"])

    def test_unmeasured_shock_axis_and_alignment_leave_independent_fitted_geometry_available(self):
        payload = request(actuation="pushrod")
        settings = payload["design"]["kinematics"]["axles"]["front"]
        settings.update(camberShim=shim(), staticCamberDeg=None, staticToeInDeg=None)
        result = solve(payload)
        self.assertTrue(result["setup"]["front"]["ok"], result["setup"]["front"])
        for row in result["rows"]:
            pose = row["poses"]["front"]["left"]
            self.assertTrue(pose["ok"])
            self.assertEqual(pose["alignmentReference"], "nominal-zero-static-alignment")
            self.assertTrue(row["poses"]["rear"]["ok"])
            for field in ("camber", "toe", "compression", "motionRatio", "point_rocker_damper_X"):
                self.assertIsNone(row["values"]["front.left."+field])
            self.assertIsNotNone(row["values"]["front.left.caster"])
            self.assertNotIn("rocker_damper", pose["points"])


if __name__ == "__main__":
    unittest.main()
