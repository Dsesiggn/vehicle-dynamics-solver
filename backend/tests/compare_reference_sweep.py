"""Compare Studio's exported front-left channels to Suspension Explorer's pinned sweep.

Run directly with the backend Python. With --fixture-dir, all inputs are local.
Otherwise only the three pinned text files are fetched. This checker is excluded
from unittest discovery so routine backend tests need no network access.
"""
import argparse
import csv
import hashlib
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vehicle_dynamics.kinematics_schemas import KinematicsSweepRequest
from vehicle_dynamics.models.kinematics import sweep_kinematics


REVISION = "3af409734a4abe00ab7b9af71093e33c1ee496b6"
BASE_URL = f"https://raw.githubusercontent.com/suspension-explorer/suspension-explorer-core/{REVISION}/tests/data/"
FILES = {
    "geometry.yaml": "5944617f6e6daaccb8b51e712434486fc1ec3fbcc88a93a676b54a97bc62ba2f",
    "sweep.yaml": "c54e0721a10e2c03eefbe245bdb4927393fbeb7d6c0e51949e8a8202b2885621",
    "e2e/output.csv": "f5fcf08a6f1f7ebddeb74b1d7b6abc785f76fb5e2ceccb919e8978328302420a",
}
NAMES = {
    "lca_front": "lower_wishbone_inboard_front", "lca_rear": "lower_wishbone_inboard_rear",
    "lca_outer": "lower_wishbone_outboard", "uca_front": "upper_wishbone_inboard_front",
    "uca_rear": "upper_wishbone_inboard_rear", "uca_outer": "upper_wishbone_outboard",
    "tie_rod_inner": "trackrod_inboard", "tie_rod_outer": "trackrod_outboard",
    "wheel_center": "axle_outboard",
}
MARKERS = {name: NAMES[name] for name in ("lca_outer", "uca_outer", "tie_rod_outer")}
MARKERS["wheel_center"] = "wheel_center"
CHANNELS = {
    "camberFrontView": ("camber", "deg"), "toe": ("toe_angle", "deg"),
    "caster": ("caster", "deg"), "kpi": ("kpi", "deg"),
    "scrub": ("steering_axis_offset_ground", "mm"), "trail": ("mechanical_trail", "mm"),
    "groundSeparation": ("scrub_radius", "mm"),
}
TOLERANCE = {"mm": 5e-6, "deg": 1e-6}
FRAME = np.array([1., -1., -1.])


def load_inputs(directory):
    contents = {}
    for name, digest in FILES.items():
        if directory is None:
            data = subprocess.run(["curl", "--max-time", "30", "--fail", "--silent", "--show-error",
                                   BASE_URL + name], check=True, stdout=subprocess.PIPE).stdout
        else:
            data = (directory / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError(f"Unexpected SHA-256 for {name}. Expected {digest}.")
        contents[name] = data.decode("utf-8")
    return contents


def scalar(document, name):
    # The fixed, hashed YAML uses plain numeric scalars and inline XYZ mappings.
    return float(re.search(rf"^\s*{name}:\s+([-\d.]+)", document, re.MULTILINE)[1])


def studio_design(geometry, rack_span):
    points = {name: FRAME * np.array([float(x), float(y), float(z)])
              for name, x, y, z in re.findall(
                  r"^\s*(\w+): \{x: ([-\d.]+), y: ([-\d.]+), z: ([-\d.]+)\}",
                  geometry, re.MULTILINE)}
    if (scalar(geometry, "offset") != 0
            or scalar(geometry, "design_thickness") != scalar(geometry, "setup_thickness")):
        raise ValueError("This fixture comparison requires zero wheel offset and unchanged shims.")
    hp = {name: points[source].tolist() for name, source in NAMES.items()}
    # Schema-only passive length monitor along the lower fore leg. Neither end
    # drives the upright pose. No published actuator response is compared.
    hp.update(damper_top=hp["lca_front"], actuation_outer=hp["lca_outer"])
    axle = dict(topology="double-wishbone", steered=True, actuation="direct", mounting="direct",
                actuationAttachment="lower-wishbone", rackTravel=rack_span, hardpoints=hp,
                rackLength=-2 * hp["tie_rod_inner"][1], track=-2 * hp["wheel_center"][1])
    x, y, z = points["axle_outboard"] - points["axle_inboard"]
    alignment = dict(staticCamberDeg=math.degrees(math.atan2(z, math.hypot(x, y))),
                     staticToeInDeg=math.degrees(math.atan2(x, -y)))
    diameter = (25.4 * scalar(geometry, "rim_diameter")
                + 2 * scalar(geometry, "section_width") * scalar(geometry, "aspect_ratio"))
    return dict(version=2, name="Suspension Explorer reference corner",
                coordinateSystem="SAE_J670_Z_DOWN", hardpointFrame="AXLE_LOCAL", lengthUnit="mm",
                wheelbase=scalar(geometry, "wheelbase"), wheelDiameter=diameter,
                axles=dict(front=axle, rear={**axle, "steered": False}),
                kinematics=dict(axles=dict(front=alignment, rear=alignment)))


def result_at(design, bump, rack):
    # The source path does not run through neutral. Compare each target by
    # following Studio's straight ray out from its reference assembly.
    if bump:
        q = bump
        sweep = dict(mode="combined", rackPerBump=rack / bump)
    else:
        q = rack
        sweep = dict(mode="steering")
    sweep.update(min=min(0., q), max=max(0., q), samples=3)
    req = KinematicsSweepRequest.model_validate(dict(design=design, sweep=sweep)).model_dump()
    rows = sweep_kinematics(req["design"], req["sweep"])["rows"]
    row = next(row for row in rows if row["input"] == q)
    pose = row["poses"]["front"]["left"]
    if not pose["ok"]:
        raise ValueError(f"Front-left corner unavailable at b={bump}, r={rack}: {pose['reason']}")
    return row["values"]


def compare(directory):
    files = load_inputs(directory)
    plan = files["sweep.yaml"]
    steps = int(scalar(plan, "steps"))
    # The first target block specifies upstream rack Y, the second wheel Z.
    rack_target, wheel_target = plan.split("  - type: ")[1:]
    rack = -np.linspace(scalar(rack_target, "start"), scalar(rack_target, "stop"), steps)
    bump = np.linspace(scalar(wheel_target, "start"), scalar(wheel_target, "stop"), steps)
    design = studio_design(files["geometry.yaml"], float(np.ptp(rack)))
    hp = design["axles"]["front"]["hardpoints"]
    lines = files["e2e/output.csv"].splitlines()
    for name in ("geometry", "sweep"):
        if f"# {name}_hash: {FILES[name + '.yaml']}" not in lines:
            raise ValueError(f"Upstream CSV references a different {name} input.")
    rows = csv.DictReader(line for line in lines if not line.startswith("#"))
    metrics = {"uprightMarkerDistance": ("mm", [])}
    metrics.update({name: (unit, []) for name, (_, unit) in CHANNELS.items()})
    retained = 0
    for i, (b, r, row) in enumerate(zip(bump, rack, rows, strict=True)):
        if (int(row["step_index"]) != i or row["solver_converged"] != "True"
                or not math.isclose(float(row["target_rack"]), -hp["tie_rod_inner"][1] - r, abs_tol=1e-10)
                or not math.isclose(float(row["target_wheel_center_z"]), -hp["wheel_center"][2] + b, abs_tol=1e-10)):
            raise ValueError(f"Published row {i} disagrees with the sweep specification or failed closure.")
        if abs(b) > 100:
            continue
        values = result_at(design, float(b), float(r))
        for marker, source in MARKERS.items():
            actual = [values[f"front.left.point_{marker}_{axis}"] for axis in "XYZ"]
            expected = FRAME * [float(row[f"{source}_{axis}"]) for axis in "xyz"]
            metrics["uprightMarkerDistance"][1].append(math.dist(actual, expected))
        for name, (source, _) in CHANNELS.items():
            metrics[name][1].append(values["front.left." + name] - float(row[source]))
        retained += 1
    if (retained, steps) != (36, 41):
        raise ValueError(f"Unexpected sample count {retained}/{steps}.")
    print(f"Compared {retained} of {steps} reference targets. Omitted {steps-retained} outside +/-100 mm.")
    failed = False
    for name, (unit, errors) in metrics.items():
        worst = max(abs(error) for error in errors)
        rms = math.sqrt(sum(error * error for error in errors) / len(errors))
        passed = math.isfinite(rms) and worst <= TOLERANCE[unit]
        print(f"{name:22s} max {worst:.9g} {unit}, RMS {rms:.9g} {unit}  {'PASS' if passed else 'FAIL'}")
        failed |= not passed
    return int(failed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture-dir", type=Path,
                        help="Offline upstream tests/data directory with geometry.yaml, sweep.yaml and e2e/output.csv")
    args = parser.parse_args()
    sys.exit(compare(args.fixture_dir))
