"""Fixed-lower-arm, keyed upper-ball-joint shim assembly. See KINEMATICS-SHIM.md."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .suspension import MAX_CONDITION, MIN_LENGTH, TARGET_MM


_NAMES = ("uca_front to uca_outer", "uca_rear to uca_outer", "tie_rod_inner to tie_rod_outer")


def _system(rotation, change, local_markers, anchors, lengths, normal):
    """Three link residuals and their exact rotation and thickness derivatives."""
    radii = local_markers.copy()
    radii[:2] -= change * normal
    radii = radii @ rotation.T
    links = radii - anchors
    sizes = np.linalg.norm(links, axis=1)
    if np.min(sizes) <= MIN_LENGTH:
        raise ValueError("A shim assembly link collapsed to zero length.")
    directions = links / sizes[:, None]
    thickness_partial = -(directions @ (rotation @ normal))
    thickness_partial[2] = 0.
    return sizes - lengths, np.cross(radii, directions), thickness_partial


def _correct(rotation, change, system):
    """Spatial Newton increments applied on SO(3)."""
    for _ in range(32):
        residual, jacobian, partial = system(rotation, change)
        condition = float(np.linalg.cond(jacobian))
        if not math.isfinite(condition) or condition > MAX_CONDITION:
            raise ValueError("Upper-arm and tie-rod constraints cannot resolve a unique shim assembly rotation.")
        if max(abs(residual)) <= TARGET_MM:
            return {
                "rotation": rotation, "condition": condition,
                "sign": np.linalg.slogdet(jacobian)[0],
                "slope": np.linalg.solve(jacobian, -partial),
                "residual": residual,
            }
        correction = np.linalg.solve(jacobian, -residual)
        scale = min(1., .25 / max(np.linalg.norm(correction), 1e-30))
        for _ in range(14):
            trial = Rotation.from_rotvec(scale*correction).as_matrix() @ rotation
            if np.linalg.norm(system(trial, change)[0]) < np.linalg.norm(residual):
                rotation = trial
                break
            scale *= .5
        else:
            break
    raise ValueError("Upper-arm and tie-rod lengths did not close on a regular shim assembly.")


def solve_camber_shim(axle, face_normal, thickness_change_mm):
    """Return one left assembly path, or a diagnosed failure. Never modifies its inputs.

    steps are in increasing 0..1 fraction of the requested signed thickness change.
    The output rotation transports main-upright markers about the fixed lower ball.
    The upper outboard ball includes its additional actual block translation.
    """
    accepted_change = None
    failed_change = 0.
    try:
        if axle["topology"] != "double-wishbone":
            raise ValueError("The keyed upper ball-joint shim requires a double wishbone.")
        if type(thickness_change_mm) not in (float, int) or not math.isfinite(thickness_change_mm):
            raise ValueError("Fitted minus reference shim thickness must be finite in mm.")
        normal = np.asarray(face_normal, dtype=float)
        if normal.shape != (3,) or not np.isfinite(normal).all() or not np.any(normal):
            raise ValueError("Supply a finite nonzero block-to-upright face normal.")
        normal = normal / np.max(abs(normal))
        normal /= np.linalg.norm(normal)
        p = axle["hardpoints"]
        keys = ("lca_outer", "uca_outer", "uca_front", "uca_rear", "tie_rod_inner", "tie_rod_outer", "wheel_center")
        points = {key: np.asarray(p[key], dtype=float) for key in keys}
        if any(point.shape != (3,) or not np.isfinite(point).all() for point in points.values()):
            raise ValueError("The camber shim requires finite axle-local hardpoint XYZ coordinates.")
        lower = points["lca_outer"]
        local = np.array([points[k] - lower for k in ("uca_outer", "uca_outer", "tie_rod_outer")])
        anchors = np.array([points[k] - lower for k in ("uca_front", "uca_rear", "tie_rod_inner")])
        lengths = np.linalg.norm(local - anchors, axis=1)
        if min(lengths) <= MIN_LENGTH:
            raise ValueError("A shim reference arm or tie rod has unresolved length.")
        if thickness_change_mm == 0:
            neutral = {k: points[k].tolist() for k in ("lca_outer", "uca_outer", "tie_rod_outer", "wheel_center")}
            return {"ok": True, "steps": [{"fraction": 0., "rotationMatrix": np.eye(3).tolist(), "points": neutral}],
                    "diagnostics": {"maxConditionNumber": None, "maxResidualMm": 0.,
                                    "constraintResidualsMm": dict.fromkeys(_NAMES, 0.), "thicknessChangeMm": 0.}}

        def system(rotation, change):
            return _system(rotation, change, local, anchors, lengths, normal)

        # A necessary triangle inequality independent of the Newton method.
        largest_span = min(np.linalg.norm(anchors[:2], axis=1) + lengths[:2])
        if abs(thickness_change_mm) > np.linalg.norm(local[0]) + largest_span:
            failed_change = thickness_change_mm
            raise ValueError("The required upper-to-lower ball distance exceeds the upper arm's geometric reach.")

        # Bound initial work for extreme inputs; adaptive bisection resolves local curvature.
        interval_count = min(64, max(1, math.ceil(abs(thickness_change_mm) / 1.0)))
        fractions = [(i / interval_count, 0) for i in reversed(range(interval_count + 1))]
        steps = []
        previous = None
        last_fraction = 0.
        max_condition = max_residual = 0.
        while fractions:
            fraction, depth = fractions.pop()
            failed_change = fraction * thickness_change_mm
            try:
                seed = previous["rotation"] if previous else np.eye(3)
                pose = _correct(seed, failed_change, system)
                if previous:
                    actual = Rotation.from_matrix(pose["rotation"] @ seed.T).as_rotvec()
                    prediction = previous["slope"] * (failed_change - accepted_change)
                    scale = max(np.linalg.norm(actual), np.linalg.norm(prediction), 1e-8)
                    if (pose["sign"] != previous["sign"] or np.linalg.norm(actual) > math.radians(10)
                            or np.linalg.norm(actual - prediction) > .5 * scale):
                        raise ValueError("The setup step cannot resolve continuity of the neutral shim assembly.")
            except (ValueError, np.linalg.LinAlgError):
                if previous and depth < 12:
                    fractions.extend([(fraction, depth+1), ((last_fraction+fraction)/2, depth+1)])
                    continue
                raise
            rotation = pose["rotation"]
            upper = lower + rotation @ (local[0] - failed_change * normal)
            tie = lower + rotation @ local[2]
            center = lower + rotation @ (points["wheel_center"] - lower)
            steps.append({"fraction": fraction, "rotationMatrix": rotation.tolist(),
                          "points": {"lca_outer": lower.tolist(), "uca_outer": upper.tolist(),
                                     "tie_rod_outer": tie.tolist(), "wheel_center": center.tolist()}})
            max_condition = max(max_condition, pose["condition"])
            max_residual = max(max_residual, float(max(abs(pose["residual"]))))
            previous, accepted_change, last_fraction = pose, failed_change, fraction
        return {"ok": True, "steps": steps,
                "diagnostics": {"maxConditionNumber": max_condition, "maxResidualMm": max_residual,
                                "constraintResidualsMm": dict(zip(_NAMES, map(float, previous["residual"]))),
                                "thicknessChangeMm": float(thickness_change_mm)}}
    except (ValueError, TypeError, KeyError, OverflowError, np.linalg.LinAlgError) as error:
        return {"ok": False, "reason": str(error),
                "diagnostics": {"lastAcceptedThicknessChangeMm": accepted_change, "failedThicknessChangeMm": failed_change}}
