"""Install an upper shim in the reference axle before evaluating rig commands."""
from copy import deepcopy
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .arb_kinematics import solve_arb
from .camber_shim import solve_camber_shim
from .suspension import _actuator, _model, _travel_limit, _wishbone_pickup


def prepare_shim_setup(axle, alignment):
    """Prepare one immutable left-reference installation; downstream corners mirror it."""
    shim = alignment.get("camberShim") or {}
    if not shim.get("enabled"):
        return {"ok": True, "axle": axle, "alignment": alignment, "diagnostics": {"enabled": False}}
    delta = shim["fittedThicknessMm"] - shim["referenceThicknessMm"]
    installation = solve_camber_shim(axle, shim["faceNormal"], delta)
    diagnostics = dict(installation.get("diagnostics", {}), enabled=True, thicknessChangeMm=delta)
    if not installation["ok"]:
        return {"ok": False, "reason": installation["reason"], "diagnostics": diagnostics}
    if delta == 0:
        return {"ok": True, "axle": axle, "alignment": alignment, "diagnostics": diagnostics}
    try:
        return _install_components(axle, alignment, installation["steps"], diagnostics)
    except (ValueError, KeyError, ArithmeticError, np.linalg.LinAlgError) as error:
        return {"ok": False, "reason": f"Shim installation geometry is unresolved: {error}",
                "diagnostics": {**diagnostics, "failedConstraint": "setup_carrier"}}


def _install_components(axle, alignment, steps, diagnostics):
    fitted = deepcopy(axle)
    settings = deepcopy(alignment)
    measured = all(alignment.get(key) is not None for key in ("staticCamberDeg", "staticToeInDeg"))
    static = ({"camberDeg": alignment["staticCamberDeg"], "toeInDeg": alignment["staticToeInDeg"]}
              if measured else None)
    model = _model(axle, "left", static)
    original = model["points"]
    lower = original["lca_outer"]
    rocker_axis = alignment.get("rockerAxis")
    if not rocker_axis or None in rocker_axis:
        rocker_axis = None
    missing_rocker = axle["actuation"] != "direct" and rocker_axis is None
    rocker_angle = 0.
    path = []
    for step in steps:
        rotation = np.asarray(step["rotationMatrix"])
        points = original.copy()
        points.update({key: np.asarray(point) for key, point in step["points"].items()})
        if model["attachment"] == "upright":
            points["actuation_outer"] = lower + rotation @ (original["actuation_outer"] - lower)
        else:
            points["actuation_outer"], _ = _wishbone_pickup(model, points)
        actuator = _actuator(axle, model, points, rocker_axis, rocker_angle)
        if not actuator["ok"] and not missing_rocker:
            return {"ok": False, "reason": "Shim setup actuator: " + actuator["reason"],
                    "diagnostics": {**diagnostics, "failedSetupFraction": step["fraction"],
                                    "failedConstraint": "setup_actuator"}}
        if actuator["ok"] and actuator["angleRad"] is not None:
            rocker_angle = actuator["angleRad"]
        limit = _travel_limit(axle, model, points, rotation, actuator,
                              settings.get("damperMinLengthMm"), settings.get("damperMaxLengthMm"))
        if limit:
            return {"ok": False, "reason": "Shim setup: " + limit["reason"],
                    "diagnostics": {**diagnostics, "failedSetupFraction": step["fraction"],
                                    "failedConstraint": limit["constraint"],
                                    "limitViolationMm": limit.get("limitViolationMm")}}
        path.append({"ok": True, "side": "left", "actuator": actuator,
                     "points": {key: point.tolist() for key, point in points.items()},
                     "rotation": Rotation.from_matrix(rotation).as_rotvec().tolist()})
    final = path[-1]
    fitted["hardpoints"] = dict(final["points"])
    fitted["track"] = -2 * fitted["hardpoints"]["wheel_center"][1]
    if missing_rocker:
        for key in ("rocker_rod", "rocker_damper"):
            del fitted["hardpoints"][key]
        diagnostics["actuatorSetupUnavailable"] = final["actuator"]["reason"]

    arb = fitted.get("antiRollBar")
    if arb and arb.get("enabled"):
        result = solve_arb(axle, {**final, "_path": path}, settings)
        if result["available"]:
            arb["points"].update(arm_tip=result["tip"], link_pickup=result["pickup"])
            diagnostics["setupArbArmRotationDeg"] = result["angleDeg"]
        else:
            complete = (settings.get("arbModel") == "straight-transverse"
                        and settings.get("arbAttachment") is not None
                        and all(None not in arb["points"][key] for key in ("bend", "arm_tip", "link_pickup")))
            unresolved_carrier = missing_rocker and settings.get("arbAttachment") == "rocker"
            if complete and not unresolved_carrier:
                return {"ok": False, "reason": "Shim setup U-bar: " + result["reason"],
                        "diagnostics": {**diagnostics, "failedConstraint": "setup_arb"}}
            diagnostics["arbSetupUnavailable"] = result["reason"]
            arb["points"].update(arm_tip=[None] * 3, link_pickup=[None] * 3)

    # Solve_corner uses the left outward spindle and toe-in/tilt convention.
    spindle = rotation @ model["spindle"]
    camber = math.degrees(math.atan2(spindle[2], math.hypot(spindle[0], spindle[1])))
    toe = math.degrees(math.atan2(spindle[0], -spindle[1]))
    if abs(camber) >= 90 or abs(toe) >= 90:
        return {"ok": False, "reason": "Shimmed spindle left the supported forward-facing alignment range.",
                "diagnostics": {**diagnostics, "failedConstraint": "fitted_alignment"}}
    if measured:
        settings.update(staticCamberDeg=camber, staticToeInDeg=toe)
        diagnostics.update(fittedCamberDeg=camber, fittedToeInDeg=toe)
    else:
        settings.update(staticCamberDeg=None, staticToeInDeg=None)
        settings["_previewStaticAlignment"] = {"camberDeg": camber, "toeInDeg": toe}
    diagnostics.update(fittedTrackMm=fitted["track"], setupDamperCompressionMm=final["actuator"]["compression"])
    return {"ok": True, "axle": fitted, "alignment": settings, "diagnostics": diagnostics}
