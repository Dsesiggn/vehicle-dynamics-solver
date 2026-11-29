"""Local rack-response axes at specified holds. See KINEMATICS-REACHABILITY.md."""

import math

import numpy as np

from .kinematic_geometry import instantaneous_screw_axis, steering_geometry, upright_marker_offsets
from .suspension import actuator_velocity, corner_velocity


HOLDS = (("Hub", "wheel-center height"), ("Damper", "damper length"))
METRICS = (
    ("Caster", "caster", "deg", "casterDeg"),
    ("Kpi", "KPI", "deg", "kingpinInclinationDeg"),
    ("Trail", "mechanical trail", "mm", "mechanicalTrailMm"),
    ("Offset", "signed lateral ground offset", "mm", "scrubRadiusMm"),
    ("Pitch", "screw pitch", "mm/rad", "pitchMmPerRad"),
    ("AngularRate", "angular speed per rack displacement", "deg/mm", "angularRate"),
)


def response_channels():
    return [
        (f"response{key}{metric}", f"Rack-response {title} · fixed {hold}", unit, "Steering",
         f"Instantaneous steering response per unit rack travel at fixed {hold}. "
         "Axis inclination and support-height offsets are in the chassis frame.")
        for key, hold in HOLDS for metric, title, unit, _ in METRICS
    ]


def rack_responses(axle, pose, local_bump, center, contact, rocker_axis):
    """Obtain both rack partials at this pose, in front-origin SAE coordinates."""
    if not axle["steered"]:
        return dict.fromkeys(("Hub", "Damper"), {"reason": "This axle has a fixed rack."})
    rack = corner_velocity(axle, pose, bump_rate=0., rack_rate=1.)
    if not rack["ok"]:
        return dict.fromkeys(("Hub", "Damper"), {"reason": rack["reason"]})
    offsets = upright_marker_offsets(pose["points"])
    condition = rack["conditionNumber"]

    def geometry(linear, angular):
        axis = instantaneous_screw_axis(center, linear, angular, marker_offsets=offsets,
                                        condition_number=condition)
        if not axis["available"]:
            return axis
        origin = np.asarray(axis["point"])
        result = steering_geometry(origin, origin + np.asarray(axis["direction"]),
                                   contact.get("point"), pose["spindle"], pose["side"],
                                   contact_reason=contact.get("reason"))
        return {**result, "pitchMmPerRad": axis["pitchMmPerRad"],
                "angularRate": math.degrees(axis["angularMagnitude"])}

    v = np.asarray(rack["linear"])
    omega = np.asarray(rack["angular"])
    hub = geometry(v, omega)
    bump_act = actuator_velocity(axle, pose, local_bump, rocker_axis=rocker_axis)
    rack_act = actuator_velocity(axle, pose, rack, rocker_axis=rocker_axis)
    for derivative in (bump_act, rack_act):
        if not derivative["ok"]:
            return {"Hub": hub, "Damper": {"reason": derivative["reason"]}}
    cb = bump_act["compressionRate"]
    scale = max(1., np.linalg.norm(local_bump["linear"]),
                np.linalg.norm(local_bump["angular"]) * np.max(np.linalg.norm(offsets, axis=1)))
    if abs(cb) <= max(1e-10, 32 * np.finfo(float).eps * condition) * scale:
        return {"Hub": hub, "Damper": {"reason": "Damper length cannot resolve a unique bump response at this position."}}
    db_dr = -rack_act["compressionRate"] / cb
    held = geometry(v + db_dr * np.asarray(local_bump["linear"]),
                    omega + db_dr * np.asarray(local_bump["angular"]))
    return {"Hub": hub, "Damper": held}
