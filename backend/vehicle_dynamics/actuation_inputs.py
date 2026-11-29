"""Shared validation for the measured damper lengths and directed rocker axis."""
import math


def unit_rocker_axis(axis):
    if not isinstance(axis, (list, tuple)) or len(axis) != 3 or any(
        type(component) not in (int, float) or not math.isfinite(component) for component in axis
    ):
        raise ValueError("Rocker axis direction must contain three finite numbers.")
    scale = max(abs(component) for component in axis)
    if scale == 0:
        raise ValueError("Rocker axis direction must be nonzero.")
    # Dividing by the largest component first preserves the direction even at
    # the subnormal limit. Axis magnitude has no physical unit or significance.
    scaled = [component / scale for component in axis]
    magnitude = math.hypot(*scaled)
    return [component / magnitude for component in scaled]


def validate_damper_limits(minimum, maximum):
    for limit in (minimum, maximum):
        if limit is not None and (type(limit) not in (int, float) or not math.isfinite(limit) or limit <= 0):
            raise ValueError("Measured damper eye-to-eye limits must be positive finite lengths in mm.")
    if minimum is not None and maximum is not None and minimum > maximum:
        raise ValueError("Minimum damper eye-to-eye length exceeds maximum damper length.")
