"""Per-class monitoring gates and camera response distances; no scene truth."""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import json
import math
from .settings import PROJECT_DIRECTORY
from .camera_model import pixel_to_ground, focal_length_px


def load_object_navigation():
    """Read per-class monitoring/stop/slow settings and reject invalid units or ordering."""
    values = json.loads(
        (PROJECT_DIRECTORY / "config/object_navigation.json").read_text()
    )["objects"]
    for label, profile in values.items():
        for key, value in profile.items():
            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(
                    f"object_navigation.{label}.{key} must be positive and finite"
                )
        if (
            profile["slow_gap_m"] <= profile["stop_gap_m"]
            or profile["minimum_confidence"] > 1
        ):
            raise ValueError(f"Invalid object navigation settings for {label}")
    return values


def needs_detailed_tracking(box, width, height, distance, profile):
    # Cheap conservative screening; do not turn uncertain/clipped bases into
    # distant objects. This saves metric/tracking work, not detector inference.
    """Return (track_this_box, reason) using a conservative ground projection.

    box is [left, top, right, bottom] in pixels; profile distances are metres.
    Clearly distant or lateral objects may pause metric tracking. Uncertain
    geometry stays active, and the detector still examines the full image.
    """
    if distance.get("mode") != "ground" or not distance.get("camera_height_m"):
        return True, "geometry_unknown"
    if box[3] >= height * 0.96:
        return True, "geometry_unknown"
    # Move the base slightly down the image: on level ground this projects
    # nearer, so an uncertain far object is less likely to be filtered out.
    position = pixel_to_ground(
        (box[0] + box[2]) / 2, box[3] + height * 0.025, width, height, distance
    )
    if position is None:
        return True, "geometry_unknown"
    forward, left = position
    half_width = (box[2] - box[0]) * forward / (2 * focal_length_px(distance, width))
    if forward > profile["monitoring_distance_m"]:
        return False, "outside_monitoring_distance"
    if abs(left) - half_width > profile["monitoring_half_width_m"]:
        return False, "outside_monitoring_corridor"
    return True, "monitored"
