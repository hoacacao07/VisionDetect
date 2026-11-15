"""Pi-side camera bounds for navigation, separate from displayed measurements.

Far ground projections are lower-bound clearance estimates, not claimed exact
tracking distances. Brief track predictions may retain conservative recent
geometry; they cannot manufacture a new distance or motion observation.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.
import math
from .camera_model import pixel_to_ground


def navigation_position(detection, width, height, settings, speed, metric_position):
    """Return ((forward_m, left_m), is_conservative_bound), or (None, False).

    Measured ground geometry is preferred. Brief lost-track predictions and
    far-range lower bounds remain explicitly marked; they never become fresh
    measurements or use simulator object coordinates.
    """
    predicted = detection.get("observation_status") == "prediction_only"
    item = detection
    if predicted:
        age = detection.get("observation_age_s", 1)
        box = detection.get("last_observed_bbox_xyxy")
        if box is None or not 0 <= age <= 0.35:
            return None, False
        item = dict(
            detection,
            bbox_xyxy=box,
            distance_note=detection.get("last_observed_distance_note", ""),
        )
    position, _ = metric_position(item, width, height, settings, False)
    bound = False
    if (
        position is None
        and item.get("distance_note") == "outside configured estimate range"
    ):
        # Retain range rejection for display/tracking. A visible base beyond
        # that range need not become a nearby unknown obstacle. Perturb the base
        # downward to get a nearer, conservative navigation-only ground bound.
        box = item["bbox_xyxy"]
        if settings.get("mode") == "ground" and box[3] < height * 0.96:
            position = pixel_to_ground(
                (box[0] + box[2]) / 2, box[3] + height * 0.025, width, height, settings
            )
            original = pixel_to_ground(
                (box[0] + box[2]) / 2, box[3], width, height, settings
            )
            if not original or math.hypot(*original) <= settings.get(
                "maximum_distance_m", 8
            ):
                # A rejected estimate must not silently supply a near clearance.
                position = None
            bound = position is not None
    if position is not None and predicted:
        forward, left = position
        position = (max(0, forward - (2 + abs(speed)) * age), left)
        bound = True
    return position, bound
