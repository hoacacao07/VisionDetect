"""Cheap class-independent image-motion screening before detailed tracking.

Pixels are not metres/second. This stage only prioritizes observations; actual
navigation uses ground geometry and measured relative trajectories. Rotation
clears history because camera motion would otherwise resemble object motion.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import math
import json
from .settings import PROJECT_DIRECTORY
from .perception_fusion import intersection_over_union


class MotionWatch:
    """Prioritize rapid box movement across classes; this does not decide to brake."""

    def __init__(self):
        """Load editable image-motion thresholds and begin with no matching history."""
        self.config = json.loads(
            (PROJECT_DIRECTORY / "config/object_navigation.json").read_text()
        )["motion_watch"]
        for key, value in self.config.items():
            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"motion_watch.{key} must be positive and finite")
        self.previous = []

    def update(self, detections, now, width, height, rotating=False):
        """Match current boxes to recent boxes and flag sustained rapid image movement.

        Mutates detections in place. now is monotonic capture time in seconds; width
        and height are pixels. A flag can enable detailed tracking, but pixel speed
        is not metric speed and cannot by itself authorize a navigation decision.
        """
        if rotating:
            self.previous = []
            return
        c = self.config
        # Ignore old or duplicate timestamps; capture time, not browser refresh,
        # determines velocity. Never carry a match across a long recognition gap.
        previous = [
            p for p in self.previous if 0 < now - p["time"] <= c["maximum_gap_s"]
        ]
        used = set()
        current = []
        diagonal = math.hypot(width, height)
        for detection in detections:
            box = detection["bbox_xyxy"]
            centre = ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
            # Greedy, one-to-one image association across all class labels.
            # This is a cheap attention check, not an identity guarantee in crowds.
            choices = []
            for index, old in enumerate(previous):
                if index in used:
                    continue
                b = old["box"]
                old_centre = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)
                shift = math.dist(centre, old_centre) / diagonal
                overlap = intersection_over_union(box, b)
                if overlap > 0.05 or shift < 0.10:
                    choices.append((shift - overlap * 0.1, index, old, old_centre))
            count = 0
            last_alert = -math.inf
            if choices:
                _, index, old, old_centre = min(choices, key=lambda item: item[0])
                used.add(index)
                dt = now - old["time"]
                b = old["box"]
                # Normalize displacement by image diagonal for different resolutions.
                # Positive height growth can indicate approach, but also box jitter.
                angular = math.dist(centre, old_centre) / diagonal / dt
                growth = ((box[3] - box[1]) - (b[3] - b[1])) / max(8, b[3] - b[1]) / dt
                rapid = (
                    angular >= c["image_speed_fraction_s"]
                    or growth >= c["growth_fraction_s"]
                )
                count = old["count"] + 1 if rapid else 0
                last_alert = (
                    now if count >= c["confirmation_frames"] else old["last_alert"]
                )
            # Confirm more than one change, then retain attention briefly.
            # The metric tracker and path policy, not this flag, decide danger.
            active = now - last_alert <= c["hold_s"]
            detection["rapid_image_motion"] = active
            if active and not detection.get("tracking_active", True):
                detection["tracking_active"] = True
                detection["navigation_relevance"] = "rapid_motion_monitoring"
            current.append(
                dict(box=list(box), time=now, count=count, last_alert=last_alert)
            )
        self.previous = current
