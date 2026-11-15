"""DISPLAY: annotate a copy of the camera frame without changing detection."""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import cv2

CAMERA_WINDOW_TITLE = "Vision Detection - webcam - Q to quit"
# OpenCV colors are BGR, not RGB.
MOBILITY_COLORS = {
    "potentially_dynamic": (60, 165, 255),  # Orange: could move.
    "usually_static": (255, 185, 70),  # Blue: usually stationary.
}
UNKNOWN_CATEGORY_COLOR = (185, 185, 185)
OBJECT_AREA_TINT_OPACITY = 0.12


def annotate_frame(
    frame,
    detections,
    processing_ms,
    motion_settings,
    controls_hint="Q to quit",
    render_width=None,
    boxes_only=False,
):
    """Render existing observations only; never calculate movement decisions.

    NAV-DISPLAY: future path/zone overlays belong here, while the underlying
    navigation geometry/policy must remain outside this presentation module.
    """
    if render_width is not None and render_width > frame.shape[1]:
        # Enlarge the image BEFORE drawing labels. This adds no scene detail,
        # but text/lines are rendered at full preview resolution, not enlarged
        # from a low-resolution annotated JPEG. Detection data stays untouched.
        ratio = render_width / frame.shape[1]
        frame = cv2.resize(
            frame,
            (render_width, round(frame.shape[0] * ratio)),
            interpolation=cv2.INTER_LINEAR,
        )
        detections = [
            dict(item, bbox_xyxy=[v * ratio for v in item["bbox_xyxy"]])
            for item in detections
        ]
    preview = frame.copy()
    # Typography scales with the native frame, rather than enlarging a small
    # annotated JPEG in the browser. Detector coordinates remain unchanged.
    display_scale = max(1.0, frame.shape[1] / 640)

    def px(value):
        """Scale a layout size for this preview without changing detector coordinates."""
        return round(value * display_scale)

    def text(image, label, origin, font, scale, color, thickness):
        """Draw legible text using the same preview scale as boxes and padding."""
        cv2.putText(
            image,
            label,
            origin,
            font,
            scale * display_scale,
            color,
            max(1, px(thickness)),
            cv2.LINE_AA,
        )

    # Tint each detected object's rectangle before drawing any labels, so
    # overlapping rectangles do not paint over text. This is a bounding area,
    # not a pixel-accurate object silhouette or a measured safety buffer.
    area_overlay = frame.copy()
    for detection in detections:
        left, top, right, bottom = map(int, detection["bbox_xyxy"])
        color = MOBILITY_COLORS.get(
            detection.get("motion_group"), UNKNOWN_CATEGORY_COLOR
        )
        cv2.rectangle(area_overlay, (left, top), (right, bottom), color, -1)
    preview = cv2.addWeighted(
        area_overlay, OBJECT_AREA_TINT_OPACITY, preview, 1 - OBJECT_AREA_TINT_OPACITY, 0
    )
    if boxes_only:
        preview = frame.copy()
    for detection in detections:
        left, top, right, bottom = map(int, detection["bbox_xyxy"])
        distance_m = detection["distance_m"]
        # Color describes the catalog category, never label confidence, danger,
        # distance availability, or proof that this individual is moving.
        color = MOBILITY_COLORS.get(
            detection.get("motion_group"), UNKNOWN_CATEGORY_COLOR
        )
        cv2.rectangle(preview, (left, top), (right, bottom), color, px(2), cv2.LINE_AA)
        if boxes_only:
            continue
        distance_label = (
            f"~{distance_m:.1f}m EST" if distance_m is not None else "range unknown"
        )
        label = f"{detection['label']} {detection['confidence']:.0%} | {distance_label}"
        if detection.get("observation_status") == "prediction_only":
            label = f"{detection['label']} | PREDICTED - no fresh detection"
        motion = detection.get("motion", {})
        label = f"#{motion.get('track_id','?')} " + label
        title_x = max(px(4), min(left, preview.shape[1] - px(340)))
        title_y = max(px(72), top - px(10))
        (title_width, title_height), baseline = cv2.getTextSize(
            label, cv2.FONT_HERSHEY_SIMPLEX, 0.43 * display_scale, px(1)
        )
        title_x = max(px(4), min(left, preview.shape[1] - title_width - px(8)))
        cv2.rectangle(
            preview,
            (title_x - px(3), title_y - title_height - px(4)),
            (min(preview.shape[1], title_x + title_width + px(4)), title_y + baseline),
            (24, 29, 29),
            -1,
        )
        text(
            preview,
            label,
            (title_x, title_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.43,
            (250, 250, 250),
            1,
        )
        if detection.get("observation_status") == "prediction_only":
            speed_text = "Brief recognition gap | speed/range unknown"
        elif motion.get("object_speed_mps") is not None:
            speed_text = f"~{motion['object_speed_mps']:.2f}m/s EST"
        elif motion.get("image_speed_px_s") is not None:
            speed_text = f"{motion['image_speed_px_s']:.0f}px/s | metric speed unknown"
        else:
            speed_text = "Collecting motion history..."
        arrival = motion.get("front_zone_entry_s")
        if arrival is not None:
            arrival_text = (
                "FRONT ZONE: already inside"
                if arrival == 0
                else f"FRONT ZONE: ~{arrival:.1f}s to reach"
            )
        elif motion.get("prediction_status") == "no_front_zone_entry_within_horizon":
            arrival_text = f"FRONT ZONE: no predicted entry in next {motion_settings['front_zone']['prediction_horizon_s']:g}s"
        elif motion.get("status") == "approximately_stationary":
            arrival_text = "FRONT ZONE: not approaching (stationary estimate)"
        elif motion.get("status") == "collecting_history":
            arrival_text = "FRONT ZONE: learning motion..."
        else:
            arrival_text = "FRONT ZONE: time unknown (need usable scale/motion)"
        # Put both lines under the box unless there is no room; then use its
        # inside bottom edge. A dark backing makes labels legible outdoors.
        text_x = max(px(4), min(left, preview.shape[1] - px(340)))
        text_y = (
            bottom + px(21)
            if bottom + px(54) < preview.shape[0] - px(28)
            else max(px(76), bottom - px(38))
        )
        for index, line in enumerate((speed_text, arrival_text)):
            baseline = text_y + index * px(23)
            (text_width, text_height), _ = cv2.getTextSize(
                line, cv2.FONT_HERSHEY_SIMPLEX, 0.36 * display_scale, px(1)
            )
            line_x = max(px(4), min(text_x, preview.shape[1] - text_width - px(8)))
            cv2.rectangle(
                preview,
                (line_x - px(3), baseline - text_height - px(4)),
                (min(preview.shape[1], line_x + text_width + px(4)), baseline + px(4)),
                (24, 29, 29),
                -1,
            )
            text(
                preview,
                line,
                (line_x, baseline),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.36,
                color,
                1,
            )
    if boxes_only:
        return preview
    cv2.rectangle(preview, (0, 0), (preview.shape[1], px(55)), (28, 25, 22), -1)
    text(
        preview,
        f"VISION DETECTION | {processing_ms:.0f}ms | {controls_hint}",
        (px(10), px(21)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.38,
        (235, 240, 245),
        1,
    )
    # A text legend keeps the meaning explicit even without relying on color.
    text(
        preview,
        "ORANGE: could move",
        (px(10), px(46)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.32,
        MOBILITY_COLORS["potentially_dynamic"],
        1,
    )
    text(
        preview,
        "BLUE: usually stationary",
        (px(220), px(46)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.32,
        MOBILITY_COLORS["usually_static"],
        1,
    )
    zone = motion_settings["front_zone"]
    footer = f"Arrival = example zone {zone['near_m']:g}-{zone['far_m']:g}m ahead, {zone['width_m']:g}m wide | rough estimates"
    cv2.rectangle(
        preview,
        (0, preview.shape[0] - px(25)),
        (preview.shape[1], preview.shape[0]),
        (24, 29, 29),
        -1,
    )
    text(
        preview,
        footer,
        (px(8), preview.shape[0] - px(8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.30,
        (225, 230, 235),
        1,
    )
    return preview


def show_preview(preview):
    """Return False when the user presses Q/Escape or closes the native window."""
    cv2.imshow(CAMERA_WINDOW_TITLE, preview)
    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
        return False
    return cv2.getWindowProperty(CAMERA_WINDOW_TITLE, cv2.WND_PROP_VISIBLE) >= 1
