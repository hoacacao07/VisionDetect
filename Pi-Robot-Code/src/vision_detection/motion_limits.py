"""Motor command ramps shared by the physical controller and its tests."""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.


def limited_speed(previous, target, dt, acceleration, deceleration):
    """Bound each forward-speed change using configured acceleration/braking."""
    step = (acceleration if target > previous else deceleration) * dt
    return (
        min(target, previous + step)
        if target > previous
        else max(target, previous - step)
    )
