"""Perception and limited robot control, organized by responsibility.

runtime.py coordinates camera-only CV; robot_runtime.py connects calibrated
perception/navigation to the physical ESP32. GPS route following remains future
work. File responsibilities, source credits and limits are in docs/.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.
