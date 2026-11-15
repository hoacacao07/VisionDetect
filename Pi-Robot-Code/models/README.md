# Pretrained detection weights

outdoor_detector_small.pt is the existing prepared Ultralytics YOLOE small
checkpoint, configured from the yoloe-26s-seg.pt foundation. It was not trained
from scratch for this robot. The model and inference implementation are upstream.

Original repository: https://github.com/ultralytics/ultralytics
Model documentation: https://docs.ultralytics.com/models/yoloe/
Upstream license: https://github.com/ultralytics/ultralytics/blob/main/LICENSE

See ../docs/SOURCE_CREDITS.md and ../docs/CODE_SOURCES.md for the preparation
history, dependency notices, optional evaluated models and local additions.
The binary is copied unchanged into the Pi transfer; its SHA-256 is recorded
in the transfer manifest. It is not ESP32 firmware.
