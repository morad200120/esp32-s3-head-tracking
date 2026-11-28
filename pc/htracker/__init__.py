"""htracker - PC side of the head tracker (OV9281 rebuild, see docs/rebuild.md).

camera (capture thread) -> detection (YuNet) -> tracking (Kalman + Hungarian)
-> target (ID lock) -> filtering -> servo_controller (serial thread, esp32_protocol).
"""
