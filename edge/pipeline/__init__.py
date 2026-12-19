"""Vision, calibration, and arm-control pipeline for HackFlows Panthera-HT workcell."""

__all__ = [
    "Calibration",
    "DEFAULT_CALIB_PATH",
    "grab_frame",
    "load_frame",
    "detect_scene",
    "draw_debug",
]


def __getattr__(name: str):
    if name in ("Calibration", "DEFAULT_CALIB_PATH"):
        from . import calibrate

        return getattr(calibrate, name)
    if name in ("grab_frame", "load_frame"):
        from . import camera

        return getattr(camera, name)
    if name in ("detect_scene", "draw_debug"):
        from . import vision

        return getattr(vision, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
