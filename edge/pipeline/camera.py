"""PineaCAM frame capture and OpenCV image loading helpers.

Wraps the existing read-only driver `edge/pineacam/grab.sh`.
"""

from __future__ import annotations

import argparse
import os
import subprocess
from pathlib import Path

DEFAULT_CAM_IP = "10.30.246.196"
DEFAULT_WIDTH = 1280
DEFAULT_HEIGHT = 720

_REPO_ROOT = Path(__file__).resolve().parents[2]
GRAB_SCRIPT = _REPO_ROOT / "edge" / "pineacam" / "grab.sh"


def grab_frame(
    out_path: str | os.PathLike[str],
    cam_ip: str = DEFAULT_CAM_IP,
    width: int = DEFAULT_WIDTH,
    height: int = DEFAULT_HEIGHT,
    timeout: float = 60.0,
) -> str:
    """Capture a single still frame from PineaCAM via `edge/pineacam/grab.sh`.

    Args:
        out_path: Local path where the captured JPEG will be saved.
        cam_ip: IP address of the PineaCAM device.
        width: Capture width in pixels.
        height: Capture height in pixels.
        timeout: Subprocess timeout in seconds.

    Returns:
        The string path to the saved image file.
    """
    if not GRAB_SCRIPT.exists():
        raise FileNotFoundError(f"PineaCAM grab script not found: {GRAB_SCRIPT}")

    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)

    cmd = [
        "sh",
        str(GRAB_SCRIPT),
        str(cam_ip),
        str(out),
        str(int(width)),
        str(int(height)),
    ]
    res = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )
    if res.returncode != 0:
        raise RuntimeError(
            f"grab.sh failed (rc={res.returncode}): {res.stderr.strip() or res.stdout.strip()}"
        )
    if not out.exists() or out.stat().st_size == 0:
        raise RuntimeError(f"grab.sh succeeded but output file is missing or empty: {out}")
    return str(out)


def load_frame(path: str | os.PathLike[str]):
    """Load an image from disk as an OpenCV BGR ndarray."""
    import cv2

    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"Image file not found: {p}")
    img = cv2.imread(str(p), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError(f"Failed to decode image with OpenCV: {p}")
    return img


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Grab a frame from PineaCAM.")
    ap.add_argument("--out", default="snap.jpg", help="Output JPEG path")
    ap.add_argument("--cam-ip", default=DEFAULT_CAM_IP, help="PineaCAM IP address")
    ap.add_argument("--width", type=int, default=DEFAULT_WIDTH, help="Frame width")
    ap.add_argument("--height", type=int, default=DEFAULT_HEIGHT, help="Frame height")
    args = ap.parse_args(argv)

    saved = grab_frame(args.out, cam_ip=args.cam_ip, width=args.width, height=args.height)
    print(f"Saved frame: {saved}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
