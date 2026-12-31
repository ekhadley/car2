"""Try the camera with different settings and count the pictures that it loses: python scratch/camera_settings.py [--seconds 20] [--only NAMES] [--camera /dev/videoN]

Run it on Gale, with the car parked and drive.py stopped (tools/gale.py stop), because only one program can use the camera. Point it at what the camera sees on the road: it loses pictures when there is little detail in view.
For each setting it prints the pictures per second, how many arrived empty, the gaps of over 60 ms, the size of the pictures, and how bright and how long exposed they were. The camera has at most 30 pictures per second, at every size.
The first setting is the one that drive.py uses, and it comes again at the end, in case the view or the light changed meanwhile. The last picture of each goes to data/camera_NAME.jpg.
"""
import argparse
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

DATA = Path(__file__).parent.parent / "data"
SETTINGS = [   # name, size, pictures per second, sharpness. 128 is the camera's default
    ("now", "1280x720", 30, 128),
    ("sharper", "1280x720", 30, 255),
    ("sharper 210", "1280x720", 30, 210),
    ("sharper 170", "1280x720", 30, 170),
    ("full HD", "1920x1080", 30, 128),
    ("1024", "1024x576", 30, 128),
    ("1600", "1600x896", 30, 128),
    ("softer", "1280x720", 30, 0),
    ("20 per second", "1280x720", 20, 128),
    ("now again", "1280x720", 30, 128),
]


def find_camera():
    cameras = list(Path("/dev/v4l/by-id").glob("*1080P_Pro_Stream*index0"))
    assert cameras, "camera not found: check the USB cable"
    return cameras[0]


def control(camera, *what):
    return subprocess.run(["v4l2-ctl", "-d", camera, *what], capture_output=True, text=True, check=True).stdout


def watch(camera, size, rate, seconds):
    """Returns when each picture arrived, its size, and the last whole picture."""
    ffmpeg = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "v4l2", "-input_format", "mjpeg", "-framerate", str(rate), "-video_size", size, "-i", str(camera), "-c", "copy", "-f", "mpjpeg", "-"], stdout=subprocess.PIPE)
    found, last, end = [], None, time.monotonic() + seconds
    while time.monotonic() < end and (line := ffmpeg.stdout.readline()):
        if line.lower().startswith(b"content-length:"):
            length = int(line.split(b":")[1])
            while ffmpeg.stdout.readline().strip():
                pass
            jpeg = ffmpeg.stdout.read(length)
            found.append((time.monotonic(), length))
            last = jpeg or last
    ffmpeg.kill()   # asked to end politely, it would wait forever for somebody to read its last pictures
    ffmpeg.wait()
    assert last, "no pictures came. Is drive.py still running?"
    return np.array(found, float), last


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--camera", type=Path)
    ap.add_argument("--only", help="names from SETTINGS, with commas between")
    args = ap.parse_args()
    camera = args.camera or find_camera()
    for name, size, rate, sharpness in [s for s in SETTINGS if not args.only or s[0] in args.only.split(",")]:
        control(camera, "-c", f"sharpness={sharpness}")
        found, jpeg = watch(camera, size, rate, args.seconds)
        found = found[found[:, 0] > found[0, 0] + 2]   # it settles first
        t, kb = found[found[:, 1] > 0].T
        kb = kb / 1000
        picture = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        (DATA / f"camera_{name.replace(' ', '_')}.jpg").write_bytes(jpeg)
        exposure = control(camera, "-C", "exposure_time_absolute").split()[1]
        print(f"{name:14s} {picture.shape[1]}x{picture.shape[0]} {len(t) / (t[-1] - t[0]):5.1f} per second, empty {(found[:, 1] == 0).sum():3d}, gaps {(np.diff(t) > 0.06).sum():3d}, longest {np.diff(t).max() * 1000:4.0f} ms, KB {np.percentile(kb, 5):4.0f} to {np.percentile(kb, 95):4.0f}, MB/s {kb.sum() / 1000 / (t[-1] - t[0]):4.1f}, brightness {picture.mean():4.0f}, exposure {exposure}", flush=True)
    control(camera, "-c", "sharpness=128")
