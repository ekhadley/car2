"""The recorded drives in data/ that drive.py can play in place of the camera and the car.

A drive can be played when data/DRIVE.aim.json says where the camera pointed. drive.py writes that file with each recording, and calibrate.py corrects it.
"""
import subprocess
import time
from pathlib import Path

DATA = Path(__file__).parent / "data"


def started(path):
    """The time in the file's name."""
    return time.mktime(time.strptime(path.stem.split("_", 1)[1], "%Y-%m-%d_%H-%M-%S"))


def car_log(video):
    """The car's messages from that drive: the log that was started within 10 seconds of the video, or None."""
    logs = [log for log in DATA.glob("can_????-??-??_??-??-??.log") if abs(started(log) - started(video)) < 10]
    return logs[0] if logs else None


def drives():
    videos = [aim.with_name(aim.name.replace(".aim.json", ".mkv")) for aim in sorted(DATA.glob("drive_*.aim.json"))]
    return [{"name": video.stem, "started": started(video), "car": car_log(video) is not None} for video in videos if video.exists()]


def length(video):
    return float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", video], capture_output=True, text=True, check=True).stdout)
