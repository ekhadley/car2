"""Web viewer for drive videos with the lane detections drawn on top: python video/viewer.py, then open the printed link.
/label is the page for labeling the frames in data/labels/ by hand. Each saved label adds a line to labels.jsonl; for a
frame labeled twice, the last line counts.

A drive is data/DRIVE.mp4 (the browser copy), any number of data/DRIVE.RUN.json files from lanes.py, and
data/DRIVE.marks.json, which holds the moments marked in the viewer.
"""
import gzip
import json
import re
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

DATA = Path(__file__).parent.parent / "data"
PAGES = {"/": Path(__file__).parent / "viewer.html", "/label": Path(__file__).parent / "label.html"}
LABELS = DATA / "labels" / "labels.jsonl"
PORT = 7440
CHUNK = 1 << 20


def labels():
    return {label["id"]: label for label in map(json.loads, LABELS.read_text().splitlines())} if LABELS.exists() else {}


def drives():
    return [{"name": v.stem, "runs": sorted((p.name[len(v.stem) + 1:-5] for p in DATA.glob(f"{v.stem}.*.json") if not p.name.endswith(".marks.json")), key=lambda run: (not run.endswith("-clean"), run))} for v in sorted(DATA.glob("*.mp4"), reverse=True)]


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def reply(self, body, kind):
        body = gzip.compress(body, 3)
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Encoding", "gzip")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_video(self, path):
        size = path.stat().st_size
        start, end = re.fullmatch(r"bytes=(\d+)-(\d*)", self.headers.get("Range", "bytes=0-")).groups()
        start, end = int(start), int(end) if end else size - 1
        self.send_response(206)
        self.send_header("Content-Type", "video/mp4")
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.send_header("Content-Length", str(end - start + 1))
        self.end_headers()
        left = end - start + 1
        with open(path, "rb") as f:
            f.seek(start)
            while left:
                chunk = f.read(min(CHUNK, left))
                try:
                    self.wfile.write(chunk)
                except (BrokenPipeError, ConnectionResetError):  # the browser drops the request on every seek
                    self.close_connection = True
                    return
                left -= len(chunk)

    def file(self):
        """The file that a /data/NAME or /data/labels/NAME request names. Only plain names, so nothing outside data/ is reachable."""
        name = self.path.removeprefix("/data/")
        assert re.fullmatch(r"(labels/)?[\w-]+(\.[\w-]+)+", name), name
        return DATA / name

    def do_GET(self):
        if self.path in PAGES:
            self.reply(PAGES[self.path].read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/labels":
            self.reply(json.dumps(labels()).encode(), "application/json")
        elif self.path.endswith(".jpg"):
            self.reply(self.file().read_bytes(), "image/jpeg")
        elif self.path == "/drives":
            self.reply(json.dumps(drives()).encode(), "application/json")
        elif self.path.endswith(".mp4"):
            self.send_video(self.file())
        elif self.path.endswith(".marks.json") and not self.file().exists():
            self.reply(b"[]", "application/json")
        elif self.path.endswith(".json"):
            self.reply(self.file().read_bytes(), "application/json")
        else:
            self.send_error(404)

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        if self.path == "/labels":
            with open(LABELS, "a") as f:
                f.write(json.dumps(body) + "\n")
        else:
            path = self.file()
            assert path.name.endswith(".marks.json"), path
            path.write_text(json.dumps(body, indent=1))
        self.reply(b"{}", "application/json")


if __name__ == "__main__":
    # On this machine and on the tailnet, but not on the local network.
    tailnet = subprocess.run(["tailscale", "ip", "-4"], capture_output=True, text=True, check=True).stdout.strip()
    threading.Thread(target=ThreadingHTTPServer((tailnet, PORT), Handler).serve_forever).start()
    print(f"viewer on http://localhost:{PORT} and http://tav:{PORT}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
