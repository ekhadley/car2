"""Live view of the recording in progress, on Gale: http://localhost:7441

Only one program can read the camera at a time, so this takes the newest complete picture from the end of the newest ~/lanecam/drive_*.mkv.
ffmpeg writes about 5 MB at a time, so the view updates about twice a second and runs up to about a second behind.
The page says NOT RECORDING when the file has stopped growing.
"""
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PAGE = b"""<!doctype html><title>lane camera</title>
<style>
body { margin: 0; background: #000; overflow: hidden; }
img { width: 100vw; height: 100vh; object-fit: contain; }
#off { position: fixed; inset: 0; display: grid; place-items: center; font: bold 8vw sans-serif; color: #fff; background: #a00; }
</style>
<img id="view"><div id="off">NOT RECORDING</div>
<script>
const view = document.getElementById("view"), off = document.getElementById("off")
view.onload = () => { off.style.display = "none"; setTimeout(next, 200) }
view.onerror = () => { off.style.display = "grid"; setTimeout(next, 1000) }
function next() { view.src = "/frame.jpg?" + Date.now() }
next()
</script>"""


def newest_frame():
    drive = max(Path.home().glob("lanecam/drive_*.mkv"), key=lambda p: p.stat().st_mtime)
    if time.time() - drive.stat().st_mtime > 3:
        return None
    with open(drive, "rb") as f:
        f.seek(max(0, drive.stat().st_size - 3_000_000))
        tail = f.read()
    end = tail.rindex(b"\xff\xd9")
    start = tail.rindex(b"\xff\xd8\xff", 0, end)
    return tail[start:end + 2]


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        is_frame = self.path.startswith("/frame.jpg")
        body = newest_frame() if is_frame else PAGE
        self.send_response(200 if body else 503)
        self.send_header("Content-Type", "image/jpeg" if is_frame else "text/html")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body or b"")

    def log_message(self, *args):
        pass


print("live view on http://localhost:7441", flush=True)
ThreadingHTTPServer(("127.0.0.1", 7441), Handler).serve_forever()
