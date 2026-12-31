"""The web server of the dashboard, for drive.py and plug.py. Only this computer and the tailnet get an answer, and not the local network, because the page can move the steering wheel. It works without Tailscale and without a network."""
import ipaddress
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

TAILNET = ipaddress.ip_network("100.64.0.0/10")


def allowed(address):
    address = ipaddress.ip_address(address)
    return address.is_loopback or address in TAILNET


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def reply(self, body, kind, code=200, **headers):
        self.send_response(code)
        for key, value in {"Content-Type": kind, "Cache-Control": "no-store", "Content-Length": str(len(body)), **headers}.items():
            self.send_header(key.replace("_", "-"), value)
        self.end_headers()
        self.wfile.write(body)


class Server(ThreadingHTTPServer):
    allow_reuse_address = True

    def verify_request(self, request, client_address):
        return allowed(client_address[0])


def serve(handler, port):
    threading.Thread(target=Server(("", port), handler).serve_forever, daemon=True).start()
    print(f"dashboard on http://localhost:{port}, and on this port of the computer's name in the tailnet", flush=True)
