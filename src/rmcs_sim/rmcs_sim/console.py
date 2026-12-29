"""Loopback-only operator console. The web client never advances the physics clock."""

import errno
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

from .decision import STRATEGIES
from .engine import Match, num
from .field import GRID, ROOT, read
from .semantic_hazards import hazard_map
from .sentry_intent import INTENTS


class Console:
    def __init__(self, sim, ros=False):
        self.sim = sim
        self.ros = ros
        self.lock = threading.RLock()
        self.last = {}

    def dispatch(self, body):
        sim = self.sim
        op = body["op"]
        if body.get("episode", sim.episode) != sim.episode:
            raise ValueError("比赛已重置")
        if op == "edit":
            sim.edit(body["id"], body["fields"])
        elif op == "drive":
            self.drive(body["id"], body["vx"], body["vy"], body["yaw"], "manual")
        elif op == "sentry_intent":
            sim.set_sentry_intent(body["id"], body["intent"])
        elif op == "home_enable":
            sim.set_home_calculation(True)
        elif op == "home_disable":
            sim.set_home_calculation(False)
        elif op == "home_preview":
            sim.home.preview(body["id"])
        elif op == "strategy":
            sim.set_strategy(body["team"], body["strategy"])
        elif op == "speed":
            if body["value"] not in (1, 2, 4):
                raise ValueError("倍速无效")
            sim.speed = body["value"]
        elif op == "goal":
            sim.goal(body["id"], body["x"], body["y"])
        else:
            if op == "step":
                self.expire()
            sim.control(op, body.get("scenario"), body.get("seed"))
            if op in ("reset", "pause"):
                self.last.clear()

    def drive(self, key, vx, vy, yaw, source):
        if self.sim.command(key, vx, vy, yaw, source):
            self.last[key] = time.monotonic()

    def expire(self):
        now = time.monotonic()
        for key in tuple(self.sim.commands):
            if self.sim.robots[key]["mode"] in ("ai", "intent", "return_home"):
                continue
            if (now - self.last.get(key, 0)) * 1000 > self.sim.cfg["command_ttl_ms"]:
                self.sim.stop(key)

    def advance(self):
        self.expire()
        if self.sim.running:
            for _ in range(self.sim.speed):
                if not self.sim.running:
                    break
                self.sim.step()

    def serve(self, port):
        console = self
        meta = json.dumps(
            {
                "grid": GRID,
                "cfg": self.sim.cfg,
                "sites": self.sim.sites,
                "ros": self.ros,
                "strategies": STRATEGIES,
                "sentry_intents": INTENTS,
                "return_home_graph": read("return_home_graph.json"),
                "semantic_hazards": hazard_map().display,
            }
        ).encode()
        html = (ROOT / "index.html").read_bytes()

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def reply(self, body, status=200, mime="application/json"):
                data = (
                    body
                    if isinstance(body, bytes)
                    else json.dumps(body, ensure_ascii=False).encode()
                )
                self.send_response(status)
                self.send_header("Content-Type", mime + "; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def allowed(self):
                host = self.headers.get("Host", "")
                try:
                    address = urlsplit("http://" + host)
                    local = (
                        address.hostname in ("127.0.0.1", "localhost", "::1")
                        and address.username is None
                        and address.password is None
                        and not address.path
                        and not address.query
                        and not address.fragment
                        and (address.port is None or 0 < address.port < 65536)
                    )
                except ValueError:
                    return False
                # A local forwarded port can differ from the listening port.
                return local and self.headers.get("Origin", "http://" + host) == "http://" + host

            def do_GET(self):
                if not self.allowed():
                    return self.reply({}, 403)
                if self.path == "/":
                    return self.reply(html, mime="text/html")
                if self.path == "/meta":
                    return self.reply(meta)
                if self.path == "/return_home":
                    with console.lock:
                        return self.reply(console.sim.home.data)
                if self.path == "/state":
                    with console.lock:
                        snap = console.sim.snapshot()
                    return self.reply(snap)
                if self.path == "/favicon.ico":
                    return self.reply(b"", 204)
                self.reply({}, 404)

            def do_POST(self):
                if (
                    not self.allowed()
                    or self.path != "/action"
                    or self.headers.get_content_type() != "application/json"
                ):
                    return self.reply({}, 403)
                try:
                    length = num(int(self.headers["Content-Length"]), 1, 8192, True)
                    body = json.loads(self.rfile.read(length))
                    with console.lock:
                        console.dispatch(body)
                    self.reply({"ok": True})
                except (
                    KeyError,
                    TypeError,
                    ValueError,
                    AttributeError,
                    OverflowError,
                ) as e:
                    self.reply({"error": str(e)}, 400)

        first_port = port
        for candidate_port in range(first_port, min(first_port + 100, 65536)):
            try:
                server = ThreadingHTTPServer(("127.0.0.1", candidate_port), Handler)
                break
            except OSError as error:
                if error.errno != errno.EADDRINUSE:
                    raise
        else:
            raise OSError(errno.EADDRINUSE, "附近没有可用的仿真控制台端口")
        threading.Thread(target=server.serve_forever, daemon=True).start()
        return server


if __name__ == "__main__":
    # Optional preview without ROS 2, using exactly the same engine.
    import argparse

    args = argparse.ArgumentParser()
    args.add_argument("--port", type=int, default=8765)
    opt = args.parse_args()
    console = Console(Match())
    http = console.serve(opt.port)
    print(f"http://127.0.0.1:{http.server_address[1]}", flush=True)
    deadline = time.monotonic()
    try:
        while True:
            deadline += console.sim.dt
            with console.lock:
                console.advance()
            time.sleep(max(0.0, deadline - time.monotonic()))
    except KeyboardInterrupt:
        http.shutdown()
        http.server_close()
