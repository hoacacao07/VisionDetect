"""Local delivery-app API used on both the Pi and the laptop test harness.

Project-authored code using Python's standard HTTP server. Bind to loopback;
reach a real Pi through an authenticated SSH/VPN tunnel, never a public port.
The mailbox validates/queues commands; only the control thread changes a mission.
It has no simulated-device, world, editor or fault-injection dependencies.
"""

import copy
import hashlib
import json
import math
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler
from urllib.parse import parse_qs, urlsplit
from .server import LocalDetectionServer


class MissionMailbox:
    """Bounded idempotent command delivery and a detached dashboard snapshot."""

    def __init__(
        self, route_map, port=8891, ttl_s=3.0, camera_port=8879
    ):
        """Create bounded queues and a fresh token, without opening a network port."""
        if not isinstance(port, int) or not 1 <= port <= 65535:
            raise ValueError("App port must be from 1 to 65535")
        if not math.isfinite(ttl_s) or ttl_s <= 0:
            raise ValueError("Command expiry must be positive")
        self.map, self.port, self.ttl_s = route_map, port, ttl_s
        self.camera_port = camera_port
        # The app may have opened with a cached draft before the Pi was online.
        # Identify geometry changes without including the revision in its own hash.
        geometry = {k:v for k,v in route_map.data.items() if k != "route_revision"}
        route_map.data["route_revision"] = hashlib.sha256(
            json.dumps(geometry, sort_keys=True).encode()
        ).hexdigest()[:16]
        # A delivery budget starts once per accepted order. Waiting at a stop,
        # retries, heartbeats and the cancel undo window never restart it.
        self.dispatched_at = None
        self.lock = threading.RLock()
        self.token = secrets.token_urlsafe(24)
        self.now, self.last_heartbeat = 0.0, -math.inf
        self.pending, self.receipts = [], {}
        self.status = dict(ready=False, message="Loading camera, model and firmware")
        self.published_at = time.monotonic()

    def remaining_ttl(self, value):
        """Reject network-delayed commands, including time before HTTP arrival.

        Browser clocks are aligned by the session response. Monotonic receipt
        time then owns queue expiry. Internal software fixtures may omit the
        wire timestamp; the HTTP boundary requires it for every real command.
        """
        sent = value.get("sent_at_unix_ms")
        if sent is None:
            return self.ttl_s
        if not isinstance(sent, (int, float)) or not math.isfinite(sent):
            raise ValueError("Invalid command timestamp")
        age = time.time() - sent / 1000
        if age < -0.5:
            raise ValueError("App clock differs from this session; reload the app")
        if age > self.ttl_s:
            raise ValueError("Command expired before reaching the robot")
        return self.ttl_s - max(0, age)

    def enqueue(self, value):
        """Receiving a queued receipt never claims the robot has moved."""
        if not isinstance(value, dict):
            raise ValueError("Expected a JSON object")
        with self.lock:
            if value.get("action") == "heartbeat":
                self.remaining_ttl(value)
                self.last_heartbeat = self.now
                return dict(accepted=True)
            request_id = value.get("request_id")
            if not isinstance(request_id, str) or not 1 <= len(request_id) <= 100:
                raise ValueError("request_id is required")
            if value.get("schema_version") != 1 or value.get("action") not in {
                "dispatch",
                "pause",
                "resume",
                "cancel",
                "undo_cancel",
            }:
                raise ValueError("Invalid command version or action")
            allowed = {
                "schema_version",
                "request_id",
                "action",
                "checkpoint",
                "sent_at_unix_ms",
            }
            if set(value) - allowed:
                raise ValueError("Unexpected command fields")
            if value["action"] == "dispatch" and not isinstance(
                value.get("checkpoint"), str
            ):
                raise ValueError("checkpoint must be a string")
            if request_id in self.receipts:
                old = self.receipts[request_id]
                if old["command"] != value:
                    raise ValueError("request_id conflict")
                return dict(old, duplicate=True)
            if value["action"] in ("dispatch", "resume", "undo_cancel"):
                nav = self.status.get("navigation") or {}
                if nav.get("motors_enabled") is not True:
                    raise ValueError("Motor-disabled run. Orders are unavailable.")
                if "session_time_limit" in nav.get("safety_overrides", []):
                    raise ValueError("Delivery time limit reached. Inspect and restart the controller.")
                if not self.status.get("ready") or time.monotonic() - self.published_at > 3:
                    raise ValueError("Controller status unavailable or stale")
            if len(self.pending) >= 32:
                raise ValueError("Command queue is full")
            command = dict(value, expires_at_s=self.now + self.remaining_ttl(value))
            self.pending.append(command)
            receipt = dict(
                command=copy.deepcopy(value), request_id=request_id, status="queued"
            )
            self.receipts[request_id] = receipt
            if len(self.receipts) > 256:
                for key, record in list(self.receipts.items()):
                    if record["status"] != "queued":
                        del self.receipts[key]
                        break
            return dict(receipt)

    def tick(self, now, mission, pose):
        """Run on the navigation thread, never on a browser request thread."""
        with self.lock:
            self.now = now
            connected = now - self.last_heartbeat <= self.map.data["navigation"]["app_heartbeat_timeout_s"]
            for command in self.pending:
                try:
                    if not connected and command["action"] not in ("pause", "cancel"):
                        raise ValueError("App connection lost. Request a fresh delivery.")
                    result = mission.command(command, pose, now)
                    if command["action"] == "dispatch" and not result.get("duplicate"):
                        self.dispatched_at = now
                    self.receipts[command["request_id"]].update(
                        status="accepted", result=result
                    )
                except ValueError as error:
                    self.receipts[command["request_id"]].update(
                        status="rejected", error=str(error)
                    )
            self.pending.clear()
            return connected

    def publish(self, status):
        """Dashboard readers cannot mutate an in-progress controller decision."""
        with self.lock:
            self.status = copy.deepcopy(status)
            self.published_at = time.monotonic()

    def snapshot(self):
        """Include wall age so a paused/stalled controller cannot look live."""
        with self.lock:
            return dict(
                copy.deepcopy(self.status),
                map_id=self.map.data.get("map_id"),
                route_revision=self.map.data.get("route_revision"),
                receipts=copy.deepcopy(list(self.receipts.values())[-40:]),
                control_snapshot_age_s=round(time.monotonic() - self.published_at, 3),
                controller_time_s=round(self.now, 2),
                server_time_ms=round(time.time() * 1000),
            )

    def preview_route(self, checkpoint):
        """Run the dispatch planner on published telemetry without queueing motion."""
        with self.lock:
            status = self.status
            pose = (status.get("mission") or {}).get("pose")
            if (not status.get("ready") or not status.get("connection_ok")
                    or status.get("localization_fault") or not pose
                    or time.monotonic() - self.published_at > 3):
                raise ValueError("Waiting for a reliable robot position")
        _, points, distance, seconds = self.map.plan_from_position(
            (pose["x_m"], pose["y_m"]), checkpoint, pose["yaw_rad"]
        )
        return dict(
            checkpoint=checkpoint,
            route_pixels=[self.map.to_pixel(point) for point in points],
            distance_m=distance,
            estimated_seconds=seconds,
        )


def start_mission_server(service):
    """JSON-only robot API. The separate laptop website is its client."""
    authority = f"127.0.0.1:{service.port}"

    class Handler(BaseHTTPRequestHandler):
        """Never serve arbitrary file paths, CORS access or simulator controls."""

        def log_message(self, *_):
            """Avoid cluttering the control console with image/status polling."""

        def reply(self, status, payload, content_type="application/json"):
            """Strict JSON and no caching for every live state response."""
            body = (
                json.dumps(payload, allow_nan=False).encode()
                if content_type == "application/json"
                else payload
            )
            self.send_response(status)
            for key, value in [
                ("Content-Type", content_type),
                ("Cache-Control", "no-store"),
                ("X-Content-Type-Options", "nosniff"),
                (
                    "Content-Security-Policy",
                    f"default-src 'self'; img-src 'self' http://127.0.0.1:{service.camera_port} data:; style-src 'self'; script-src 'self'; frame-ancestors 'none'",
                ),
                ("Content-Length", str(len(body))),
            ]:
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            """Serve robot data/session metadata; never HTML/CSS/JavaScript."""
            if self.headers.get("Host") != authority:
                return self.reply(403, dict(error="Use the printed loopback address"))
            url = urlsplit(self.path)
            path = url.path
            if path == "/api/state":
                return self.reply(200, service.snapshot())
            if path == "/api/map":
                return self.reply(200, service.map.data)
            if path == "/api/route-preview":
                checkpoint = parse_qs(url.query).get("checkpoint", [""])[0]
                try:
                    return self.reply(200, service.preview_route(checkpoint))
                except ValueError as error:
                    return self.reply(409, dict(error=str(error)))
            if path == "/api/session":
                return self.reply(
                    200,
                    dict(
                        token=service.token,
                        server_time_ms=round(time.time() * 1000),
                        camera_port=service.camera_port,
                    ),
                )
            return self.reply(
                404,
                dict(
                    error="Robot API only; run the separate Website-Code project for the interface"
                ),
            )

        def do_POST(self):
            """Token and exact loopback origin required for control requests."""
            if (
                self.headers.get("Host") != authority
                or self.path != "/api/commands"
                or self.headers.get("Origin") not in (None, f"http://{authority}")
                or not secrets.compare_digest(
                    self.headers.get("X-Delivery-Token", ""), service.token
                )
            ):
                return self.reply(403, dict(error="Local session required"))
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("Invalid request size")
                value = json.loads(self.rfile.read(length))
                if (
                    isinstance(value, dict)
                    and value.get("action")
                    in {"dispatch", "pause", "resume", "cancel", "undo_cancel", "heartbeat"}
                    and "sent_at_unix_ms" not in value
                ):
                    raise ValueError(
                        "sent_at_unix_ms is required; reload the app session"
                    )
                return self.reply(202, service.enqueue(value))
            except (ValueError, TypeError) as error:
                return self.reply(400, dict(error=str(error)))

    server = LocalDetectionServer(("127.0.0.1", service.port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server
