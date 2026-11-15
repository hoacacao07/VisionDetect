"""Checkpoint missions and path following, independent of Webots and HTTP.

Project-authored integration; Dijkstra's algorithm uses Python's heapq. Map
coordinates are metres in a LOCAL frame, not surveyed USF GPS coordinates.
The caller supplies timestamped localization and receives a *request* for wheel
speeds. RobotController and the ESP32 remain the final safety authorities.
See docs/DELIVERY_APP.md for assumptions and the future physical interfaces.
"""

import heapq
import math
from dataclasses import dataclass


def wrap(angle):
    """Signed shortest angular error, in radians."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def project_segment(point, start, end):
    """Return the closest point and fraction on a bounded line segment."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    fraction = (
        max(
            0.0,
            min(
                1.0, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length2
            ),
        )
        if length2
        else 0
    )
    return (start[0] + fraction * dx, start[1] + fraction * dy), fraction


class RouteMap:
    """Validate an editable undirected path graph; never route across grass."""

    def __init__(self, data):
        """Read the editable map and reject invalid/disconnected path geometry."""
        self.data = data
        scale = data["metres_per_pixel"]
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError("Map scale must be positive")
        self.scale = scale
        self.origin = data["origin_pixel"]
        for node in data["nodes"]:
            if (
                not isinstance(node.get("id"), str)
                or len(node.get("pixel", [])) != 2
                or not all(
                    isinstance(v, (int, float)) and math.isfinite(v)
                    for v in node["pixel"]
                )
            ):
                raise ValueError("Map nodes require IDs and finite image coordinates")
        self.nodes = {
            node["id"]: dict(node, xy=self.to_metres(node["pixel"]))
            for node in data["nodes"]
        }
        if len(self.nodes) != len(data["nodes"]):
            raise ValueError("Duplicate map node")
        self.edges, self.adjacency = [], {key: [] for key in self.nodes}
        pairs = set()
        for index, item in enumerate(data["edges"]):
            a, b = item["from"], item["to"]
            if a == b or a not in self.nodes or b not in self.nodes:
                raise ValueError("Invalid path endpoints")
            points = [
                self.nodes[a]["xy"],
                *[self.to_metres(p) for p in item.get("via_pixels", [])],
                self.nodes[b]["xy"],
            ]
            pair = frozenset((a, b))
            if pair in pairs or any(
                math.dist(p, q) < 1e-6 for p, q in zip(points, points[1:])
            ):
                raise ValueError("Duplicate path or zero-length path segment")
            pairs.add(pair)
            length = sum(math.dist(p, q) for p, q in zip(points, points[1:]))
            width = item.get("width_m", data["path_width_m"])
            if (
                not math.isfinite(length)
                or length <= 0
                or not math.isfinite(width)
                or width <= 0
            ):
                raise ValueError("Invalid path dimensions")
            edge = dict(item, id=index, points=points, length_m=length, width_m=width)
            self.edges.append(edge)
            self.adjacency[a].append((b, index, length))
            self.adjacency[b].append((a, index, length))
        if data["home"] not in self.nodes:
            raise ValueError("Unknown home checkpoint")
        for key in self.nodes:
            self.shortest(data["home"], key)  # Reject disconnected draft maps.

    def to_metres(self, pixel):
        """Image right is east; image up is north. Height is not encoded."""
        return (
            (pixel[0] - self.origin[0]) * self.scale,
            (self.origin[1] - pixel[1]) * self.scale,
        )

    def to_pixel(self, xy):
        """Inverse conversion used by the app marker, not by localization."""
        return [
            xy[0] / self.scale + self.origin[0],
            self.origin[1] - xy[1] / self.scale,
        ]

    def shortest(self, start, end):
        """Shortest connected path by physical length, with ordered vertices."""
        if start not in self.nodes or end not in self.nodes:
            raise ValueError("Unknown checkpoint")
        pending, best = [(0.0, start, [start])], {}
        while pending:
            cost, node, path = heapq.heappop(pending)
            if node in best:
                continue
            best[node] = cost
            if node == end:
                points = [self.nodes[start]["xy"]]
                for a, b in zip(path, path[1:]):
                    edge = next(e for e in self.edges if {e["from"], e["to"]} == {a, b})
                    segment = (
                        edge["points"] if edge["from"] == a else edge["points"][::-1]
                    )
                    points.extend(segment[1:])
                return path, points, cost
            for neighbour, _, length in self.adjacency[node]:
                if neighbour not in best:
                    heapq.heappush(
                        pending, (cost + length, neighbour, path + [neighbour])
                    )
        raise ValueError("No connected path")

    def route_from_position(self, xy, end):
        """Join the current edge, including after cancellation midway along it.

        Evaluate both directions along that same edge. Starting at a nearby
        checkpoint instead would cut corners through unapproved ground.
        """
        if end not in self.nodes or not self.nodes[end].get("checkpoint", True):
            raise ValueError("Unknown destination")
        nearest = None
        for edge in self.edges:
            for i, (a, b) in enumerate(zip(edge["points"], edge["points"][1:])):
                closest, fraction = project_segment(xy, a, b)
                candidate = (math.dist(xy, closest), edge["id"], i, closest)
                if nearest is None or candidate[:3] < nearest[:3]:
                    nearest = candidate
        distance, edge_id, index, closest = nearest
        edge = self.edges[edge_id]
        alternatives = []
        for endpoint, prefix in (
            (edge["from"], [closest] + edge["points"][: index + 1][::-1]),
            (edge["to"], [closest] + edge["points"][index + 1 :]),
        ):
            path, rest, cost = self.shortest(endpoint, end)
            points = [xy] + prefix + rest[1:]
            filtered = [points[0]]
            for point in points[1:]:
                if math.dist(point, filtered[-1]) > 0.01:
                    filtered.append(point)
            length = sum(math.dist(a, b) for a, b in zip(filtered, filtered[1:]))
            alternatives.append((length, path, filtered))
        length, path, points = min(alternatives, key=lambda value: value[0])
        return path, points, length

    def path_distance(self, xy):
        """Distance to the nearest approved centreline, in metres."""
        return min(
            math.dist(xy, project_segment(xy, a, b)[0])
            for edge in self.edges
            for a, b in zip(edge["points"], edge["points"][1:])
        )

    def available_clearance(self, xy):
        """Best local path half-width minus centreline distance, in metres."""
        return max(
            edge["width_m"] / 2 - math.dist(xy, project_segment(xy, a, b)[0])
            for edge in self.edges
            for a, b in zip(edge["points"], edge["points"][1:])
        )


@dataclass
class Pose:
    """Localization result, retaining uncertainty and source time explicitly."""

    x: float
    y: float
    yaw: float
    fix_time: float
    uncertainty_m: float


class RouteMission:
    """One delivery at a time; no vending or unsummoned roaming."""

    def __init__(self, route_map):
        """Begin idle; copying a map never creates a delivery request."""
        self.map = route_map
        self.config = route_map.data["navigation"]
        self.state, self.destination = "idle", None
        self.path, self.points, self.index = [], [], 0
        self.total_m = 0.0
        self.reason = "Choose a checkpoint to request a delivery"
        self.last_ids = {}
        self.events = []

    def command(self, command, pose, now):
        """Versioned, idempotent commands; TTL prevents delayed old dispatches."""
        request_id = command.get("request_id")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 100:
            raise ValueError("A request_id of 1 to 100 characters is required")
        if request_id in self.last_ids:
            previous, result = self.last_ids[request_id]
            if command != previous:
                raise ValueError("request_id was already used for another command")
            return dict(result, duplicate=True)
        if command.get("schema_version") != 1:
            raise ValueError("Unsupported command version")
        expires = command.get("expires_at_s")
        if (
            not isinstance(expires, (int, float))
            or not math.isfinite(expires)
            or now > expires
        ):
            raise ValueError("Command expired")
        action = command.get("action")
        if action == "dispatch":
            if self.state in ("en_route", "paused"):
                raise ValueError("Cancel the active delivery before choosing another")
            if pose is None or self.localization_fault(pose, now):
                raise ValueError("A fresh, accurate position is required to dispatch")
            destination = command.get("checkpoint")
            path, points, length = self.map.route_from_position(
                (pose.x, pose.y), destination
            )
            self.path, self.points, self.total_m = path, points, length
            self.destination, self.index, self.state = destination, 1, "en_route"
            self.reason = "Following the approved route"
        elif action == "pause":
            if self.state != "en_route":
                raise ValueError("No moving delivery to pause")
            self.state, self.reason = "paused", "Paused by the app"
        elif action == "resume":
            if self.state != "paused":
                raise ValueError("No paused delivery to resume")
            self.state, self.reason = "en_route", "Following the approved route"
        elif action == "cancel":
            if self.state not in ("en_route", "paused"):
                raise ValueError("No active delivery to cancel")
            self.state, self.reason = "cancelled", "Delivery cancelled; waiting safely"
        else:
            raise ValueError("Unknown action")
        result = dict(request_id=request_id, accepted=True, state=self.state)
        self.last_ids[request_id] = (dict(command), result)
        if len(self.last_ids) > 256:
            del self.last_ids[next(iter(self.last_ids))]
        self.events.append(
            dict(
                time_s=round(now, 2),
                action=action,
                checkpoint=self.destination,
                state=self.state,
            )
        )
        self.events = self.events[-40:]
        return result

    def localization_fault(self, pose, now):
        """Position uncertainty must fit the path; GPS alone may not meet this."""
        if pose is None or not all(
            math.isfinite(v)
            for v in (pose.x, pose.y, pose.yaw, pose.fix_time, pose.uncertainty_m)
        ):
            return "localization_unavailable"
        if (
            now - pose.fix_time > self.config["maximum_fix_age_s"]
            or pose.fix_time > now + 0.05
        ):
            return "gnss_fix_stale"
        if (
            pose.uncertainty_m < 0
            or pose.uncertainty_m > self.config["maximum_uncertainty_m"]
        ):
            return "gnss_uncertainty_too_large"
        if (
            self.map.path_distance((pose.x, pose.y))
            > self.config["maximum_cross_track_m"]
        ):
            return "outside_approved_path"
        if (
            self.map.available_clearance((pose.x, pose.y))
            < pose.uncertainty_m + self.config["robot_footprint_radius_m"]
        ):
            return "insufficient_path_localization_margin"
        return None

    def intent(self, pose, now, connection_ok=True):
        """Compute differential wheel requests; never skip path bend vertices."""
        hold = dict(
            left_mps=0.0, right_mps=0.0, turning=False, state="STOP", reason=self.reason
        )
        if self.state != "en_route":
            return hold
        fault = self.localization_fault(pose, now)
        if fault or not connection_ok:
            return dict(hold, reason=fault or "app_connection_lost")
        here = (pose.x, pose.y)
        # Advance only near each vertex. The robot must actually reach a turn;
        # a lookahead that jumps multiple vertices can cut across the lawn.
        while (
            self.index < len(self.points)
            and math.dist(here, self.points[self.index])
            <= self.config["waypoint_tolerance_m"]
        ):
            self.index += 1
        if self.index >= len(self.points):
            self.state, self.reason = "arrived", "Arrived; waiting at the checkpoint"
            self.events.append(
                dict(
                    time_s=round(now, 2),
                    action="arrived",
                    checkpoint=self.destination,
                    state=self.state,
                )
            )
            return dict(hold, reason=self.reason)
        target = self.points[self.index]
        error = wrap(math.atan2(target[1] - pose.y, target[0] - pose.x) - pose.yaw)
        cfg = self.config
        if abs(error) > math.radians(cfg["pivot_threshold_degrees"]):
            turn = math.copysign(cfg["pivot_side_speed_mps"], error)
            return dict(
                left_mps=-turn,
                right_mps=turn,
                turning=True,
                state="TURN",
                reason="Aligning with the next path segment",
            )
        distance = math.dist(here, target)
        speed = min(cfg["cruise_speed_mps"], max(0.035, distance * 0.4))
        # Slow arcs near a bend; side speeds stay nonnegative while translating.
        correction = max(-speed * 0.8, min(speed * 0.8, error * cfg["heading_gain"]))
        return dict(
            left_mps=speed - correction,
            right_mps=speed + correction,
            turning=False,
            state="MOVE",
            reason="Following the approved route",
        )

    def snapshot(self, pose):
        """Stable app contract, with remaining distance along the planned path."""
        remaining = 0.0
        if pose and self.index < len(self.points):
            remaining = math.dist((pose.x, pose.y), self.points[self.index])
            remaining += sum(
                math.dist(a, b)
                for a, b in zip(
                    self.points[self.index :], self.points[self.index + 1 :]
                )
            )
        return dict(
            state=self.state,
            destination=self.destination,
            reason=self.reason,
            route_nodes=self.path,
            route_pixels=[self.map.to_pixel(p) for p in self.points],
            remaining_m=round(remaining, 2),
            total_m=round(self.total_m, 2),
            waypoint_index=self.index,
            events=self.events[-40:],
            pose=(
                dict(
                    x_m=pose.x,
                    y_m=pose.y,
                    yaw_rad=pose.yaw,
                    pixel=self.map.to_pixel((pose.x, pose.y)),
                    fix_time_s=pose.fix_time,
                    uncertainty_m=pose.uncertainty_m,
                )
                if pose
                else None
            ),
        )
