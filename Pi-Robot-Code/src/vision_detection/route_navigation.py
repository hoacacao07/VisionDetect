"""Checkpoint missions and path following, independent of Webots and HTTP.

Project-authored integration; Dijkstra's algorithm uses Python's heapq. Map
coordinates are metres in a LOCAL frame, not surveyed USF GPS coordinates.
The caller supplies timestamped localization and receives a *request* for wheel
speeds. RobotController and the ESP32 remain the final safety authorities.
See docs/DELIVERY_APP.md for assumptions and the future physical interfaces.
"""

import heapq
import math
import time
from dataclasses import dataclass
from itertools import count


# Finish pivots inside a narrower angle than the one that starts them.
PIVOT_RELEASE_RATIO = 0.33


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
        lookahead = data["navigation"].get("tracking_lookahead_m", 0.75)
        if not math.isfinite(lookahead) or lookahead <= 0:
            raise ValueError("Tracking lookahead must be positive and finite")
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

    def route_from_position(self, xy, end, yaw=0.0):
        """Return the route the motion controller will follow."""
        path, points, distance, _ = self.plan_from_position(xy, end, yaw)
        return path, points, distance

    def plan_from_position(self, xy, end, yaw=0.0):
        """Join the current edge, including after cancellation midway along it.

        Compare estimated travel time to a requested destination. With end=None,
        choose the nearest checkpoint by path length, using time to break ties.
        Joining a different edge could cut across unapproved ground.
        """
        nearest_checkpoint = end is None
        if not nearest_checkpoint and (end not in self.nodes or not self.nodes[end].get("checkpoint", True)):
            raise ValueError("Unknown destination")
        nearest = None
        for edge in self.edges:
            for i, (a, b) in enumerate(zip(edge["points"], edge["points"][1:])):
                closest, _ = project_segment(xy, a, b)
                candidate = (math.dist(xy, closest), edge["id"], i, closest)
                if nearest is None or candidate[:3] < nearest[:3]:
                    nearest = candidate
        # A one-checkpoint map can accept a delivery to its only position.
        if nearest is None:
            if nearest_checkpoint:
                end = self.data["home"]
            target = self.nodes[end]["xy"]
            distance = math.dist(xy, target)
            return [end], [xy, target], distance, distance / self.data["navigation"]["cruise_speed_mps"]
        _, edge_id, index, closest = nearest
        edge = self.edges[edge_id]
        config = self.data["navigation"]
        speed = config["cruise_speed_mps"]
        pivot_threshold = math.radians(config["pivot_threshold_degrees"])
        # An estimate for older maps. Tune with observed skid-steer turns.
        pivot_rate = config.get("route_pivot_rate_rad_s", 0.35)
        if not math.isfinite(pivot_rate) or pivot_rate <= 0:
            raise ValueError("Route pivot rate must be positive")

        def travel(points, heading):
            """Return estimated driving/turning seconds and departure heading."""
            seconds = 0.0
            for a, b in zip(points, points[1:]):
                length = math.dist(a, b)
                if length <= 1e-9:
                    continue
                direction = math.atan2(b[1] - a[1], b[0] - a[0])
                turn = abs(wrap(direction - heading))
                # The follower pivots until the heading is inside its tolerance,
                # then corrects the remaining angle while it drives forward.
                seconds += length / speed
                if turn > pivot_threshold:
                    seconds += (turn - pivot_threshold * PIVOT_RELEASE_RATIO) / pivot_rate
                heading = direction
            return seconds, heading

        pending, visited = [], set()
        order = count()

        def priority(seconds, metres):
            """Rank deliveries by travel time and returns by path length. The other value breaks ties."""
            return (metres, seconds) if nearest_checkpoint else (seconds, metres)

        starts = [
            (edge["from"], edge["points"][: index + 1][::-1]),
            (edge["to"], edge["points"][index + 1 :]),
        ]
        # At a junction, start there once. Its search can take any outgoing edge.
        if math.dist(closest, edge["points"][0]) <= 1e-9:
            starts = starts[:1]
        elif math.dist(closest, edge["points"][-1]) <= 1e-9:
            starts = starts[1:]
        tolerance = config["waypoint_tolerance_m"]
        for endpoint, tail in starts:
            points = [xy]
            for point in [closest, *tail]:
                if math.dist(points[-1], point) > 1e-9:
                    points.append(point)
            # The follower skips initial waypoints it already considers reached.
            first = 1
            while first < len(points) and math.dist(xy, points[first]) <= tolerance:
                first += 1
            cost, heading = travel([xy, *points[first:]], yaw)
            length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
            heapq.heappush(
                pending, (*priority(cost, length), next(order), endpoint, heading, [endpoint], points)
            )

        # Approaching the same junction from two directions can cost different
        # amounts to leave it. Keep each incoming heading as its own state.
        while pending:
            first, second, _, node, heading, path, points = heapq.heappop(pending)
            length, cost = (first, second) if nearest_checkpoint else (second, first)
            if (node, heading) in visited:
                continue
            visited.add((node, heading))
            if node == end or (nearest_checkpoint and self.nodes[node].get("checkpoint", True)):
                return path, points, length, cost
            for neighbour, edge_id, length_m in self.adjacency[node]:
                leg = self.edges[edge_id]
                geometry = leg["points"] if leg["from"] == node else leg["points"][::-1]
                leg_cost, outgoing = travel(geometry, heading)
                if (neighbour, outgoing) not in visited:
                    heapq.heappush(pending, (
                        *priority(cost + leg_cost, length + length_m), next(order),
                        neighbour, outgoing, [*path, neighbour], [*points, *geometry[1:]],
                    ))
        raise ValueError("No connected path")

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

    CANCEL_UNDO_SECONDS = 10.0

    def __init__(self, route_map, clock=time.monotonic):
        """Use elapsed wall time for the undo window, even in slow Webots runs."""
        self.map = route_map
        self.config = route_map.data["navigation"]
        self.state, self.destination = "idle", None
        self.path, self.points, self.index = [], [], 0
        self.total_m = 0.0
        self.reason = "Choose a checkpoint to request a delivery"
        self.last_ids = {}
        self.events = []
        self.returning = False
        self.cancel_deadline = None
        self.return_origin_segment = None
        self.clock = clock
        self.aligning = False

    def _begin_route(self, destination, pose, *, returning=False):
        """Plan from the current position and heading for deliveries and returns."""
        self.path, self.points, self.total_m = self.map.route_from_position(
            (pose.x, pose.y), destination, pose.yaw
        )
        self.destination, self.index, self.state = self.path[-1], 1, "en_route"
        self.return_origin_segment = None
        self.returning = returning
        self.aligning = False
        self.reason = (
            "Heading to the nearest checkpoint" if self.returning
            else "Following the approved route"
        )

    def _record_event(self, action, now):
        """Keep the latest 40 mission changes for the website activity list using controller time."""
        self.events.append(dict(
            time_s=round(now, 2), action=action, checkpoint=self.destination, state=self.state
        ))
        self.events = self.events[-40:]

    def _lock_cancellation(self, now, wall_now):
        """Close undo at the deadline, even if the return must wait for safety."""
        if self.state != "cancel_pending" or wall_now < self.cancel_deadline:
            return
        self.cancel_deadline = None
        self.returning = True
        # Do not choose a return path from an unrelated walkway if a bad fix
        # arrives during the countdown. Keep the previous corridor until replan.
        self.return_origin_segment = self._active_segment()
        self.state, self.destination = "return_pending", None
        self.path, self.points, self.index, self.total_m = [], [], 0, 0.0
        self.reason = "Finding the nearest checkpoint"
        self._record_event("return_due", now)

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
        wall_now = self.clock()
        self._lock_cancellation(now, wall_now)
        if action == "dispatch":
            if self.state == "cancel_pending":
                raise ValueError("Wait for the cancellation countdown to finish")
            if not self.returning and self.state in ("en_route", "paused"):
                raise ValueError("Cancel the active delivery before choosing another")
            if self.localization_fault(pose, now):
                raise ValueError("A fresh, accurate position is required to dispatch")
            destination = command.get("checkpoint")
            stop = self.map.nodes.get(destination)
            if stop is None or not stop.get("checkpoint", True):
                raise ValueError("Unknown destination")
            # A valid new dispatch replaces a pending or active automatic return.
            self._begin_route(destination, pose)
        elif action == "pause":
            if self.state != "en_route":
                raise ValueError("No moving delivery to pause")
            self.state, self.reason = "paused", "Paused by the app"
        elif action == "resume":
            if self.state != "paused":
                raise ValueError("No paused delivery to resume")
            self.state = "en_route"
            self.reason = (
                "Heading to the nearest checkpoint" if self.returning
                else "Following the approved route"
            )
        elif action == "undo_cancel":
            if self.state != "cancel_pending":
                raise ValueError("The cancellation undo window has closed")
            # Preserve the original route and waypoint so progress is not lost.
            self.cancel_deadline = None
            self.state, self.reason = "en_route", "Delivery resumed"
        elif action == "cancel":
            if self.returning or self.state not in ("en_route", "paused"):
                raise ValueError("No active delivery to cancel")
            self.cancel_deadline = wall_now + self.CANCEL_UNDO_SECONDS
            self.state, self.reason = "cancel_pending", "Cancelled; waiting for undo"
        else:
            raise ValueError("Unknown action")
        result = dict(request_id=request_id, accepted=True, state=self.state)
        self.last_ids[request_id] = (dict(command), result)
        if len(self.last_ids) > 256:
            del self.last_ids[next(iter(self.last_ids))]
        self._record_event(action, now)
        return result

    def _active_segment(self):
        """Bound motion to the current leg, including the initial join."""
        if self.state == "return_pending":
            return self.return_origin_segment
        if self.state in ("en_route", "paused", "cancel_pending") and 0 < self.index < len(self.points):
            return self.points[self.index - 1], self.points[self.index]
        return None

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
        segment = self._active_segment()
        if segment:
            xy = (pose.x, pose.y)
            closest, _ = project_segment(xy, *segment)
            if math.dist(xy, closest) > self.config["maximum_cross_track_m"]:
                return "outside_active_route_segment"
        if (
            self.map.available_clearance((pose.x, pose.y))
            < pose.uncertainty_m + self.config["robot_footprint_radius_m"]
        ):
            return "insufficient_path_localization_margin"
        return None

    def intent(self, pose, now, connection_ok=True):
        """Compute differential wheel requests; never skip path bend vertices."""
        self._lock_cancellation(now, self.clock())
        hold = dict(left_mps=0.0, right_mps=0.0, turning=False, state="STOP")
        if self.state not in ("en_route", "return_pending"):
            return dict(hold, reason=self.reason)
        fault = self.localization_fault(pose, now)
        if fault or not connection_ok:
            return dict(hold, reason=fault or "app_connection_lost")
        if self.state == "return_pending":
            self._begin_route(None, pose, returning=True)
            self._record_event("return_started", now)
        here = (pose.x, pose.y)
        # Advance only near each vertex. The robot must actually reach a turn;
        # a lookahead that jumps multiple vertices can cut across the lawn.
        while (
            self.index < len(self.points)
            and math.dist(here, self.points[self.index])
            <= (
                self.config.get("arrival_tolerance_m", self.config["waypoint_tolerance_m"])
                if self.index == len(self.points) - 1
                else self.config["waypoint_tolerance_m"]
            )
        ):
            self.index += 1
        if self.index >= len(self.points):
            self.state = "returned" if self.returning else "arrived"
            self.reason = (
                "Reached a checkpoint after cancellation" if self.returning
                else "Arrived; waiting at the checkpoint"
            )
            self._record_event(self.state, now)
            return dict(hold, reason=self.reason)
        # The join or bend may have advanced the active segment this tick.
        fault = self.localization_fault(pose, now)
        if fault:
            return dict(hold, reason=fault)
        target = self.points[self.index]
        cfg = self.config
        # On a long leg, aiming at its far endpoint barely corrects sideways
        # drift. Steer toward a nearby point on this leg, never past a bend.
        closest, _ = project_segment(here, self.points[self.index - 1], target)
        ahead = math.dist(closest, target)
        lookahead = cfg.get("tracking_lookahead_m", 0.75)
        aim = target
        if ahead > lookahead:
            aim = tuple(c + (t - c) * lookahead / ahead for c, t in zip(closest, target))
        error = wrap(math.atan2(aim[1] - pose.y, aim[0] - pose.x) - pose.yaw)
        # Skid steering needs a decisive pivot for larger corrections. Finish
        # alignment before driving again to prevent rapid mode changes.
        threshold = cfg["pivot_threshold_degrees"]
        self.aligning = abs(error) > math.radians(threshold * (PIVOT_RELEASE_RATIO if self.aligning else 1))
        if self.aligning:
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
            reason=self.reason,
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
            returning=self.returning,
            return_checkpoint=self.destination if self.returning else None,
            cancel_undo_remaining_s=(
                max(0.0, self.cancel_deadline - self.clock())
                if self.cancel_deadline is not None else None
            ),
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
