"""Create a separate measured map from a field worksheet. Never enable driving."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from vision_detection.route_navigation import RouteMap


def points(graph):
    """Include intermediate corners. A straight line through a bend is unsafe."""
    for node in graph["nodes"]:
        yield node["id"], node["pixel"]
    for edge in graph["edges"]:
        for i, xy in enumerate(edge.get("via_pixels", []), 1):
            yield f"{edge['from']}->{edge['to']}:{i}", xy


def build(graph, rows, anchor, width):
    """Use metres along the map axes, measured relative to the home mark."""
    if not math.isfinite(width) or width <= 0:
        raise ValueError("Measure the narrowest usable path width in metres")
    expected = dict(points(graph))
    ox, oy = graph["origin_pixel"]
    scale = graph["metres_per_pixel"]
    seen = set()
    for row in rows:
        key = row["point"]
        if key in seen or key not in expected:
            raise ValueError(f"Duplicate or unknown point {key}")
        seen.add(key)
        x, y = float(row["x_m"]), float(row["y_m"])
        if not all(math.isfinite(v) for v in (x, y)):
            raise ValueError(f"Invalid coordinates at {key}")
        if key == graph["home"] and (x or y):
            raise ValueError("Use home as the zero point")
        expected[key][:] = [ox+x/scale, oy-y/scale]
    if seen != set(expected):
        raise ValueError("Missing points: " + ", ".join(sorted(expected.keys()-seen)))
    graph["gps_anchor"] = None
    if anchor:
        lat, lon = anchor
        if not (-85 <= lat <= 85 and -180 <= lon <= 180):
            raise ValueError("Invalid origin")
        graph["gps_anchor"] = dict(latitude=lat, longitude=lon)
    graph["path_width_m"] = width
    for edge in graph["edges"]:
        edge.pop("width_m", None)
    graph["calibration"] = "Field import. Verify each segment and turning clearance independently."
    graph.pop("route_revision", None)
    graph.pop("display_rotation_degrees", None)
    route = RouteMap(graph)
    if width / 2 <= graph["navigation"]["robot_footprint_radius_m"]:
        raise ValueError("Insufficient minimum clearance")
    return route


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("worksheet", type=Path)
    parser.add_argument("--map", type=Path, default=ROOT/"config/expo_delivery_map.json")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--width", type=float, help="Narrowest verified usable width in metres")
    parser.add_argument("--anchor", type=float, nargs=2, metavar=("LAT", "LON"))
    args = parser.parse_args()
    graph = json.loads(args.map.read_text(encoding="utf-8-sig"))
    if args.output is None:
        with args.worksheet.open("x", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["point", "x_m", "y_m"])
            for name, _ in points(graph):
                writer.writerow([name, "", ""])
        print("Blank worksheet created. See docs/FIELD_SETUP.md.")
        return
    if args.width is None:
        parser.error("Supply --width in metres")
    with args.worksheet.open(encoding="utf-8-sig", newline="") as f:
        route = build(graph, csv.DictReader(f), args.anchor, args.width)
    with args.output.open("x", encoding="utf-8") as f:
        json.dump(route.data, f, indent=2, allow_nan=False)
    print("Review the imported paths before use. No verification flags changed.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError, TypeError) as exc:
        sys.exit(f"Survey import stopped: {exc}")
