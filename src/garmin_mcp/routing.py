"""
Route planning on real roads and trails through a Valhalla routing server.

Two tools turn coordinates into a GPX file that upload_course accepts as is:

- plan_route routes through waypoints (Valhalla /route), optionally as an
  out-and-back, optionally trimmed to a target distance.
- snap_shape snaps a rough drawn shape, such as a star or a tree for GPS art,
  onto the street and path network (Valhalla map_snap matching), and
  reports the stretches where the drawing could not follow a road or path.

Distances come from the route geometry, not from a GPS recording.

Configuration:
    VALHALLA_URL       Base URL of the Valhalla server, e.g.
                       http://valhalla.valhalla.svc.cluster.local:8002.
                       Without it the tools return an error.
    GARMIN_ROUTES_DIR  Where the GPX files are written. Defaults to
                       ./routes. The newest 50 files are kept.
"""

import datetime
import json
import math
import os
import re
from typing import Any, Dict, List, Optional, Sequence, Tuple
from xml.sax.saxutils import escape

import requests

# The garmin_client is unused (routing never calls Garmin) but every module
# takes one, so the server can configure them all the same way.
garmin_client = None

_COSTINGS = ("pedestrian", "bicycle")
_EARTH_RADIUS_M = 6371000.0
_M_PER_MI = 1609.344
_M_PER_FT = 0.3048
_KEEP_FILES = 50
_TIMEOUT_S = 60
# Points along the drawn shape are spaced about this far apart before map
# matching. map_snap expects GPS-like density; a star drawn with 10 corners
# a kilometre apart would otherwise match badly.
_DENSIFY_M = 15.0
# Climbs and drops smaller than this are treated as elevation-data noise.
_ELEVATION_NOISE_M = 2.0

Point = Tuple[float, float]  # (lat, lon)


def configure(client):
    """Configure the module with the Garmin client instance"""
    global garmin_client
    garmin_client = client


# --- geometry -------------------------------------------------------------

def _haversine_m(a: Point, b: Point) -> float:
    lat1, lon1 = math.radians(a[0]), math.radians(a[1])
    lat2, lon2 = math.radians(b[0]), math.radians(b[1])
    dlat, dlon = lat2 - lat1, lon2 - lon1
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * _EARTH_RADIUS_M * math.asin(math.sqrt(h))


def _path_length_m(points: Sequence[Point]) -> float:
    return sum(_haversine_m(points[i - 1], points[i]) for i in range(1, len(points)))


def _decode_polyline6(encoded: str) -> List[Point]:
    """Decode a Valhalla polyline6 string into (lat, lon) pairs."""
    points: List[Point] = []
    index = lat = lon = 0
    while index < len(encoded):
        for axis in (0, 1):
            shift = result = 0
            while True:
                byte = ord(encoded[index]) - 63
                index += 1
                result |= (byte & 0x1F) << shift
                shift += 5
                if byte < 0x20:
                    break
            delta = ~(result >> 1) if result & 1 else result >> 1
            if axis == 0:
                lat += delta
            else:
                lon += delta
        points.append((lat / 1e6, lon / 1e6))
    return points


def _densify(points: Sequence[Point], step_m: float = _DENSIFY_M) -> List[Point]:
    """Insert points so that no two neighbours are more than step_m apart."""
    out: List[Point] = [points[0]]
    for a, b in zip(points, points[1:]):
        n = max(1, math.ceil(_haversine_m(a, b) / step_m))
        for i in range(1, n + 1):
            t = i / n
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return out


def _trim_to_length(points: Sequence[Point], length_m: float) -> List[Point]:
    """Cut a path at length_m along it, interpolating the last point."""
    out: List[Point] = [points[0]]
    done = 0.0
    for a, b in zip(points, points[1:]):
        seg = _haversine_m(a, b)
        if done + seg >= length_m:
            t = (length_m - done) / seg if seg else 0.0
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
            return out
        out.append(b)
        done += seg
    return out


def _remove_spurs(points: Sequence[Point], max_spur_m: float = 400.0, tol_m: float = 3.0) -> List[Point]:
    """Drop short out-and-back spurs and small loops from a snapped path.

    Map matching a drawn line sometimes ducks into a dead end or around a
    block and comes straight back. Wherever the path returns to within tol_m
    of a point it passed less than max_spur_m earlier, the detour is cut.
    A closed shape's own loop is far longer than max_spur_m, so it stays.
    """
    out = list(points)
    i = 0
    while i < len(out):
        run = 0.0
        cut = None
        for j in range(i + 1, len(out)):
            run += _haversine_m(out[j - 1], out[j])
            if run > max_spur_m:
                break
            if run > 2 * tol_m and _haversine_m(out[i], out[j]) < tol_m:
                cut = j
        if cut is not None:
            del out[i + 1:cut + 1]
        else:
            i += 1
    return out


def _distance_to_path_m(p: Point, path: Sequence[Point]) -> float:
    """Shortest distance from p to a polyline, on a local flat projection.

    Good to well under a metre over the few kilometres a running route spans.
    """
    kx = math.cos(math.radians(p[0])) * _EARTH_RADIUS_M * math.pi / 180
    ky = _EARTH_RADIUS_M * math.pi / 180
    best = float("inf")
    for a, b in zip(path, path[1:]):
        ax, ay = (a[1] - p[1]) * kx, (a[0] - p[0]) * ky
        bx, by = (b[1] - p[1]) * kx, (b[0] - p[0]) * ky
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 == 0 else max(0.0, min(1.0, -(ax * dx + ay * dy) / seg2))
        cx, cy = ax + t * dx, ay + t * dy
        best = min(best, math.hypot(cx, cy))
    return best


def _elevation_change(heights: Sequence[Optional[float]]) -> Tuple[float, float]:
    """Total climb and descent, ignoring wiggles smaller than the noise band."""
    values = [h for h in heights if h is not None]
    if len(values) < 2:
        return 0.0, 0.0
    gain = loss = 0.0
    anchor = values[0]
    for h in values[1:]:
        if h - anchor >= _ELEVATION_NOISE_M:
            gain += h - anchor
            anchor = h
        elif anchor - h >= _ELEVATION_NOISE_M:
            loss += anchor - h
            anchor = h
    return gain, loss


# --- input ----------------------------------------------------------------

def _parse_points(raw: Any, what: str) -> List[Point]:
    """Accept [[lat, lon], ...] or [{"lat": .., "lon": ..}, ...]."""
    if isinstance(raw, str):
        raw = json.loads(raw)
    if not isinstance(raw, list):
        raise ValueError(f"{what} must be a list of points")
    points: List[Point] = []
    for item in raw:
        if isinstance(item, dict):
            lat = item.get("lat", item.get("latitude"))
            lon = item.get("lon", item.get("lng", item.get("longitude")))
        elif isinstance(item, (list, tuple)) and len(item) >= 2:
            lat, lon = item[0], item[1]
        else:
            raise ValueError(f"each {what} point must be [lat, lon] or {{lat, lon}}, got {item!r}")
        lat, lon = float(lat), float(lon)
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError(f"{what} point out of range (lat, lon): {lat}, {lon}")
        points.append((lat, lon))
    return points


def _check_costing(costing: str) -> str:
    costing = (costing or "pedestrian").lower()
    if costing not in _COSTINGS:
        raise ValueError(f"costing must be one of {', '.join(_COSTINGS)}, got {costing!r}")
    return costing


# --- Valhalla -------------------------------------------------------------

def _valhalla_url() -> str:
    url = os.getenv("VALHALLA_URL", "").strip().rstrip("/")
    if not url:
        raise RuntimeError("routing is not configured: set VALHALLA_URL to the Valhalla server")
    return url


def _valhalla(endpoint: str, body: Dict[str, Any]) -> Dict[str, Any]:
    resp = requests.post(f"{_valhalla_url()}/{endpoint}", json=body, timeout=_TIMEOUT_S)
    try:
        data = resp.json()
    except ValueError:
        resp.raise_for_status()
        raise RuntimeError(f"Valhalla /{endpoint} returned non-JSON")
    if resp.status_code >= 400 or "error" in data:
        msg = data.get("error") or resp.reason
        code = data.get("error_code")
        raise RuntimeError(f"Valhalla /{endpoint} failed: {msg}" + (f" (code {code})" if code else ""))
    return data


def _route(points: Sequence[Point], costing: str) -> List[Point]:
    """Route through points in order and return the full shape."""
    data = _valhalla(
        "route",
        {
            "locations": [{"lat": lat, "lon": lon} for lat, lon in points],
            "costing": costing,
            "directions_type": "none",
        },
    )
    shape: List[Point] = []
    for leg in data["trip"]["legs"]:
        leg_points = _decode_polyline6(leg["shape"])
        shape.extend(leg_points[1:] if shape else leg_points)
    return shape


def _snap_pieces(points: Sequence[Point], costing: str) -> List[List[Point]]:
    """Map-match points to the network and return the matched pieces in order.

    Uses /trace_attributes with shape_match=map_snap. /trace_route runs the
    same match, but returns each piece after a break as an "alternate" and
    Valhalla's default config returns at most three, so a drawing with more
    breaks loses most of its outline. /trace_attributes returns every matched
    edge; a new piece starts wherever one edge does not join the next.
    """
    data = _valhalla(
        "trace_attributes",
        {
            "shape": [{"lat": lat, "lon": lon} for lat, lon in points],
            "costing": costing,
            "shape_match": "map_snap",
            # A drawing is not a GPS trace: let it sit up to 100 m
            # (Valhalla's maximum) from the road it means.
            "trace_options": {"search_radius": 100, "gps_accuracy": 25},
            "filters": {
                "attributes": ["edge.begin_shape_index", "edge.end_shape_index", "shape"],
                "action": "include",
            },
        },
    )
    shape = _decode_polyline6(data.get("shape", ""))
    edges = data.get("edges") or []
    pieces: List[List[Point]] = []
    for edge in edges:
        seg = shape[edge["begin_shape_index"]:edge["end_shape_index"] + 1]
        if not seg:
            continue
        if pieces and _haversine_m(pieces[-1][-1], seg[0]) <= 5:
            pieces[-1].extend(seg[1:])
        else:
            pieces.append(list(seg))
    return pieces


def _heights(points: Sequence[Point]) -> Optional[List[Optional[float]]]:
    """Elevation in metres for each point, or None if Valhalla has none."""
    try:
        data = _valhalla(
            "height",
            {"shape": [{"lat": lat, "lon": lon} for lat, lon in points]},
        )
    except Exception:
        return None
    heights = data.get("height")
    if not isinstance(heights, list) or len(heights) != len(points):
        return None
    # Valhalla reports -32768 where it has no elevation tile.
    return [None if h is None or h <= -32768 else float(h) for h in heights]


# --- output ---------------------------------------------------------------

def _routes_dir() -> str:
    path = os.path.abspath(os.path.expanduser(os.getenv("GARMIN_ROUTES_DIR", "./routes")))
    os.makedirs(path, exist_ok=True)
    return path


def _write_gpx(name: str, points: Sequence[Point], heights: Optional[Sequence[Optional[float]]]) -> str:
    directory = _routes_dir()
    slug = re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")[:60] or "route"
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    path = os.path.join(directory, f"{slug}-{stamp}.gpx")

    lines = [
        "<?xml version='1.0' encoding='UTF-8'?>",
        "<gpx version='1.1' creator='GarminConnectMCP routing' xmlns='http://www.topografix.com/GPX/1/1'>",
        f"  <metadata><name>{escape(name)}</name></metadata>",
        "  <trk>",
        f"    <name>{escape(name)}</name>",
        "    <trkseg>",
    ]
    for i, (lat, lon) in enumerate(points):
        h = heights[i] if heights else None
        ele = f"<ele>{h:.1f}</ele>" if h is not None else ""
        lines.append(f"      <trkpt lat='{lat:.6f}' lon='{lon:.6f}'>{ele}</trkpt>")
    lines += ["    </trkseg>", "  </trk>", "</gpx>"]
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    # Keep the directory from growing without bound.
    files = sorted(
        (os.path.join(directory, n) for n in os.listdir(directory) if n.endswith(".gpx")),
        key=os.path.getmtime,
    )
    for old in files[:-_KEEP_FILES]:
        try:
            os.remove(old)
        except OSError:
            pass
    return path


def _summary(
    name: str,
    points: List[Point],
    heights: Optional[List[Optional[float]]],
    extra: Dict[str, Any],
) -> Dict[str, Any]:
    distance_m = _path_length_m(points)
    gain, loss = _elevation_change(heights) if heights else (None, None)
    gpx_path = _write_gpx(name, points, heights)
    result: Dict[str, Any] = {
        "name": name,
        "distance_mi": round(distance_m / _M_PER_MI, 2),
        "distance_km": round(distance_m / 1000, 2),
        "elevation_gain_ft": round(gain / _M_PER_FT) if gain is not None else None,
        "elevation_gain_m": round(gain, 1) if gain is not None else None,
        "elevation_loss_ft": round(loss / _M_PER_FT) if loss is not None else None,
        "elevation_loss_m": round(loss, 1) if loss is not None else None,
    }
    result.update(extra)
    result.update(
        {
            "distance_note": "Measured along the route geometry, not from GPS. A watch recording will differ.",
            "gpx_path": gpx_path,
            "upload_with": {"tool": "upload_course", "gpx_path": gpx_path, "course_name": name},
            "point_count": len(points),
            "points": [[round(lat, 6), round(lon, 6)] for lat, lon in points],
        }
    )
    if heights is None:
        result["elevation_note"] = "No elevation data from Valhalla for this area."
    return result


# --- tools ----------------------------------------------------------------

def register_tools(app):
    """Register route planning tools"""

    @app.tool()
    async def plan_route(
        waypoints: List[List[float]],
        costing: str = "pedestrian",
        out_and_back: bool = False,
        target_distance_mi: Optional[float] = None,
        name: Optional[str] = None,
    ) -> str:
        """Plan a run or ride on real roads and trails and save it as GPX for upload_course.

        Routes through the waypoints in order on the street, path and trail
        network. Returns distance (mi and km), elevation gain and loss, the
        route points, and gpx_path; pass gpx_path straight to upload_course.
        Distances are from the route geometry, not from a watch.

        Args:
            waypoints: Points to route through, in order, as [[lat, lon], ...].
                At least two: a start and one more.
            costing: "pedestrian" (running, walking, hiking; uses footways,
                paths and trails) or "bicycle". Defaults to pedestrian.
            out_and_back: Run the route out, then retrace it back to the start.
            target_distance_mi: With out_and_back, turn around at half this
                distance so the whole run is this long. The last waypoint only
                sets the direction and must be at least that far along roads.
            name: Course name. Defaults to a description of the route.
        """
        try:
            costing = _check_costing(costing)
            points = _parse_points(waypoints, "waypoints")
            if len(points) < 2:
                return "Error: plan_route needs at least two waypoints."
            if target_distance_mi is not None and not out_and_back:
                return "Error: target_distance_mi only works with out_and_back=true."
            if target_distance_mi is not None and target_distance_mi <= 0:
                return "Error: target_distance_mi must be positive."

            shape = _route(points, costing)
            extra: Dict[str, Any] = {"costing": costing, "out_and_back": out_and_back}
            if target_distance_mi is not None:
                half_m = target_distance_mi * _M_PER_MI / 2
                available_m = _path_length_m(shape)
                if available_m < half_m:
                    return (
                        f"Error: the route to the last waypoint is only "
                        f"{available_m / _M_PER_MI:.2f} mi, less than the "
                        f"{half_m / _M_PER_MI:.2f} mi needed before turning "
                        "around. Pick a farther last waypoint."
                    )
                shape = _trim_to_length(shape, half_m)
                extra["turnaround"] = [round(shape[-1][0], 6), round(shape[-1][1], 6)]

            heights = _heights(shape)
            if out_and_back:
                shape = shape + shape[-2::-1]
                if heights is not None:
                    heights = heights + heights[-2::-1]

            if not name:
                miles = _path_length_m(shape) / _M_PER_MI
                name = f"{miles:.1f} mi {'out-and-back' if out_and_back else 'route'}"
            return json.dumps(_summary(name, shape, heights, extra), indent=2)
        except Exception as e:
            return f"Error planning route: {str(e)}"

    @app.tool()
    async def snap_shape(
        shape_points: List[List[float]],
        costing: str = "pedestrian",
        name: Optional[str] = None,
        max_deviation_m: float = 40.0,
    ) -> str:
        """Snap a rough drawn shape (GPS art: star, tree, heart) onto real streets and paths.

        Map-matches the outline to the road and path network (Valhalla
        map_snap), removes short dead-end spurs, and saves the result as GPX
        for upload_course. Returns the snapped points, distance,
        elevation, gpx_path, and off_network_stretches: the parts of the drawing
        that no road or path follows closely, so the snapped course departs
        from the shape there. Draw the outline at the size you want; the
        snapped distance is roughly the drawn length plus detours.

        Args:
            shape_points: Corners of the outline in order, as [[lat, lon], ...].
                Repeat the first point at the end to close the shape.
            costing: "pedestrian" (default) or "bicycle".
            name: Course name. Defaults to "GPS art".
            max_deviation_m: How far the snapped course may sit from the drawn
                line before that stretch is flagged. Default 40 m.
        """
        try:
            costing = _check_costing(costing)
            drawn = _parse_points(shape_points, "shape_points")
            if len(drawn) < 2:
                return "Error: snap_shape needs at least two shape points."
            dense = _densify(drawn)
            if len(dense) > 15000:
                return "Error: the shape is too large to snap; draw it smaller."

            # Join matched pieces that do not meet with a routed connector,
            # so the course stays on roads, and report each join.
            snapped: List[Point] = []
            gaps: List[Dict[str, Any]] = []
            for piece in _snap_pieces(dense, costing):
                if snapped and _haversine_m(snapped[-1], piece[0]) > 5:
                    bridge = _route([snapped[-1], piece[0]], costing)
                    gaps.append(
                        {
                            "from": [round(snapped[-1][0], 6), round(snapped[-1][1], 6)],
                            "to": [round(piece[0][0], 6), round(piece[0][1], 6)],
                            "routed_connector_m": round(_path_length_m(bridge)),
                        }
                    )
                    snapped.extend(bridge[1:])
                    piece = piece[1:]
                snapped.extend(piece[1:] if snapped else piece)
            if len(snapped) < 2:
                return "Error: no part of the shape is near a road or path."
            snapped = _remove_spurs(snapped)

            # Walk the drawn line and flag runs of points that sit farther
            # than max_deviation_m from the snapped course.
            stretches: List[Dict[str, Any]] = []
            current: Optional[Dict[str, Any]] = None
            on_shape_m = 0.0
            drawn_m = _path_length_m(dense)
            for i, p in enumerate(dense):
                d = _distance_to_path_m(p, snapped)
                step = _haversine_m(dense[i - 1], p) if i else 0.0
                if d > max_deviation_m:
                    if current is None:
                        current = {"start": p, "end": p, "length_m": 0.0, "max_deviation_m": d}
                    else:
                        current["end"] = p
                        current["length_m"] += step
                        current["max_deviation_m"] = max(current["max_deviation_m"], d)
                else:
                    on_shape_m += step
                    if current is not None:
                        stretches.append(current)
                        current = None
            if current is not None:
                stretches.append(current)
            # A stretch shorter than two drawn steps is a corner the course
            # rounds, not a part of the shape it misses.
            stretches = [
                {
                    "start": [round(s["start"][0], 6), round(s["start"][1], 6)],
                    "end": [round(s["end"][0], 6), round(s["end"][1], 6)],
                    "length_m": round(s["length_m"]),
                    "max_deviation_m": round(s["max_deviation_m"]),
                }
                for s in stretches
                if s["length_m"] >= 2 * _DENSIFY_M
            ]

            heights = _heights(snapped)
            extra = {
                "costing": costing,
                "drawn_distance_mi": round(drawn_m / _M_PER_MI, 2),
                "shape_followed_pct": round(100 * on_shape_m / drawn_m, 1) if drawn_m else 100.0,
                "all_on_network": not stretches and not gaps,
                "off_network_stretches": stretches,
                "unmatched_gaps": gaps,
            }
            return json.dumps(_summary(name or "GPS art", snapped, heights, extra), indent=2)
        except Exception as e:
            return f"Error snapping shape: {str(e)}"

    return app
