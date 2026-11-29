"""
Integration tests for the routing module (plan_route, snap_shape).

Valhalla is mocked at requests.post; no network access is used.
"""
import json
import xml.etree.ElementTree as ET

import pytest
from mcp.server.fastmcp import FastMCP

from garmin_mcp import routing
from garmin_mcp.routing import (
    _decode_polyline6,
    _remove_spurs,
    _densify,
    _elevation_change,
    _haversine_m,
    _path_length_m,
    _trim_to_length,
)

GPX_NS = {"g": "http://www.topografix.com/GPX/1/1"}


def _encode_polyline6(points):
    """Test helper: the inverse of _decode_polyline6."""
    out = []
    prev_lat = prev_lon = 0
    for lat, lon in points:
        ilat, ilon = round(lat * 1e6), round(lon * 1e6)
        for delta in (ilat - prev_lat, ilon - prev_lon):
            v = ~(delta << 1) if delta < 0 else delta << 1
            while v >= 0x20:
                out.append(chr((0x20 | (v & 0x1F)) + 63))
                v >>= 5
            out.append(chr(v + 63))
        prev_lat, prev_lon = ilat, ilon
    return "".join(out)


class _Resp:
    def __init__(self, data, status=200):
        self._data = data
        self.status_code = status
        self.reason = "OK" if status < 400 else "Bad Request"

    def json(self):
        return self._data

    def raise_for_status(self):
        pass


# A straight line north from Eaton, CO, about 1.1 km long.
LINE = [(40.5300, -104.7100), (40.5350, -104.7100), (40.5400, -104.7100)]


@pytest.fixture
def app(tmp_path, monkeypatch):
    monkeypatch.setenv("VALHALLA_URL", "http://valhalla.test:8002")
    monkeypatch.setenv("GARMIN_ROUTES_DIR", str(tmp_path))
    routing.configure(None)
    return routing.register_tools(FastMCP("Test Routing"))


def _text(result):
    return result[0][0].text


def _fake_valhalla(monkeypatch, legs, heights=None, calls=None):
    """Answer /route and /trace_route with legs, /height with heights."""

    def post(url, json=None, timeout=None):
        if calls is not None:
            calls.append((url.rsplit("/", 1)[-1], json))
        if url.endswith("/height"):
            n = len(json["shape"])
            return _Resp({"height": heights(n) if heights else [1500.0] * n})
        if url.endswith("/trace_attributes"):
            # One edge per leg, all in one shape, like Valhalla's response.
            shape, edges = [], []
            for leg in legs:
                edges.append({"begin_shape_index": len(shape),
                              "end_shape_index": len(shape) + len(leg) - 1})
                shape.extend(leg)
            return _Resp({"shape": _encode_polyline6(shape), "edges": edges})
        return _Resp({"trip": {"legs": [{"shape": _encode_polyline6(l)} for l in legs]}})

    monkeypatch.setattr(routing.requests, "post", post)


# --- helpers --------------------------------------------------------------

def test_polyline6_round_trip():
    pts = [(40.530001, -104.710002), (40.5412, -104.7)]
    assert _decode_polyline6(_encode_polyline6(pts)) == pts


def test_densify_and_trim():
    dense = _densify(LINE, 15.0)
    assert all(_haversine_m(a, b) <= 15.01 for a, b in zip(dense, dense[1:]))
    trimmed = _trim_to_length(dense, 500.0)
    assert abs(_path_length_m(trimmed) - 500.0) < 0.5


def test_elevation_change_ignores_noise():
    gain, loss = _elevation_change([100, 101, 100, 101, 110, 105, 104])
    assert gain == 10
    # 110 -> 105 counts; the last 1 m drop is inside the noise band.
    assert loss == 5


def test_remove_spurs_cuts_dead_end_but_keeps_loop():
    a, b, c = LINE
    spur = (40.5350, -104.7090)  # about 85 m east of b
    path = [a, b, spur, b, c]
    assert _remove_spurs(path) == [a, b, c]
    loop = _densify([a, c, (40.5400, -104.7000), (40.5300, -104.7000), a], 50.0)
    assert _remove_spurs(loop) == loop


# --- plan_route -----------------------------------------------------------

@pytest.mark.asyncio
async def test_plan_route_returns_distance_points_and_gpx(app, monkeypatch):
    calls = []
    _fake_valhalla(monkeypatch, [LINE[:2], LINE[1:]],
                   heights=lambda n: [1500.0 + 5 * i for i in range(n)], calls=calls)

    data = json.loads(_text(await app.call_tool(
        "plan_route", {"waypoints": [list(LINE[0]), list(LINE[2])]})))

    route_call = calls[0]
    assert route_call[0] == "route"
    assert route_call[1]["costing"] == "pedestrian"
    # Legs are joined without repeating the shared point.
    assert data["point_count"] == 3
    assert data["distance_km"] == pytest.approx(1.11, abs=0.01)
    assert data["distance_mi"] == pytest.approx(0.69, abs=0.01)
    assert data["elevation_gain_m"] == 10.0
    assert data["upload_with"]["tool"] == "upload_course"
    trkpts = ET.parse(data["gpx_path"]).getroot().findall(".//g:trkpt", GPX_NS)
    assert len(trkpts) == 3
    assert trkpts[0].find("g:ele", GPX_NS).text == "1500.0"


@pytest.mark.asyncio
async def test_plan_route_out_and_back_to_target_distance(app, monkeypatch):
    _fake_valhalla(monkeypatch, [_densify(LINE, 10.0)])

    data = json.loads(_text(await app.call_tool(
        "plan_route",
        {"waypoints": [list(LINE[0]), list(LINE[2])], "out_and_back": True,
         "target_distance_mi": 1.0})))

    assert data["distance_mi"] == 1.0
    assert data["points"][0] == data["points"][-1]
    assert data["out_and_back"] is True
    assert data["elevation_gain_m"] == 0.0


@pytest.mark.asyncio
async def test_plan_route_target_longer_than_route_errors(app, monkeypatch):
    _fake_valhalla(monkeypatch, [LINE])
    text = _text(await app.call_tool(
        "plan_route",
        {"waypoints": [list(LINE[0]), list(LINE[2])], "out_and_back": True,
         "target_distance_mi": 6.0}))
    assert text.startswith("Error: the route to the last waypoint is only 0.69 mi")


@pytest.mark.asyncio
async def test_plan_route_without_valhalla_url(app, monkeypatch):
    monkeypatch.delenv("VALHALLA_URL")
    text = _text(await app.call_tool(
        "plan_route", {"waypoints": [list(LINE[0]), list(LINE[2])]}))
    assert "set VALHALLA_URL" in text


@pytest.mark.asyncio
async def test_plan_route_reports_valhalla_error(app, monkeypatch):
    monkeypatch.setattr(routing.requests, "post", lambda *a, **k: _Resp(
        {"error": "No path could be found for input", "error_code": 442}, 400))
    text = _text(await app.call_tool(
        "plan_route", {"waypoints": [list(LINE[0]), list(LINE[2])]}))
    assert text == ("Error planning route: Valhalla /route failed: "
                    "No path could be found for input (code 442)")


@pytest.mark.asyncio
async def test_plan_route_rejects_bad_costing(app):
    text = _text(await app.call_tool(
        "plan_route", {"waypoints": [list(LINE[0]), list(LINE[2])], "costing": "auto"}))
    assert "costing must be one of pedestrian, bicycle" in text


# --- snap_shape -----------------------------------------------------------

@pytest.mark.asyncio
async def test_snap_shape_on_network(app, monkeypatch):
    calls = []
    _fake_valhalla(monkeypatch, [_densify(LINE, 10.0)], calls=calls)

    data = json.loads(_text(await app.call_tool(
        "snap_shape", {"shape_points": [list(LINE[0]), list(LINE[2])], "name": "Line"})))

    kind, body = calls[0]
    assert kind == "trace_attributes"
    assert body["shape_match"] == "map_snap"
    # The two drawn corners are densified before matching.
    assert len(body["shape"]) > 50
    assert data["all_on_network"] is True
    assert data["off_network_stretches"] == []
    assert data["shape_followed_pct"] == 100.0
    assert data["name"] == "Line"


@pytest.mark.asyncio
async def test_snap_shape_flags_stretch_far_from_roads(app, monkeypatch):
    # The drawing bulges 200 m east in the middle; the "road" stays straight.
    drawn = [list(LINE[0]), [40.5350, -104.7076], list(LINE[2])]
    _fake_valhalla(monkeypatch, [_densify(LINE, 10.0)])

    data = json.loads(_text(await app.call_tool("snap_shape", {"shape_points": drawn})))

    assert data["all_on_network"] is False
    assert len(data["off_network_stretches"]) == 1
    stretch = data["off_network_stretches"][0]
    assert stretch["max_deviation_m"] == pytest.approx(203, abs=3)
    assert data["shape_followed_pct"] < 100


@pytest.mark.asyncio
async def test_snap_shape_routes_across_unmatched_gap(app, monkeypatch):
    calls = []
    first, second = LINE[:2], [(40.5360, -104.7100), LINE[2]]
    _fake_valhalla(monkeypatch, [first, second], calls=calls)

    data = json.loads(_text(await app.call_tool(
        "snap_shape", {"shape_points": [list(LINE[0]), list(LINE[2])]})))

    assert [c[0] for c in calls[:2]] == ["trace_attributes", "route"]
    assert len(data["unmatched_gaps"]) == 1
    assert data["all_on_network"] is False
