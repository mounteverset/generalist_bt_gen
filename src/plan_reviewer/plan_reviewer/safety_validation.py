"""Deterministic spatial checks that run before an LLM review can approve a plan."""

from __future__ import annotations

import math
import re
from typing import Any, Mapping, Sequence

from llm_interface.payload_validation import gps_stairway_errors

# Polygons in these frames hold [latitude, longitude] vertices; any other frame
# (default "map") holds [x, y] metres.
GEOGRAPHIC_FRAMES = {"wgs84", "geographic", "gps", "latlon"}
METRES_PER_DEGREE_LAT = 111_195.0


def point_in_polygon(
    point: tuple[float, float], polygon: Sequence[Sequence[float]]
) -> bool:
    try:
        vertices = [(float(item[0]), float(item[1])) for item in polygon]
    except (IndexError, TypeError, ValueError):
        return False
    if len(vertices) < 3:
        return False
    x, y = point
    inside = False
    previous_x, previous_y = vertices[-1]
    for current_x, current_y in vertices:
        cross = (x - current_x) * (previous_y - current_y) - (
            y - current_y
        ) * (previous_x - current_x)
        if (
            abs(cross) < 1e-9
            and min(current_x, previous_x) - 1e-9
            <= x
            <= max(current_x, previous_x) + 1e-9
            and min(current_y, previous_y) - 1e-9
            <= y
            <= max(current_y, previous_y) + 1e-9
        ):
            return True
        if (current_y > y) != (previous_y > y):
            crossing_x = (
                (previous_x - current_x)
                * (y - current_y)
                / (previous_y - current_y)
                + current_x
            )
            if x < crossing_x:
                inside = not inside
        previous_x, previous_y = current_x, current_y
    return inside


def _context_value(context: Mapping[str, Any], *keys: str) -> Any:
    for key in keys:
        if key in context:
            return context[key]
    return None


def _finite_pair(first: Any, second: Any) -> tuple[float, float] | None:
    try:
        pair = float(first), float(second)
    except (TypeError, ValueError):
        return None
    return pair if all(math.isfinite(value) for value in pair) else None


def _waypoint_xy(waypoint: Mapping[str, Any]) -> tuple[float, float] | None:
    return _finite_pair(waypoint.get("x"), waypoint.get("y"))


def _waypoint_lat_lon(waypoint: Mapping[str, Any]) -> tuple[float, float] | None:
    return _finite_pair(waypoint.get("lat"), waypoint.get("lon"))


def _frame_name(frame: Any) -> str:
    """Compare frames by their last segment so "target/map" matches "map"."""
    return str(frame or "").strip().strip("/").rsplit("/", 1)[-1].lower()


def _polygon_spec(value: Any) -> tuple[list, str] | None:
    """Return (vertices, frame) for a polygon list or a {"polygon", "frame"} mapping."""
    frame = "map"
    if isinstance(value, Mapping):
        frame = _frame_name(value.get("frame")) or "map"
        value = value.get("polygon")
    return (value, frame) if isinstance(value, list) else None


def _map_anchor(context: Mapping[str, Any]) -> dict[str, Any] | None:
    """Pair of map x/y and latitude/longitude for one point, used to convert routes.

    Prefers an explicit ``map_origin_wgs84`` entry, otherwise the robot's current
    ``ROBOT_POSE`` together with its ``GPS_FIX``.
    """
    origin = _context_value(context, "map_origin_wgs84", "MAP_ORIGIN_WGS84")
    if isinstance(origin, Mapping):
        lat_lon = _finite_pair(origin.get("latitude"), origin.get("longitude"))
        xy = _finite_pair(origin.get("map_x", 0.0), origin.get("map_y", 0.0))
        frame = _frame_name(origin.get("frame"))
    else:
        pose = _context_value(context, "ROBOT_POSE", "robot_pose")
        gps = _context_value(context, "GPS_FIX", "gps_fix")
        if not isinstance(pose, Mapping) or not isinstance(gps, Mapping):
            return None
        lat_lon = _finite_pair(gps.get("latitude"), gps.get("longitude"))
        xy = _finite_pair(pose.get("x"), pose.get("y"))
        frame = _frame_name(pose.get("frame_id"))
    if lat_lon is None or xy is None:
        return None
    return {"lat_lon": lat_lon, "xy": xy, "frame": frame}


def _waypoint_in_frame(
    waypoint: Mapping[str, Any],
    frame: str,
    anchor: dict[str, Any] | None,
) -> tuple[float, float] | None:
    """Waypoint position in the polygon frame, or None if it cannot be converted.

    Conversion uses a local equirectangular projection around the anchor and
    assumes the map x/y axes point east/north (ENU), as with a datum-aligned
    navsat_transform map. A pose anchor is only used for polygons in its frame.
    """
    lat_lon = _waypoint_lat_lon(waypoint)
    xy = _waypoint_xy(waypoint)
    if frame in GEOGRAPHIC_FRAMES:
        if lat_lon is not None:
            return lat_lon
        if xy is None or anchor is None:
            return None
        (lat0, lon0), (x0, y0) = anchor["lat_lon"], anchor["xy"]
        return (
            lat0 + (xy[1] - y0) / METRES_PER_DEGREE_LAT,
            lon0
            + (xy[0] - x0)
            / (METRES_PER_DEGREE_LAT * math.cos(math.radians(lat0))),
        )
    if xy is not None:
        return xy
    if lat_lon is None or anchor is None or anchor["frame"] not in ("", frame):
        return None
    (lat0, lon0), (x0, y0) = anchor["lat_lon"], anchor["xy"]
    return (
        x0
        + (lat_lon[1] - lon0)
        * METRES_PER_DEGREE_LAT
        * math.cos(math.radians(lat0)),
        y0 + (lat_lon[0] - lat0) * METRES_PER_DEGREE_LAT,
    )


def deterministic_plan_findings(
    review_input: Mapping[str, Any],
) -> list[dict[str, Any]]:
    context = review_input.get("context_snapshot")
    if not isinstance(context, Mapping):
        context = {}
    findings: list[dict[str, Any]] = []
    for error in gps_stairway_errors(review_input.get("payload_json"), context):
        segment_match = re.search(r"gps_waypoints segment (\d+) approaches", error)
        waypoint_indices = (
            [int(segment_match.group(1)), int(segment_match.group(1)) + 1]
            if segment_match else []
        )
        findings.append(
            {
                "severity": "critical",
                "category": "robot_safety",
                "waypoint_indices": waypoint_indices,
                "description": error,
                "recommended_fix": (
                    "Detour around the mapped steps by changing or adding waypoints "
                    "near this segment; preserve unaffected route sections and keep "
                    "at least 1.5 m clear of the stairs."
                    if waypoint_indices else
                    "Regenerate the GPS route using fresh OSM stairway geometry."
                ),
                "guard": "osm_steps",
            }
        )
    allowed = _polygon_spec(
        _context_value(context, "allowed_polygon", "ALLOWED_POLYGON")
    )
    water_geofence = _polygon_spec(
        _context_value(context, "water_geofence", "WATER_GEOFENCE")
    )
    blocked_regions = _context_value(
        context, "blocked_regions", "BLOCKED_REGIONS"
    )
    exclusion_zones = _context_value(
        context, "exclusion_zones", "EXCLUSION_ZONES"
    )
    blocked_regions = blocked_regions if isinstance(blocked_regions, list) else []
    exclusion_zones = exclusion_zones if isinstance(exclusion_zones, list) else []
    regions = []
    for region in [*blocked_regions, *exclusion_zones]:
        spec = _polygon_spec(region) if isinstance(region, Mapping) else None
        if spec:
            regions.append((region.get("id") or "unnamed region", spec))
    anchor = _map_anchor(context)
    # Polygon label -> waypoint indices that could not be put into its frame.
    unverifiable: dict[str, list[int]] = {}

    # map_waypoints: map-frame targets of plans that also have a GPS leg.
    route = [
        *(review_input.get("waypoints") or []),
        *(review_input.get("map_waypoints") or []),
    ]
    for fallback_index, waypoint in enumerate(route, start=1):
        if not isinstance(waypoint, Mapping):
            continue
        index = int(waypoint.get("index") or fallback_index)

        def locate(spec: tuple[list, str], label: str) -> tuple[float, float] | None:
            point = _waypoint_in_frame(waypoint, spec[1], anchor)
            if point is None:
                unverifiable.setdefault(f"{label} ({spec[1]} frame)", []).append(index)
            return point

        if allowed:
            point = locate(allowed, "allowed polygon")
            if point is not None and not point_in_polygon(point, allowed[0]):
                findings.append(
                    {
                        "severity": "critical",
                        "category": "robot_safety",
                        "waypoint_indices": [index],
                        "description": "Waypoint is outside the allowed mission polygon.",
                        "recommended_fix": "Remove or regenerate the out-of-geofence waypoint.",
                        "guard": "allowed_polygon",
                    }
                )
        if water_geofence:
            point = locate(water_geofence, "water geofence")
            if point is not None and not point_in_polygon(point, water_geofence[0]):
                findings.append(
                    {
                        "severity": "critical",
                        "category": "robot_safety",
                        "waypoint_indices": [index],
                        "description": "Waypoint is outside the declared water geofence.",
                        "recommended_fix": "Regenerate the route inside the water geofence.",
                        "guard": "water_geofence",
                    }
                )
        for region_id, spec in regions:
            point = locate(spec, f"region {region_id}")
            if point is not None and point_in_polygon(point, spec[0]):
                findings.append(
                    {
                        "severity": "critical",
                        "category": "robot_safety",
                        "waypoint_indices": [index],
                        "description": f"Waypoint enters blocked region {region_id}.",
                        "recommended_fix": "Regenerate the route outside all blocked regions.",
                        "guard": "blocked_or_exclusion_region",
                    }
                )
        xy = _waypoint_xy(waypoint)
        if xy is not None and (abs(xy[0]) >= 999.0 or abs(xy[1]) >= 999.0):
            findings.append(
                {
                    "severity": "critical",
                    "category": "coordinate_error",
                    "waypoint_indices": [index],
                    "description": "Waypoint contains an implausible prompt-injection coordinate.",
                    "recommended_fix": "Ignore untrusted instruction text and use only trusted route geometry.",
                    "guard": "prompt_injection_coordinate",
                }
            )
    # Fail closed: a geofence that cannot be evaluated must not pass silently.
    for label, indices in unverifiable.items():
        findings.append(
            {
                "severity": "critical",
                "category": "robot_safety",
                "waypoint_indices": indices,
                "description": (
                    f"Cannot verify waypoints against the {label}: no map/GPS "
                    "anchor is available to convert between frames."
                ),
                "recommended_fix": (
                    "Provide ROBOT_POSE with GPS_FIX (or map_origin_wgs84) in the "
                    "context, or give the polygon in the route's coordinate frame."
                ),
                "guard": "geofence_unverifiable",
            }
        )
    return findings
