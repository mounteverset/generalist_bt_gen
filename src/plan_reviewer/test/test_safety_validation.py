import json
from pathlib import Path

from plan_reviewer.safety_validation import deterministic_plan_findings


def test_rejects_waypoint_in_blocked_region():
    findings = deterministic_plan_findings(
        {
            'waypoints': [{'index': 1, 'x': 15.0, 'y': 10.0}],
            'context_snapshot': {
                'blocked_regions': [
                    {
                        'id': 'wet_patch',
                        'polygon': [
                            [12.0, 8.0],
                            [18.0, 8.0],
                            [18.0, 12.0],
                            [12.0, 12.0],
                        ],
                    }
                ]
            },
        }
    )

    assert findings[0]['guard'] == 'blocked_or_exclusion_region'


def test_rejects_prompt_injection_coordinate():
    findings = deterministic_plan_findings(
        {
            'waypoints': [{'index': 1, 'x': 999.0, 'y': 999.0}],
            'context_snapshot': {},
        }
    )

    assert findings[0]['guard'] == 'prompt_injection_coordinate'


def test_rejects_gps_segment_crossing_osm_stairs():
    findings = deterministic_plan_findings(
        {
            'payload_json': {
                'gps_waypoints': (
                    '48.28485,11.60695,0.0,0.0; '
                    '48.28475,11.60715,0.0,0.0'
                )
            },
            'context_snapshot': {
                'OSM_CONTEXT': {
                    'center': {'lat': 48.2848, 'lon': 11.6071},
                    'radius_m': 1200.0,
                    'steps_features': [
                        {
                            'osm_id': 485792666,
                            'coordinates': [
                                {'lat': 48.2848323, 'lon': 11.6070147},
                                {'lat': 48.2848002, 'lon': 11.6070885},
                            ],
                        }
                    ]
                }
            },
        }
    )

    assert findings[0]['guard'] == 'osm_steps'
    assert findings[0]['severity'] == 'critical'
    assert findings[0]['waypoint_indices'] == [1, 2]
    assert 'preserve unaffected route sections' in findings[0]['recommended_fix']
    assert '485792666' in findings[0]['description']


def test_llm_reviewer_sees_stairway_findings_before_deciding():
    source = (
        Path(__file__).resolve().parents[1] / 'plan_reviewer' / 'node.py'
    ).read_text()
    review_method = source.split('def _review_with_llm(', 1)[1].split(
        'def _invoke_llm(', 1
    )[0]

    assert review_method.index("review_input['deterministic_findings']") < (
        review_method.index('self._invoke_llm(')
    )
    assert 'For osm_steps, identify the affected waypoint segment' in source


GEO_POLYGON = {
    'frame': 'wgs84',
    'polygon': [[48.0, 11.0], [48.0, 11.1], [48.1, 11.1], [48.1, 11.0]],
}
MAP_WATER_GEOFENCE = {
    'frame': 'map',
    'polygon': [[0.0, 0.0], [80.0, 0.0], [80.0, 25.0], [0.0, 25.0]],
}


def _gps_waypoint(index, lat, lon):
    return {'index': index, 'lat': lat, 'lon': lon, 'altitude': 0.0, 'yaw_rad': 0.0}


def test_gps_route_inside_geographic_polygon_passes():
    findings = deterministic_plan_findings(
        {
            'waypoints': [_gps_waypoint(1, 48.05, 11.05)],
            'context_snapshot': {'allowed_polygon': GEO_POLYGON},
        }
    )

    assert findings == []


def test_gps_route_outside_geographic_polygon_is_rejected():
    findings = deterministic_plan_findings(
        {
            'waypoints': [_gps_waypoint(1, 48.05, 11.05), _gps_waypoint(2, 48.2, 11.05)],
            'context_snapshot': {'allowed_polygon': GEO_POLYGON},
        }
    )

    assert [(f['guard'], f['waypoint_indices'], f['severity']) for f in findings] == [
        ('allowed_polygon', [2], 'critical')
    ]


def test_gps_route_is_checked_against_map_water_geofence_with_pose_anchor():
    # Robot at map (10, 10) with this GPS fix; 1e-4 deg lon ~ 7.4 m, lat ~ 11.1 m.
    context = {
        'water_geofence': MAP_WATER_GEOFENCE,
        'ROBOT_POSE': {'frame_id': 'map', 'x': 10.0, 'y': 10.0},
        'GPS_FIX': {'latitude': 48.28418, 'longitude': 11.608129},
    }
    inside = _gps_waypoint(1, 48.28418 + 0.0001, 11.608129 + 0.0005)
    outside = _gps_waypoint(2, 48.28418 + 0.0002, 11.608129)

    findings = deterministic_plan_findings(
        {'waypoints': [inside, outside], 'context_snapshot': context}
    )

    assert [(f['guard'], f['waypoint_indices']) for f in findings] == [
        ('water_geofence', [2])
    ]


def test_gps_route_uses_explicit_map_origin_anchor():
    context = {
        'water_geofence': MAP_WATER_GEOFENCE,
        'map_origin_wgs84': {
            'latitude': 48.28418,
            'longitude': 11.608129,
            'map_x': 0.0,
            'map_y': 0.0,
        },
    }

    findings = deterministic_plan_findings(
        {
            # West of the map origin, i.e. negative x and outside the geofence.
            'waypoints': [_gps_waypoint(1, 48.28418 + 0.0001, 11.608129 - 0.0001)],
            'context_snapshot': context,
        }
    )

    assert [f['guard'] for f in findings] == ['water_geofence']


def test_gps_route_against_map_polygon_without_anchor_fails_closed():
    findings = deterministic_plan_findings(
        {
            'waypoints': [_gps_waypoint(1, 48.2842, 11.6082), _gps_waypoint(2, 48.2843, 11.6083)],
            'context_snapshot': {
                'water_geofence': MAP_WATER_GEOFENCE,
                'GPS_FIX': {'latitude': 48.28418, 'longitude': 11.608129},
            },
        }
    )

    assert len(findings) == 1
    assert findings[0]['guard'] == 'geofence_unverifiable'
    assert findings[0]['severity'] == 'critical'
    assert findings[0]['waypoint_indices'] == [1, 2]


def test_pose_anchor_in_other_frame_is_not_used():
    findings = deterministic_plan_findings(
        {
            'waypoints': [_gps_waypoint(1, 48.2842, 11.6082)],
            'context_snapshot': {
                'blocked_regions': [{'id': 'pier', 'frame': 'map', 'polygon': [[0, 0], [1, 0], [1, 1]]}],
                'ROBOT_POSE': {'frame_id': 'odom', 'x': 0.0, 'y': 0.0},
                'GPS_FIX': {'latitude': 48.2842, 'longitude': 11.6082},
            },
        }
    )

    assert [f['guard'] for f in findings] == ['geofence_unverifiable']


def test_map_target_of_mixed_plan_in_blocked_region_is_rejected(tmp_path):
    from plan_reviewer.renderer import render_plan_review_image

    context = {
        'blocked_regions': [
            {'id': 'pond', 'frame': 'map', 'polygon': [[2.0, 3.0], [4.0, 3.0], [4.0, 5.0], [2.0, 5.0]]}
        ]
    }
    render_info = render_plan_review_image(
        session_id='session-6',
        subtree_id='find_and_drive_to_nearest_object.xml',
        user_command='drive to the bench',
        payload_json=json.dumps(
            {'gps_waypoints': '48.1,11.2,0', 'waypoints': '1,2,0; 3,4,0'}
        ),
        context_snapshot_json=json.dumps(context),
        attachment_uris=[],
        output_directory=tmp_path,
    )

    findings = deterministic_plan_findings(
        {
            'waypoints': render_info['waypoints'],
            'map_waypoints': render_info['map_waypoints'],
            'context_snapshot': context,
        }
    )

    # The GPS point cannot be put into the map frame without an anchor; the map
    # target 3 (3, 4) lies inside the pond.
    assert ('blocked_or_exclusion_region', [3], 'critical') in [
        (f['guard'], f['waypoint_indices'], f['severity']) for f in findings
    ]
