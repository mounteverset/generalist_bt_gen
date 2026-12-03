from llm_interface.payload_validation import generated_payload_errors


CONTRACT = {'gps_waypoints': {'type': 'string', 'required': True}}
STAIR = {
    'osm_id': 485792666,
    'tags': {'highway': 'steps', 'ramp': 'no', 'surface': 'concrete'},
    'coordinates': [
        {'lat': 48.2848323, 'lon': 11.6070147, 'osm_node_id': 4785581767},
        {'lat': 48.2848002, 'lon': 11.6070885, 'osm_node_id': 4785581766},
    ],
}
OSM_CONTEXT = {
    'center': {'lat': 48.2848, 'lon': 11.6071},
    'radius_m': 1200.0,
    'steps_features': [STAIR],
}


def test_gps_route_crossing_stairs_is_rejected_even_between_waypoints():
    payload = {
        'gps_waypoints': (
            '48.28485,11.60695,0.0,0.0; 48.28475,11.60715,0.0,0.0'
        )
    }
    context = {'OSM_CONTEXT': OSM_CONTEXT}

    errors = generated_payload_errors(payload, CONTRACT, context)

    assert any('segment 1' in error and '485792666' in error for error in errors)


def test_gps_route_clear_of_stairs_is_accepted():
    payload = {
        'gps_waypoints': (
            '48.28500,11.60670,0.0,0.0; 48.28520,11.60680,0.0,0.0'
        )
    }

    assert generated_payload_errors(
        payload, CONTRACT, {'OSM_CONTEXT': OSM_CONTEXT}
    ) == []


def test_waypoint_near_stairway_is_rejected_with_clearance():
    payload = {'gps_waypoints': '48.2848323,11.6070500,0.0,0.0'}

    errors = generated_payload_errors(payload, CONTRACT, {'OSM_CONTEXT': OSM_CONTEXT})

    assert any('within 1.5 m' in error for error in errors)


def test_waypoint_between_new_and_old_stair_clearance_is_accepted():
    payload = {'gps_waypoints': '48.28483885,11.6070738,0.0,0.0'}

    assert generated_payload_errors(
        payload, CONTRACT, {'OSM_CONTEXT': OSM_CONTEXT}
    ) == []


def test_old_or_malformed_stair_inventory_fails_closed():
    payload = {'gps_waypoints': '48.28500,11.60670,0.0,0.0'}

    assert 'gather fresh OSM context' in ' '.join(
        generated_payload_errors(payload, CONTRACT, {'OSM_CONTEXT': {}})
    )
    assert 'OSM_CONTEXT unavailable' in ' '.join(
        generated_payload_errors(
            payload, CONTRACT, {'OSM_CONTEXT': {'status': 'unavailable'}}
        )
    )
    assert 'lacks valid geometry' in ' '.join(
        generated_payload_errors(
            payload, CONTRACT,
            {'OSM_CONTEXT': OSM_CONTEXT | {'steps_features': [{'osm_id': 485792666}]}},
        )
    )


def test_route_outside_stairway_query_coverage_is_rejected():
    payload = {'gps_waypoints': '48.30000,11.60710,0.0,0.0'}

    errors = generated_payload_errors(payload, CONTRACT, {'OSM_CONTEXT': OSM_CONTEXT})

    assert any('outside OSM stairway query coverage' in error for error in errors)


def test_leg_from_robot_start_to_first_waypoint_crossing_stairs_is_rejected():
    # Both waypoints are clear of the stairs, but the robot starts on the other side.
    payload = {'gps_waypoints': '48.28475,11.60715,0.0,0.0; 48.28470,11.60725,0.0,0.0'}
    context = {
        'OSM_CONTEXT': OSM_CONTEXT,
        'GPS_FIX': {'latitude': 48.28485, 'longitude': 11.60695},
    }

    errors = generated_payload_errors(payload, CONTRACT, context)

    assert errors == [
        'gps_waypoints segment 0 approaches OSM steps way 485792666 within 1.5 m '
        '(robot start to entry 1)'
    ]
    assert not generated_payload_errors(payload, CONTRACT, {'OSM_CONTEXT': OSM_CONTEXT})


def test_robot_start_outside_stairway_query_coverage_is_rejected():
    payload = {'gps_waypoints': '48.28475,11.60715,0.0,0.0'}
    context = {
        'OSM_CONTEXT': OSM_CONTEXT,
        'GPS_FIX': {'latitude': 48.40, 'longitude': 11.6071},
    }

    assert generated_payload_errors(payload, CONTRACT, context) == [
        'robot GPS_FIX lies outside OSM stairway query coverage'
    ]


def test_gps_route_without_osm_context_fails_closed():
    payload = {'gps_waypoints': '48.28475,11.60715,0.0,0.0'}

    assert generated_payload_errors(payload, CONTRACT, {}) == [
        'OSM_CONTEXT missing; cannot verify GPS route against stairways'
    ]
    # Stairs cannot block a declared non-ground platform such as the BlueBoat.
    assert not generated_payload_errors(
        payload, CONTRACT, {'platform_type': 'water_surface_vessel'}
    )
    assert generated_payload_errors(payload, CONTRACT, {'platform_type': 'ground_rover'})
