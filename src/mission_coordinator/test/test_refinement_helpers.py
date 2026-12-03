import json
import sys
import threading
import types
import asyncio
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml


def _install_ros_stubs() -> None:
    if 'rclpy' not in sys.modules:
        sys.modules['rclpy'] = types.ModuleType('rclpy')

    if 'rclpy.node' not in sys.modules:
        node_module = types.ModuleType('rclpy.node')

        class DummyNode:
            pass

        node_module.Node = DummyNode
        sys.modules['rclpy.node'] = node_module

    if 'rclpy.action' not in sys.modules:
        action_module = types.ModuleType('rclpy.action')

        class DummyActionClient:
            pass

        class DummyActionServer:
            pass

        class DummyCancelResponse:
            ACCEPT = 1

        class DummyGoalResponse:
            ACCEPT = 1
            REJECT = 2

        action_module.ActionClient = DummyActionClient
        action_module.ActionServer = DummyActionServer
        action_module.CancelResponse = DummyCancelResponse
        action_module.GoalResponse = DummyGoalResponse
        sys.modules['rclpy.action'] = action_module

    if 'rclpy.callback_groups' not in sys.modules:
        callback_module = types.ModuleType('rclpy.callback_groups')

        class DummyReentrantCallbackGroup:
            pass

        callback_module.ReentrantCallbackGroup = DummyReentrantCallbackGroup
        sys.modules['rclpy.callback_groups'] = callback_module

    if 'rclpy.executors' not in sys.modules:
        executor_module = types.ModuleType('rclpy.executors')

        class DummyMultiThreadedExecutor:
            pass

        executor_module.MultiThreadedExecutor = DummyMultiThreadedExecutor
        sys.modules['rclpy.executors'] = executor_module

    if 'rclpy.task' not in sys.modules:
        task_module = types.ModuleType('rclpy.task')

        class DummyFuture:
            pass

        task_module.Future = DummyFuture
        sys.modules['rclpy.task'] = task_module

    if 'action_msgs.msg' not in sys.modules:
        goal_status_module = types.ModuleType('action_msgs.msg')

        class DummyGoalStatus:
            STATUS_CANCELED = 5

        goal_status_module.GoalStatus = DummyGoalStatus
        sys.modules['action_msgs.msg'] = goal_status_module

    if 'btcpp_ros2_interfaces.action' not in sys.modules:
        bt_action_module = types.ModuleType('btcpp_ros2_interfaces.action')

        class DummyExecuteTree:
            class Goal:
                pass

        bt_action_module.ExecuteTree = DummyExecuteTree
        sys.modules['btcpp_ros2_interfaces.action'] = bt_action_module

    if 'btcpp_ros2_interfaces.msg' not in sys.modules:
        bt_msg_module = types.ModuleType('btcpp_ros2_interfaces.msg')

        class DummyNodeStatus:
            SUCCESS = 1
            FAILURE = 2

        bt_msg_module.NodeStatus = DummyNodeStatus
        sys.modules['btcpp_ros2_interfaces.msg'] = bt_msg_module

    if 'gen_bt_interfaces.action' not in sys.modules:
        gen_action_module = types.ModuleType('gen_bt_interfaces.action')

        class DummyMissionCommand:
            class Goal:
                pass

            class Result:
                pass

            class Feedback:
                pass

        class DummyGatherContext:
            class Goal:
                pass

            class Result:
                pass

            class Feedback:
                pass

        gen_action_module.MissionCommand = DummyMissionCommand
        gen_action_module.GatherContext = DummyGatherContext
        sys.modules['gen_bt_interfaces.action'] = gen_action_module

    gen_srv_module = sys.modules.get('gen_bt_interfaces.srv')
    if gen_srv_module is None:
        gen_srv_module = types.ModuleType('gen_bt_interfaces.srv')
        sys.modules['gen_bt_interfaces.srv'] = gen_srv_module

    class DummySrv:
        class Request:
            pass

        class Response:
            pass

    gen_srv_module.CreatePayload = DummySrv
    gen_srv_module.GetMissionState = DummySrv
    gen_srv_module.MissionControl = DummySrv
    gen_srv_module.OperatorDecision = DummySrv
    gen_srv_module.ReviewPlan = getattr(gen_srv_module, 'ReviewPlan', DummySrv)
    gen_srv_module.SelectBehaviorTree = DummySrv
    gen_srv_module.ValidateMission = DummySrv

    if 'std_msgs.msg' not in sys.modules:
        std_msgs_module = types.ModuleType('std_msgs.msg')

        class DummyString:
            pass

        std_msgs_module.String = DummyString
        sys.modules['std_msgs.msg'] = std_msgs_module


_install_ros_stubs()

import mission_coordinator.node as coordinator_node
from mission_coordinator.node import DEFAULT_KNOWN_TREE_ENTRIES, MissionCoordinatorNode


def _tree_ids(entries):
    return [entry.split('::', 1)[0] for entry in entries]


def test_evaluation_context_is_passed_to_reasoner_and_replayed_for_payload():
    goal = SimpleNamespace(
        session_id='E1-M1-P2-method3-gemma-r1',
        command='Drive to the bench',
        context_json=json.dumps(
            {
                'evaluation_mode': True,
                'evaluation_attachment_uris': ['file:///tmp/map.png'],
                'evaluation_context': {
                    'platform_id': 'a200_0000',
                    'available_context': ['GPS_FIX', 'OSM_CONTEXT'],
                    'GPS_FIX': {'latitude': 48.28418, 'longitude': 11.608129},
                    'OSM_CONTEXT': {'linear_features': [{'id': 'large'}]},
                },
            }
        )
    )

    replay = MissionCoordinatorNode._evaluation_context(goal)
    reasoner = json.loads(MissionCoordinatorNode._mission_reasoner_context_json(goal))

    assert replay['OSM_CONTEXT']['linear_features'][0]['id'] == 'large'
    assert reasoner == replay
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node.params = SimpleNamespace(require_operator_accept=False)
    assert node._requires_operator_accept(goal)
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    gathered = asyncio.run(node._gather_context('navigate.xml', goal))
    assert gathered.success
    assert gathered.attachment_uris == ['file:///tmp/map.png']
    gathered_context = json.loads(gathered.context_json)
    assert gathered_context.pop('REQUEST_HINTS') == {
        'MISSION_REQUEST': {
            'session_id': 'E1-M1-P2-method3-gemma-r1',
            'subtree_id': 'navigate.xml',
            'mission_text': 'Drive to the bench',
        }
    }
    assert gathered_context == replay


def test_default_tree_metadata_file_uses_package_share_directory(monkeypatch):
    package_share = Path('/opt/ros/share/mission_coordinator')

    def get_package_share_directory(package_name):
        assert package_name == 'mission_coordinator'
        return str(package_share)

    monkeypatch.setattr(
        coordinator_node,
        'get_package_share_directory',
        get_package_share_directory,
    )

    assert coordinator_node.default_tree_metadata_file() == str(
        package_share / 'config' / 'tree_metadata.yaml'
    )


def test_selectable_tree_catalog_is_consistent_across_code_config_and_metadata():
    repo_root = Path(__file__).resolve().parents[3]
    coordinator_config = yaml.safe_load(
        (
            repo_root
            / 'src/mission_coordinator/config/mission_coordinator_params.yaml'
        ).read_text(encoding='utf-8')
    )
    configured_entries = coordinator_config['/**']['mission_coordinator'][
        'ros__parameters'
    ]['known_trees']

    metadata = yaml.safe_load(
        (repo_root / 'config/tree_metadata.yaml').read_text(encoding='utf-8')
    )
    metadata_ids = [tree['id'] for tree in metadata['trees']]
    source_tree_ids = sorted(
        path.name for path in (repo_root / 'src/bt_executor/trees').glob('*.xml')
    )

    assert list(DEFAULT_KNOWN_TREE_ENTRIES) == configured_entries
    assert _tree_ids(configured_entries) == metadata_ids
    assert set(metadata_ids).issubset(source_tree_ids)
    assert '360_rgb_sweep.xml' in source_tree_ids
    assert '360_rgb_sweep.xml' not in metadata_ids


def test_gps_tree_contracts_use_geographic_waypoint_key():
    repo_root = Path(__file__).resolve().parents[3]
    metadata = yaml.safe_load(
        (repo_root / 'config/tree_metadata.yaml').read_text(encoding='utf-8')
    )
    trees = {tree['id']: tree for tree in metadata['trees']}

    for tree_id in (
        'gps_waypoint_navigation.xml',
        'gps_temperature_logging.xml',
        'blueboat_temperature_logging.xml',
        'navigate_and_photograph.xml',
    ):
        contract = trees[tree_id]['blackboard_contract']
        assert 'gps_waypoints' in contract
        assert 'waypoints' not in contract

    blueboat = trees['blueboat_temperature_logging.xml']
    assert blueboat['context_requirements'] == ['GPS_FIX', 'SATELLITE_MAP']
    assert blueboat['selection_constraints']['max_range_m'] == 1000
    assert 'control.guided_mode' in blueboat['required_capabilities']
    assert 'control.arming' in blueboat['required_capabilities']
    assert 'actuation.probe_depth' in blueboat['required_capabilities']
    assert blueboat['blackboard_contract']['measurement_depth_cm']['default'] == 20
    assert blueboat['blackboard_contract']['raise_depth_cm']['default'] == 0
    assert blueboat['blackboard_contract']['acceptance_radius_m']['default'] == 3.0
    assert blueboat['blackboard_contract']['gps_fix_timeout_sec']['default'] == 10.0
    assert blueboat['blackboard_contract']['station_hold_ms']['default'] == 10000


def test_fallback_selection_prefers_gps_tree_for_named_lake_route():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    catalog = [
        ('temperature_logging.xml', 'Navigate map waypoints and log temperature.'),
        (
            'gps_temperature_logging.xml',
            'Follow a geographic OSM/GPS route and log temperature.',
        ),
    ]

    selected = node._fallback_select_behavior_tree(
        'Drive a roundtrip around Hollerner Lake and log temperature.',
        catalog,
    )

    assert selected == 'gps_temperature_logging.xml'


def test_fallback_selection_uses_plain_gps_tree_without_sensing_request():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    catalog = [
        ('gps_waypoint_navigation.xml', 'Follow a geographic OSM/GPS route.'),
        (
            'gps_temperature_logging.xml',
            'Follow a geographic OSM/GPS route and log temperature.',
        ),
    ]

    selected = node._fallback_select_behavior_tree(
        'Drive a roundtrip around Hollerner Lake.',
        catalog,
    )

    assert selected == 'gps_waypoint_navigation.xml'


def test_compose_payload_user_command_appends_operator_feedback():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)

    command = node._compose_payload_user_command(
        'inspect the loading zone',
        'use the left-side route and avoid the blocked entrance',
        prior_payload_json='{"waypoints": "1.0,2.0,0.0"}',
        prior_reasoning='The prior plan inferred only a single waypoint.',
        refinement_history=[
            {
                'iteration': 1,
                'operator_feedback': 'first rejection',
                'prior_payload_json': '{"waypoints": "1.0,2.0,0.0"}',
            }
        ],
    )

    assert command.startswith('inspect the loading zone')
    assert 'OPERATOR_REFINEMENT_FEEDBACK:' in command
    assert 'avoid the blocked entrance' in command
    assert 'PRIOR_REJECTED_PLAN_REASONING:' in command
    assert 'The prior plan inferred only a single waypoint.' in command
    assert 'PRIOR_REJECTED_PAYLOAD_JSON:' in command
    assert '{"waypoints": "1.0,2.0,0.0"}' in command
    assert 'SESSION_REFINEMENT_HISTORY_JSON:' in command
    assert '"iteration": 1' in command


def test_build_context_gather_hint_preserves_existing_context_and_refinement():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    goal = SimpleNamespace(
        session_id='session-42',
        command='inspect the loading zone',
        context_json=json.dumps({'auto_execute': False, 'site': 'north-yard'}),
    )

    hint = json.loads(
        node._build_context_gather_hint(
            'temperature_logging.xml',
            goal,
            operator_feedback='focus on the marked loading bay',
            prior_payload_json='{"waypoints": "1.0,2.0,0.0"}',
            prior_reasoning='The prior payload did not cover the full area.',
            refinement_history=[
                {
                    'iteration': 1,
                    'operator_feedback': 'missed the loading bay',
                    'prior_payload_json': '{"waypoints": "1.0,2.0,0.0"}',
                }
            ],
        )
    )

    assert hint['auto_execute'] is False
    assert hint['site'] == 'north-yard'
    assert hint['MISSION_REQUEST']['session_id'] == 'session-42'
    assert hint['MISSION_REQUEST']['subtree_id'] == 'temperature_logging.xml'
    assert hint['MISSION_REFINEMENT']['requested'] is True
    assert (
        hint['MISSION_REFINEMENT']['operator_feedback']
        == 'focus on the marked loading bay'
    )
    assert (
        hint['MISSION_REFINEMENT']['prior_payload_json']
        == '{"waypoints": "1.0,2.0,0.0"}'
    )
    assert (
        hint['MISSION_REFINEMENT']['prior_reasoning']
        == 'The prior payload did not cover the full area.'
    )
    assert len(hint['MISSION_REFINEMENT']['history']) == 1
    assert hint['MISSION_REFINEMENT']['history'][0]['iteration'] == 1
    assert 'OPERATOR_REFINEMENT_FEEDBACK:' in hint['MISSION_REFINEMENT']['prompt']
    assert 'PRIOR_REJECTED_PLAN_REASONING:' in hint['MISSION_REFINEMENT']['prompt']
    assert 'PRIOR_REJECTED_PAYLOAD_JSON:' in hint['MISSION_REFINEMENT']['prompt']


def test_append_refinement_history_entry_accumulates_session_history():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node._refinement_history = {}

    first = node._append_refinement_history_entry(
        'session-42',
        'temperature_logging.xml',
        1,
        'missed waypoint 2',
        '{"waypoints": "1.0,2.0,0.0"}',
        'The first payload only covered one waypoint.',
    )
    second = node._append_refinement_history_entry(
        'session-42',
        'temperature_logging.xml',
        2,
        'still too close to the obstacle',
        '{"waypoints": "1.0,2.0,0.0; 3.0,4.0,0.0"}',
        'The second payload improved coverage but path safety was poor.',
    )

    assert len(first) == 1
    assert len(second) == 2
    assert second[0]['operator_feedback'] == 'missed waypoint 2'
    assert second[0]['payload_waypoints'] == '1.0,2.0,0.0'
    assert second[1]['iteration'] == 2
    assert second[1]['payload_waypoints'] == '1.0,2.0,0.0; 3.0,4.0,0.0'


def test_build_reasoner_tree_catalog_includes_capability_metadata():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node._tree_catalog = [
        ('temperature_logging.xml', 'Fallback temperature logging tree.'),
        ('navigate_and_photograph.xml', 'Navigate and take photos.'),
    ]
    node._tree_metadata = {
        'temperature_logging.xml': {
            'description': 'Metadata description.',
            'mission_intents': ['navigate_waypoints'],
            'required_capabilities': ['navigation.waypoints'],
            'unsupported_requirements': ['locomotion.flight'],
            'selection_constraints': {'max_range_m': 5000},
        },
        'navigate_and_photograph.xml': {
            'mission_intents': ['photograph_route'],
            'required_capabilities': ['navigation.waypoints', 'sensing.rgb_image'],
        },
    }

    catalog = json.loads(node._build_reasoner_tree_catalog_json())['trees']

    assert catalog[0]['id'] == 'temperature_logging.xml'
    assert catalog[0]['description'] == 'Metadata description.'
    assert catalog[0]['required_capabilities'] == ['navigation.waypoints']
    assert catalog[0]['selection_constraints']['max_range_m'] == 5000
    assert catalog[1]['required_capabilities'] == [
        'navigation.waypoints',
        'sensing.rgb_image',
    ]


def test_format_reasoner_rejection_includes_llm_requirements_and_ambiguities():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    response = SimpleNamespace(
        message='No behavior tree in the catalogue satisfies the requested capabilities.',
        reasoning_json=json.dumps(
            {
                'requested_capabilities': [
                    'locomotion.ground',
                    'navigation.waypoints',
                    'sensing.temperature',
                    'payload.parse_waypoints',
                    'mapping.slam',
                ],
                'llm_requirements': {
                    'required_capabilities': [
                        'locomotion.ground',
                        'navigation.waypoints',
                        'sensing.temperature',
                        'payload.parse_waypoints',
                        'mapping.slam',
                    ],
                    'mission_intents': ['navigate_waypoints', 'log_temperature'],
                    'ambiguities': [
                        'The exact coordinates for the 3 waypoints are not specified.',
                        'It is unclear if the robot should actively generate a map.',
                    ],
                    'constraints': {'range_m': None, 'duration_s': None},
                },
                'available_trees': [
                    'temperature_logging.xml',
                    'navigate_and_photograph.xml',
                    'explore_area.xml',
                ],
            }
        ),
        matched_capabilities=[
            'locomotion.ground',
            'mapping.slam',
            'navigation.waypoints',
            'payload.parse_waypoints',
            'sensing.temperature',
        ],
        missing_capabilities=[
            'locomotion.ground',
            'mapping.slam',
            'navigation.waypoints',
            'payload.parse_waypoints',
            'sensing.temperature',
        ],
        candidate_trees=[],
    )

    message = node._format_reasoner_rejection(response)

    assert 'Reasoner details:' in message
    assert 'Required capabilities: locomotion.ground' in message
    assert 'mapping.slam' in message
    assert 'Candidate behavior trees: none' in message
    assert 'temperature_logging.xml' in message
    assert 'Mission intents inferred: navigate_waypoints, log_temperature' in message
    assert 'The exact coordinates for the 3 waypoints are not specified.' in message


def test_build_pending_plan_includes_plan_review():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node._operator_service_name = '/mission_coordinator/operator_decision_test'
    goal = SimpleNamespace(session_id='session-42', command='inspect the bay')
    gather_result = SimpleNamespace(context_json='{}', attachment_uris=[])
    payload = SimpleNamespace(
        reasoning='Generated a route.',
        payload_json='{"waypoints": "1.0,2.0,0.0"}',
        tool_trace_json='[]',
    )
    review = {
        'status': 'warn',
        'summary': 'Waypoint 1 is close to unknown space.',
        'findings': [{'severity': 'warning'}],
        'review_image_uri': 'file:///tmp/context_gatherer/plan_review.png',
        'recommended_action': 'submit_to_operator',
    }

    plan = node._build_pending_plan(
        'temperature_logging.xml',
        goal,
        gather_result,
        payload,
        plan_review=review,
    )

    assert plan['plan_review']['status'] == 'warn'
    assert plan['plan_review']['review_image_uri'].endswith('plan_review.png')


def test_review_feedback_for_refinement_includes_findings():
    review = {
        'summary': 'Waypoint 2 crosses water.',
        'findings': [
            {
                'severity': 'critical',
                'category': 'robot_safety',
                'waypoint_indices': [2],
                'description': 'Route segment enters water.',
                'recommended_fix': 'Move waypoint 2 onto the service path.',
            }
        ],
        'recommended_action': 'regenerate',
    }

    feedback = MissionCoordinatorNode._review_feedback_for_refinement(review)

    assert 'PLAN_REVIEW_REJECTION:' in feedback
    assert 'Waypoint 2 crosses water.' in feedback
    assert 'PLAN_REVIEW_FINDINGS_JSON:' in feedback
    assert '"robot_safety"' in feedback


def test_unresolved_stairway_draft_cannot_reach_execution_even_if_approved():
    draft = SimpleNamespace(status_code=1, SUCCESS=0)
    accepted_payload = SimpleNamespace(status_code=0, SUCCESS=0)
    stair_review = {'findings': [{'guard': 'osm_steps'}]}

    assert MissionCoordinatorNode._route_is_blocked(draft, {'status': 'pass'})
    assert MissionCoordinatorNode._route_is_blocked(
        accepted_payload, stair_review
    )
    assert not MissionCoordinatorNode._route_is_blocked(
        accepted_payload, {'status': 'pass', 'findings': []}
    )


def test_stairway_retry_payload_is_forwarded_to_plan_review():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node.params = SimpleNamespace(create_payload_service='/create_payload')
    node._create_payload_client = object()
    node._wait_for_service = lambda *_args: True
    node._subtree_contract_for_tree = lambda _tree: '{}'
    node._compose_payload_user_command = lambda *_args, **_kwargs: 'drive around lake'
    node._publish_status = lambda _message: None
    node._log_debug = lambda _message: None
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warn=lambda *_: None)
    draft = SimpleNamespace(
        status_code=1,
        SUCCESS=0,
        RETRY=1,
        payload_json='{"gps_waypoints":"48.2848,11.6071"}',
        reasoning='Generated payload failed validation: gps_waypoints segment 14 approaches OSM steps way 1550307404 within 1.5 m',
    )

    async def call_service(_client, _request, _timeout_sec):
        return draft

    node._call_service_with_timeout = call_service
    node.params.payload_timeout_sec = 300.0
    result = asyncio.run(node._create_payload(
        'gps_temperature_logging.xml',
        SimpleNamespace(session_id='test', command='drive around lake'),
        SimpleNamespace(context_json='{}', attachment_uris=[]),
    ))

    assert result is draft


def test_refine_rejected_plan_reuses_existing_context_without_regather():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node._refinement_history = {}
    node.STATE_BUILDING_PAYLOAD = 'BUILDING_PAYLOAD'
    statuses = []
    lifecycle_states = []
    create_payload_calls = []

    def publish_status(message):
        statuses.append(message)

    def set_lifecycle_state(state):
        lifecycle_states.append(state)

    async def gather_context(*_args, **_kwargs):
        raise AssertionError('refinement should not re-gather context')

    async def create_payload(
        tree_id,
        goal,
        gather_result,
        operator_feedback='',
        prior_payload_json='',
        prior_reasoning='',
        refinement_history=None,
    ):
        create_payload_calls.append(
            {
                'tree_id': tree_id,
                'goal': goal,
                'gather_result': gather_result,
                'operator_feedback': operator_feedback,
                'prior_payload_json': prior_payload_json,
                'prior_reasoning': prior_reasoning,
                'refinement_history': refinement_history,
            }
        )
        return SimpleNamespace(
            payload_json='{"waypoints": "3.0,4.0,0.0"}',
            reasoning='Refined payload.',
            tool_trace_json='[]',
        )

    node._publish_status = publish_status
    node._set_lifecycle_state = set_lifecycle_state
    node._gather_context = gather_context
    node._create_payload = create_payload
    node._normalize_session_id = lambda session_id: session_id or 'unknown'

    goal = SimpleNamespace(session_id='session-42', command='inspect the bay')
    original_context = SimpleNamespace(
        success=True,
        context_json='{"SATELLITE_MAP": {"uri": "file:///tmp/map.png"}}',
        attachment_uris=['file:///tmp/map.png'],
    )
    prior_payload = SimpleNamespace(
        payload_json='{"waypoints": "1.0,2.0,0.0"}',
        reasoning='Original payload.',
    )

    refined_context, refined_payload = asyncio.run(
        node._refine_rejected_plan(
            'temperature_logging.xml',
            goal,
            original_context,
            'move waypoint away from the curb',
            1,
            prior_payload,
        )
    )

    assert refined_context is original_context
    assert refined_payload.reasoning == 'Refined payload.'
    assert lifecycle_states == ['BUILDING_PAYLOAD']
    assert create_payload_calls[0]['gather_result'] is original_context
    assert create_payload_calls[0]['operator_feedback'] == 'move waypoint away from the curb'
    assert create_payload_calls[0]['prior_payload_json'] == '{"waypoints": "1.0,2.0,0.0"}'
    assert create_payload_calls[0]['prior_reasoning'] == 'Original payload.'
    assert 'using existing context' in statuses[0]


class _PendingFuture:
    """Minimal stand-in for an rclpy Future: awaiting it suspends until done or cancelled."""

    def __init__(self):
        self._state = 'PENDING'
        self._result = None

    def __await__(self):
        if self._state == 'PENDING':
            yield self
        return self._result

    def done(self):
        return self._state == 'FINISHED'

    def cancelled(self):
        return self._state == 'CANCELLED'

    def cancel(self):
        if self._state == 'PENDING':
            self._state = 'CANCELLED'

    def set_result(self, result):
        self._result = result
        self._state = 'FINISHED'


def _timeout_test_node(future):
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node._service_callback_group = object()
    node._state_lock = threading.Lock()
    node._abort_requested_session = ''
    node._inflight_cancel = None
    timers = []
    destroyed = []

    def create_timer(period, callback, callback_group=None):
        timer = SimpleNamespace(period=period, callback=callback, cancelled=False)
        timer.cancel = lambda: setattr(timer, 'cancelled', True)
        timers.append(timer)
        return timer

    node.create_timer = create_timer
    node.destroy_timer = destroyed.append
    client = SimpleNamespace(call_async=lambda _request: future)
    return node, client, timers, destroyed


def test_call_service_with_timeout_suspends_on_future_and_raises_after_timer():
    future = _PendingFuture()
    node, client, timers, destroyed = _timeout_test_node(future)
    coro = node._call_service_with_timeout(client, object(), 2.5)

    # The coroutine suspends on the future itself instead of yielding None in a loop.
    assert coro.send(None) is future
    assert timers[0].period == 2.5

    timers[0].callback()
    assert future.cancelled()
    try:
        coro.send(None)
    except TimeoutError as exc:
        assert 'timed out after 2.5s' in str(exc)
    else:
        raise AssertionError('expected TimeoutError')
    assert destroyed == [timers[0]]


def test_call_service_with_timeout_returns_result_and_destroys_timer():
    future = _PendingFuture()
    node, client, timers, destroyed = _timeout_test_node(future)
    coro = node._call_service_with_timeout(client, object(), 5.0)

    assert coro.send(None) is future
    future.set_result('response')
    try:
        coro.send(None)
    except StopIteration as stop:
        assert stop.value == 'response'
    else:
        raise AssertionError('expected the coroutine to finish')
    assert timers[0].cancelled
    assert destroyed == [timers[0]]


def _mission_harness(future):
    node, client, timers, _destroyed = _timeout_test_node(future)
    node.params = SimpleNamespace(
        demo_mode=False,
        create_payload_service='/create_payload',
        payload_timeout_sec=300.0,
        plan_review_max_refinements=1,
    )
    node.debug_logging = False
    node._active_session_id = 'session-8'
    node._lifecycle_state = 'IDLE'
    node._active_bt_goal_handle = None
    node._operator_feedback = {}
    node._refinement_history = {}
    node._pending_decisions = {}
    statuses = []
    lifecycle = []

    def set_lifecycle_state(state):
        lifecycle.append(state)
        node._lifecycle_state = state

    async def validate_mission(_goal):
        return ['temperature_logging.xml']

    async def select_behavior_tree(_goal, _candidates):
        return 'temperature_logging.xml'

    async def gather_context(_tree_id, _goal):
        return SimpleNamespace(success=True, context_json='{}', attachment_uris=[])

    logger = SimpleNamespace(
        info=lambda *_: None, warn=lambda *_: None, error=lambda *_: None
    )
    node.get_logger = lambda: logger
    node._log_debug = lambda _message: None
    node._publish_status = statuses.append
    node._publish_active_subtree = lambda _name: None
    node._clear_pending_plan = lambda: None
    node._set_last_result = lambda _payload: None
    node._set_lifecycle_state = set_lifecycle_state
    node._snapshot_state = lambda: {'lifecycle_state': node._lifecycle_state}
    node._validate_mission = validate_mission
    node._select_behavior_tree = select_behavior_tree
    node._gather_context = gather_context
    node._wait_for_service = lambda *_args: True
    node._subtree_contract_for_tree = lambda _tree: '{}'
    node._create_payload_client = client

    goal_handle = SimpleNamespace(
        request=SimpleNamespace(
            session_id='session-8', command='log temperature', context_json=''
        ),
        is_cancel_requested=False,
        outcomes=[],
    )
    goal_handle.succeed = lambda: goal_handle.outcomes.append('succeed')
    goal_handle.canceled = lambda: goal_handle.outcomes.append('canceled')
    goal_handle.abort = lambda: goal_handle.outcomes.append('abort')
    return node, goal_handle, timers, statuses, lifecycle


def _finish(coro):
    with pytest.raises(StopIteration) as stop:
        coro.send(None)
    return stop.value.value


def test_payload_call_that_never_answers_times_out_and_fails_mission():
    future = _PendingFuture()
    node, goal_handle, timers, statuses, lifecycle = _mission_harness(future)
    coro = node._execute_mission(goal_handle)

    assert coro.send(None) is future
    assert timers[0].period == 300.0
    timers[0].callback()
    result = _finish(coro)

    assert future.cancelled()
    assert result.accepted is False
    assert result.outcome_message == 'CreatePayload failed.'
    assert 'CreatePayload timed out after 300.0s.' in statuses
    assert 'FAILED' in lifecycle
    assert goal_handle.outcomes == ['succeed']
    assert node._active_session_id == ''


@pytest.mark.parametrize('via_mission_cancel', [False, True])
def test_abort_cancels_pending_payload_call_and_cancels_mission(via_mission_cancel):
    future = _PendingFuture()
    node, goal_handle, timers, statuses, lifecycle = _mission_harness(future)
    coro = node._execute_mission(goal_handle)

    assert coro.send(None) is future
    if via_mission_cancel:
        assert node._cancel_callback(goal_handle) == coordinator_node.CancelResponse.ACCEPT
        goal_handle.is_cancel_requested = True
    else:
        ok, message = node._request_abort('session-8')
        assert ok and 'Abort requested' in message
    assert future.cancelled()
    result = _finish(coro)

    assert result.accepted is False
    assert result.outcome_message == 'Mission aborted by operator.'
    assert 'CANCELED' in lifecycle
    assert 'FAILED' not in lifecycle
    assert goal_handle.outcomes == ['canceled' if via_mission_cancel else 'succeed']
    assert timers[0].cancelled


def test_abort_during_bt_goal_send_cancels_goal_once_handle_is_stored():
    node = MissionCoordinatorNode.__new__(MissionCoordinatorNode)
    node._state_lock = threading.Lock()
    node._abort_requested_session = ''
    node._active_bt_goal_handle = None
    node._log_debug = lambda _message: None
    node._wait_for_bt_executor = lambda: True
    node._bt_feedback = lambda _msg: None
    cancel_calls = []

    async def get_result():
        return SimpleNamespace(
            status=coordinator_node.GoalStatus.STATUS_CANCELED, result=None
        )

    bt_goal_handle = SimpleNamespace(
        accepted=True,
        cancel_goal_async=lambda: cancel_calls.append(True),
        get_result_async=get_result,
    )

    async def send_goal():
        # The abort arrives while the goal is in flight, before the handle is stored.
        node._abort_requested_session = 'session-8'
        return bt_goal_handle

    node._bt_executor_client = SimpleNamespace(
        send_goal_async=lambda _goal, feedback_callback=None: send_goal()
    )

    status, message, aborted = asyncio.run(
        node._execute_behavior_tree(
            'temperature_logging.xml', SimpleNamespace(session_id='session-8'), '{}'
        )
    )

    assert cancel_calls == [True]
    assert aborted is True
    assert message == 'Mission aborted by operator.'


def _review_harness(reviews, refinements=1):
    node, goal_handle, _timers, statuses, lifecycle = _mission_harness(_PendingFuture())
    node.params.plan_review_max_refinements = refinements
    payload = SimpleNamespace(
        status_code=0, SUCCESS=0, payload_json='{"waypoints": "1,2,0"}', reasoning=''
    )
    reviews = list(reviews)
    published = []
    executed = []

    async def create_payload(*_args, **_kwargs):
        return payload

    async def review_plan(*_args, **_kwargs):
        return reviews.pop(0)

    async def refine_rejected_plan(_tree, _goal, gather_result, *_args):
        return gather_result, payload

    async def await_operator_decision(session_id, _tree_id):
        node._operator_feedback[session_id] = 'take the other path'
        return False

    async def execute_behavior_tree(*_args):
        executed.append(True)
        return 1, 'done', False

    node._create_payload = create_payload
    node._review_plan = review_plan
    node._refine_rejected_plan = refine_rejected_plan
    node._requires_operator_accept = lambda _goal: True
    node._build_pending_plan = lambda *_args, **_kwargs: {'session_id': 'session-8'}
    node._publish_pending_plan = published.append
    node._await_operator_decision = await_operator_decision
    node._execute_behavior_tree = execute_behavior_tree
    return node, goal_handle, statuses, lifecycle, published, executed


def test_operator_refined_plan_crossing_stairs_is_not_executed():
    stair_finding = {
        'guard': 'osm_steps',
        'description': 'gps_waypoints segment 1 approaches OSM steps way 42 within 1.0 m',
    }
    node, goal_handle, statuses, lifecycle, published, executed = _review_harness(
        [
            {'status': 'pass', 'findings': [], 'recommended_action': 'submit_to_operator'},
            {'status': 'reject', 'findings': [stair_finding], 'recommended_action': 'block'},
        ]
    )

    result = asyncio.run(node._execute_mission(goal_handle))

    assert executed == []
    assert len(published) == 1
    assert result.accepted is False
    assert 'approaches OSM steps way 42' in result.outcome_message
    assert 'FAILED' in lifecycle


@pytest.mark.parametrize(
    'review',
    [
        {
            'status': 'reject',
            'findings': [
                {
                    'guard': 'allowed_polygon',
                    'description': 'Waypoint is outside the allowed mission polygon.',
                }
            ],
            'recommended_action': 'regenerate',
        },
        {'status': 'reject', 'findings': [], 'recommended_action': 'block'},
    ],
)
def test_plan_with_guard_finding_or_block_action_is_not_executed(review):
    node, goal_handle, statuses, lifecycle, published, executed = _review_harness(
        [review, review]
    )

    result = asyncio.run(node._execute_mission(goal_handle))

    assert executed == []
    assert published == []
    assert result.accepted is False
    assert result.outcome_message.startswith('Plan blocked by safety checks:')
    assert 'FAILED' in lifecycle


def test_llm_only_rejection_still_goes_to_operator():
    review = {
        'status': 'warn',
        'findings': [{'severity': 'warning', 'description': 'Check the route.'}],
        'recommended_action': 'submit_to_operator',
    }
    assert not MissionCoordinatorNode._route_is_blocked(
        SimpleNamespace(status_code=0, SUCCESS=0), review
    )
