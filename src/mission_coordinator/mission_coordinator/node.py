from __future__ import annotations

import json
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from btcpp_ros2_interfaces.action import ExecuteTree
from btcpp_ros2_interfaces.msg import NodeStatus
from gen_bt_interfaces.action import MissionCommand, GatherContext
from gen_bt_interfaces.srv import (
    CreatePayload,
    GetMissionState,
    MissionControl,
    OperatorDecision,
    ReviewPlan,
    SelectBehaviorTree,
    ValidateMission,
)
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from std_msgs.msg import String


DEFAULT_KNOWN_TREE_ENTRIES = (
    'temperature_logging.xml::Navigate through map-frame waypoints and log temperature.',
    (
        'gps_waypoint_navigation.xml::Follow geographic GPS waypoints '
        'without adding a sensing task.'
    ),
    (
        'gps_temperature_logging.xml::Follow geographic GPS waypoints '
        'and log temperature at each waypoint.'
    ),
    (
        'blueboat_temperature_logging.xml::Navigate a BlueBoat through WGS84 '
        'waypoints using MAVROS global setpoints, lower the temperature probe, '
        'log water temperature, and raise the probe at each station.'
    ),
    'navigate_and_photograph.xml::Navigate through GPS waypoints and take RGB photos.',
    (
        'find_and_drive_to_nearest_object.xml::Plan with FindAnything poses, '
        'GPS/OSM, satellite maps, and a 360 RGB sweep; optionally follow an OSM '
        'GPS access route before map-frame object navigation.'
    ),
    (
        'explore_area.xml::Explore an operator-defined ground area using '
        'OSM/satellite context and LLM-generated GPS waypoints.'
    ),
)


def default_tree_metadata_file() -> str:
    return str(
        Path(get_package_share_directory('mission_coordinator'))
        / 'config'
        / 'tree_metadata.yaml'
    )


@dataclass
class CoordinatorParams:
    mission_action_name: str
    status_service: str
    control_service: str
    llm_plan_service: str
    llm_select_service: str
    bt_executor_action: str
    context_gather_action: str
    create_payload_service: str
    plan_review_service: str
    mission_reasoner_service: str
    context_snapshot_service: str
    status_topic: str
    active_subtree_topic: str
    pending_plan_topic: str
    operator_decision_service: str
    enable_context_snapshot: bool
    enable_plan_review: bool
    enable_mission_reasoner: bool
    require_operator_accept: bool
    demo_mode: bool
    llm_timeout_sec: float
    selection_timeout_sec: float
    gather_timeout_sec: float
    payload_timeout_sec: float
    plan_review_timeout_sec: float
    bt_timeout_sec: float
    spin_period_sec: float
    transcript_directory: Path
    known_trees: list
    tree_metadata_file: str
    system_description_file: str
    plan_review_max_refinements: int
    mission_namespace: str = 'mission_coordinator'


class MissionCoordinatorNode(Node):
    """Skeleton node that will orchestrate UI, LLM, and BT executor interactions."""

    STATE_IDLE = 'IDLE'
    STATE_VALIDATING_MISSION = 'VALIDATING_MISSION'
    STATE_SELECTING_TREE = 'SELECTING_TREE'
    STATE_GATHERING_CONTEXT = 'GATHERING_CONTEXT'
    STATE_BUILDING_PAYLOAD = 'BUILDING_PAYLOAD'
    STATE_WAITING_APPROVAL = 'WAITING_APPROVAL'
    STATE_EXECUTING = 'EXECUTING'
    STATE_SUCCEEDED = 'SUCCEEDED'
    STATE_FAILED = 'FAILED'
    STATE_CANCELED = 'CANCELED'

    def __init__(self) -> None:
        super().__init__('mission_coordinator')
        self.params = self._declare_and_get_parameters()
        self.debug_logging = bool(self.declare_parameter('enable_debug_logging', True).value)
        self._state_lock = threading.Lock()
        self._active_session_id = ''
        self._lifecycle_state = self.STATE_IDLE
        self._status_snapshot = 'Idle'
        self._active_subtree_snapshot = 'unknown'
        self._pending_plan_snapshot: Dict[str, Any] = {}
        self._last_result_snapshot: Dict[str, Any] = {}
        self._active_bt_goal_handle = None
        self._abort_requested_session = ''
        # Cancels the service call or context gather the mission is currently awaiting.
        self._inflight_cancel = None
        self._action_callback_group = ReentrantCallbackGroup()
        self._service_callback_group = ReentrantCallbackGroup()

        # Publishers that UI clients subscribe to.
        self.status_pub = self.create_publisher(String, self.params.status_topic, 10)
        self.subtree_pub = self.create_publisher(String, self.params.active_subtree_topic, 10)
        self.pending_plan_pub = self.create_publisher(
            String, self.params.pending_plan_topic, 10
        )

        # Action server exposed to UI/mission clients.
        self._mission_server = ActionServer(
            self,
            MissionCommand,
            self.params.mission_action_name,
            execute_callback=self._execute_mission,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._action_callback_group,
        )

        # Timer placeholder to keep node alive until action server wiring lands.
        self._spin_timer = self.create_timer(
            self.params.spin_period_sec, self._noop_spin_tick
        )

        self._tree_catalog = self._parse_tree_catalog(self.params.known_trees)
        self._log_debug(f'Loaded {len(self._tree_catalog)} known trees.')
        self._select_tree_client = self.create_client(
            SelectBehaviorTree, self.params.llm_select_service
        )
        self._context_gather_client = ActionClient(
            self, GatherContext, self.params.context_gather_action
        )
        self._create_payload_client = self.create_client(
            CreatePayload, self.params.create_payload_service
        )
        self._plan_review_client = self.create_client(
            ReviewPlan, self.params.plan_review_service
        )
        self._mission_reasoner_client = self.create_client(
            ValidateMission, self.params.mission_reasoner_service
        )
        self._bt_executor_client = ActionClient(
            self, ExecuteTree, self.params.bt_executor_action
        )
        self._pending_decisions: Dict[str, Future] = {}
        self._operator_feedback: Dict[str, str] = {}
        self._refinement_history: Dict[str, List[Dict[str, Any]]] = {}
        self._planning_trace: Dict[str, Any] = {}
        self._status_service = self.create_service(
            GetMissionState,
            self.params.status_service,
            self._handle_status_query,
            callback_group=self._service_callback_group,
        )
        self._control_service = self.create_service(
            MissionControl,
            self.params.control_service,
            self._handle_mission_control,
            callback_group=self._service_callback_group,
        )
        self._operator_service_name = self._build_operator_service_name(
            self.params.operator_decision_service
        )
        self._operator_service = self.create_service(
            OperatorDecision,
            self._operator_service_name,
            self._handle_operator_decision,
            callback_group=self._service_callback_group,
        )
        self._operator_service_alias = None
        if self._operator_service_name != self.params.operator_decision_service:
            self._operator_service_alias = self.create_service(
                OperatorDecision,
                self.params.operator_decision_service,
                self._handle_operator_decision,
                callback_group=self._service_callback_group,
            )
        
        self._announce_startup()

        # Load tree metadata
        self._tree_metadata = self._load_tree_metadata(self.params.tree_metadata_file)

    def destroy_node(self) -> None:
        self.get_logger().info('Tearing down MissionCoordinatorNode.')
        if hasattr(self, '_mission_server'):
            self._mission_server.destroy()
        return super().destroy_node()

    # region Parameter helpers
    def _declare_and_get_parameters(self) -> CoordinatorParams:
        def declare(name: str, default):
            return self.declare_parameter(name, default).value

        transcript_dir = Path(
            declare('transcript_directory', '~/.generalist_bt/mission_logs')
        ).expanduser()
        transcript_dir.mkdir(parents=True, exist_ok=True)

        known_trees_default = list(DEFAULT_KNOWN_TREE_ENTRIES)

        return CoordinatorParams(
            mission_action_name=declare('mission_action_name', '/mission_coordinator/execute_tree'),
            status_service=declare('status_service', '/mission_coordinator/status'),
            control_service=declare('control_service', '/mission_coordinator/control'),
            llm_plan_service=declare('llm_plan_service', '/llm_interface/plan_subtree'),
            llm_select_service=declare('llm_select_service', '/llm_interface/select_behavior_tree'),
            bt_executor_action=declare('bt_executor_action', '/bt_executor/execute_tree'),
            context_gather_action=declare('context_gather_action', '/context_gatherer/gather'),
            create_payload_service=declare(
                'create_payload_service', '/llm_interface/create_payload'
            ),
            plan_review_service=declare(
                'plan_review_service', '/plan_reviewer/review_plan'
            ),
            mission_reasoner_service=declare(
                'mission_reasoner_service', '/mission_reasoner/validate_mission'
            ),
            context_snapshot_service=declare(
                'context_snapshot_service', '/context_gatherer/snapshot'
            ),
            status_topic=declare('status_topic', '/mission_coordinator/status_text'),
            active_subtree_topic=declare(
                'active_subtree_topic', '/mission_coordinator/active_subtree'
            ),
            pending_plan_topic=declare(
                'pending_plan_topic', '/mission_coordinator/pending_plan'
            ),
            operator_decision_service=declare(
                'operator_decision_service', '/mission_coordinator/operator_decision'
            ),
            enable_context_snapshot=bool(declare('enable_context_snapshot', True)),
            enable_plan_review=bool(declare('enable_plan_review', True)),
            enable_mission_reasoner=bool(declare('enable_mission_reasoner', True)),
            require_operator_accept=bool(declare('require_operator_accept', True)),
            demo_mode=bool(declare('demo_mode', True)),
            llm_timeout_sec=float(declare('llm_timeout_sec', 60.0)),
            selection_timeout_sec=float(declare('selection_timeout_sec', 15.0)),
            gather_timeout_sec=float(declare('gather_timeout_sec', 15.0)),
            payload_timeout_sec=float(declare('payload_timeout_sec', 300.0)),
            plan_review_timeout_sec=float(declare('plan_review_timeout_sec', 45.0)),
            bt_timeout_sec=float(declare('bt_timeout_sec', 120.0)),
            spin_period_sec=float(declare('spin_period_sec', 0.1)),
            transcript_directory=transcript_dir,
            known_trees=declare('known_trees', known_trees_default) or known_trees_default,
            tree_metadata_file=declare(
                'tree_metadata_file', default_tree_metadata_file()
            ),
            system_description_file=declare('system_description_file', ''),
            plan_review_max_refinements=int(declare('plan_review_max_refinements', 1)),
        )

    # endregion

    def _announce_startup(self) -> None:
        self.get_logger().info(
            f"MissionCoordinatorNode ready (demo_mode={self.params.demo_mode}, mission action: {self.params.mission_action_name})"
        )
        self._log_debug(
            f'Control services: status={self.params.status_service}, control={self.params.control_service}, '
            f'operator_primary={self._operator_service_name}, '
            f'operator_alias={self.params.operator_decision_service}'
        )
        self._set_lifecycle_state(self.STATE_IDLE)
        self._publish_status('Mission coordinator initialized.')
        self._publish_active_subtree('idle')
        self._clear_pending_plan()

    def _build_operator_service_name(self, base_name: str) -> str:
        base = (base_name or '/mission_coordinator/operator_decision').strip()
        if not base:
            base = '/mission_coordinator/operator_decision'
        base = base.rstrip('/')
        # Include PID so duplicate launches don't contend on one operator service endpoint.
        return f'{base}/{self.get_name()}_{os.getpid()}'

    def _publish_status(self, text: str) -> None:
        with self._state_lock:
            self._status_snapshot = text
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self._log_debug(f'Status update: {text}')

    def _publish_active_subtree(self, subtree: str) -> None:
        with self._state_lock:
            self._active_subtree_snapshot = subtree
        msg = String()
        msg.data = subtree
        self.subtree_pub.publish(msg)

    def _publish_pending_plan(self, plan: dict) -> None:
        with self._state_lock:
            self._pending_plan_snapshot = dict(plan)
        msg = String()
        msg.data = json.dumps(plan, ensure_ascii=False)
        self.pending_plan_pub.publish(msg)
        self._log_debug(f'Published pending plan for session={plan.get("session_id", "")}')

    def _clear_pending_plan(self) -> None:
        with self._state_lock:
            self._pending_plan_snapshot = {}
        msg = String()
        msg.data = '{}'
        self.pending_plan_pub.publish(msg)
        self._log_debug('Cleared pending plan.')

    def _set_lifecycle_state(self, state: str) -> None:
        with self._state_lock:
            self._lifecycle_state = state
        self._log_debug(f'Lifecycle state -> {state}')

    def _set_last_result(self, payload: Dict[str, Any]) -> None:
        with self._state_lock:
            self._last_result_snapshot = dict(payload)

    def _clear_active_session(self) -> None:
        with self._state_lock:
            session_id = self._active_session_id
            self._active_session_id = ''
            self._active_bt_goal_handle = None
            self._abort_requested_session = ''
            self._inflight_cancel = None
        if session_id:
            self._operator_feedback.pop(session_id, None)
            self._refinement_history.pop(session_id, None)

    def _snapshot_state(self) -> Dict[str, Any]:
        with self._state_lock:
            return {
                'active_session_id': self._active_session_id,
                'lifecycle_state': self._lifecycle_state,
                'status_text': self._status_snapshot,
                'active_subtree': self._active_subtree_snapshot,
                'pending_plan': dict(self._pending_plan_snapshot),
                'last_result': dict(self._last_result_snapshot),
            }

    @staticmethod
    def _normalize_session_id(raw_session_id: str) -> str:
        normalized = (raw_session_id or '').strip()
        return normalized or 'unknown'

    @staticmethod
    def _goal_context(goal: MissionCommand.Goal) -> Dict[str, Any]:
        try:
            parsed = json.loads(goal.context_json or '{}')
        except Exception:
            return {}
        return parsed if isinstance(parsed, dict) else {}

    @classmethod
    def _evaluation_context(cls, goal: MissionCommand.Goal) -> Optional[Dict[str, Any]]:
        goal_context = cls._goal_context(goal)
        if goal_context.get('evaluation_mode') is not True:
            return None
        context = goal_context.get('evaluation_context')
        return context if isinstance(context, dict) else None

    @classmethod
    def _mission_reasoner_context_json(cls, goal: MissionCommand.Goal) -> str:
        context = cls._evaluation_context(goal)
        if context is None:
            return goal.context_json or ''
        return json.dumps(context, ensure_ascii=False)

    def _noop_spin_tick(self) -> None:
        """Placeholder timer callback to keep executor ticking."""
        pass

    def _handle_status_query(
        self, request: GetMissionState.Request, response: GetMissionState.Response
    ) -> GetMissionState.Response:
        snapshot = self._snapshot_state()
        requested_session = self._normalize_session_id(request.session_id)
        active_session = str(snapshot.get('active_session_id', '') or '')
        response.ok = not active_session or requested_session in {'unknown', active_session}
        response.active_session_id = active_session
        response.lifecycle_state = str(snapshot.get('lifecycle_state', self.STATE_IDLE))
        response.status_text = str(snapshot.get('status_text', ''))
        response.active_subtree = str(snapshot.get('active_subtree', ''))
        response.pending_plan_json = json.dumps(snapshot.get('pending_plan', {}), ensure_ascii=False)
        response.last_result_json = json.dumps(snapshot.get('last_result', {}), ensure_ascii=False)
        return response

    def _handle_mission_control(
        self, request: MissionControl.Request, response: MissionControl.Response
    ) -> MissionControl.Response:
        session_id = self._normalize_session_id(request.session_id)
        note = (request.note or '').strip()

        if request.command == MissionControl.Request.ABORT:
            ok, message = self._request_abort(session_id, note)
            response.accepted = ok
            response.message = message
            return response

        if request.command == MissionControl.Request.APPROVE:
            ok, message = self._apply_operator_decision(session_id, True, note)
            response.accepted = ok
            response.message = message
            return response

        if request.command == MissionControl.Request.REJECT:
            ok, message = self._apply_operator_decision(session_id, False, note)
            response.accepted = ok
            response.message = message
            return response

        response.accepted = False
        response.message = f'Unsupported mission control command: {request.command}'
        return response

    def _request_abort(self, session_id: str, note: str = '') -> tuple[bool, str]:
        with self._state_lock:
            active_session = self._active_session_id
            lifecycle_state = self._lifecycle_state
            bt_goal_handle = self._active_bt_goal_handle
            inflight_cancel = self._inflight_cancel

        if not active_session:
            return False, 'No active mission to abort.'
        if session_id not in {'unknown', active_session}:
            return False, f'Abort rejected: session {session_id} is not active.'

        with self._state_lock:
            self._abort_requested_session = active_session
        if note:
            self._operator_feedback[active_session] = note

        # If waiting for approval, complete it as a rejection immediately.
        if lifecycle_state == self.STATE_WAITING_APPROVAL:
            ok, message = self._apply_operator_decision(
                active_session, False, note or 'Abort requested.'
            )
            if ok:
                return True, f'Abort applied during approval wait (session={active_session}).'
            return False, message

        if bt_goal_handle is not None:
            bt_goal_handle.cancel_goal_async()
            self._publish_status(f'Abort requested for session={active_session}.')
            return True, f'Abort requested for session={active_session}.'

        if inflight_cancel is not None:
            inflight_cancel()
            self._publish_status(f'Abort requested for session={active_session}.')
            return True, f'Abort requested for session={active_session}.'

        self._publish_status(f'Abort queued for session={active_session}.')
        return True, f'Abort queued for session={active_session}.'

    def _apply_operator_decision(
        self, session_id: str, approve: bool, feedback: str = ''
    ) -> tuple[bool, str]:
        target_session = session_id
        if target_session == 'unknown':
            with self._state_lock:
                pending_sessions = list(self._pending_decisions.keys())
            if len(pending_sessions) == 1:
                target_session = pending_sessions[0]
            elif pending_sessions:
                return False, 'Multiple pending plans exist; provide a session_id.'

        future = self._pending_decisions.get(target_session)
        if future is None or future.done():
            return False, f'No pending plan for session {target_session}.'

        self._operator_feedback[target_session] = (feedback or '').strip()
        future.set_result(bool(approve))
        decision_text = 'approved' if approve else 'rejected'
        self._publish_status(
            f'Execution {decision_text} by operator (session={target_session}).'
        )
        return True, f'Execution {decision_text} by operator.'

    # region Action server callbacks
    def _goal_callback(self, goal_request: MissionCommand.Goal) -> GoalResponse:
        requested_session = self._normalize_session_id(goal_request.session_id)
        with self._state_lock:
            active_session = self._active_session_id
            if active_session:
                self.get_logger().warning(
                    f'Rejecting mission goal for session={requested_session}: '
                    f'session {active_session} is still active.'
                )
                return GoalResponse.REJECT
            self._active_session_id = requested_session
        self.get_logger().info(
            f'Received mission goal (session={requested_session})'
        )
        self._set_lifecycle_state(self.STATE_VALIDATING_MISSION)
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info('Cancel request received.')
        self._request_abort(
            self._normalize_session_id(goal_handle.request.session_id),
            'MissionCommand cancel requested.',
        )
        return CancelResponse.ACCEPT

    async def _execute_mission(self, goal_handle) -> MissionCommand.Result:
        goal: MissionCommand.Goal = goal_handle.request
        session_id = self._normalize_session_id(goal.session_id)
        if goal.session_id != session_id:
            goal.session_id = session_id
        feedback = MissionCommand.Feedback()
        result = MissionCommand.Result()
        selected_tree = ''
        payload_response = None
        aborted = False
        self._planning_trace = {}

        try:
            self._set_lifecycle_state(self.STATE_VALIDATING_MISSION)
            self._publish_status(f"Received mission: {goal.command}")
            self._publish_active_subtree('validating_mission')
            self._log_debug(f'Mission goal received: "{goal.command}" (session={session_id})')

            if self.params.demo_mode:
                feedback.stage = 'DEMO'
                feedback.detail = (
                    'MissionCoordinatorNode is running in demo mode; no external calls executed.'
                )
                goal_handle.publish_feedback(feedback)
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.accepted = False
                    result.outcome_message = 'Mission canceled before execution.'
                    self._set_lifecycle_state(self.STATE_CANCELED)
                    return result
                goal_handle.succeed()
                result.accepted = True
                result.outcome_message = 'Demo mission acknowledged.'
                self._set_lifecycle_state(self.STATE_SUCCEEDED)
                return result

            candidate_trees = await self._validate_mission(goal)
            if self._abort_requested(session_id, goal_handle):
                return self._finish_aborted(goal_handle, result)
            if candidate_trees is None:
                goal_handle.succeed()
                self._set_lifecycle_state(self.STATE_FAILED)
                result.accepted = False
                result.outcome_message = self._status_snapshot
                return result

            self._set_lifecycle_state(self.STATE_SELECTING_TREE)
            self._publish_active_subtree('selecting_tree')
            selected_tree = await self._select_behavior_tree(goal, candidate_trees)
            if self._abort_requested(session_id, goal_handle):
                return self._finish_aborted(goal_handle, result)
            if not selected_tree:
                goal_handle.succeed()
                self._set_lifecycle_state(self.STATE_FAILED)
                self._publish_status('No suitable behavior tree found.')
                result.accepted = False
                result.outcome_message = 'LLM did not provide a valid behavior tree.'
                return result

            self._publish_active_subtree(selected_tree)
            self._set_lifecycle_state(self.STATE_GATHERING_CONTEXT)
            self._publish_status(f'Gathering context for {selected_tree}.')
            gather_result = await self._gather_context(selected_tree, goal)
            if self._abort_requested(session_id, goal_handle):
                return self._finish_aborted(goal_handle, result)
            if not gather_result or not gather_result.success:
                goal_handle.succeed()
                self._set_lifecycle_state(self.STATE_FAILED)
                result.accepted = False
                reason = (
                    gather_result.message if gather_result else 'result unavailable'
                )
                result.outcome_message = f'Context gather failed: {reason}'
                self._publish_status(result.outcome_message)
                return result

            self._set_lifecycle_state(self.STATE_BUILDING_PAYLOAD)
            self._publish_status(f'Building payload for {selected_tree}.')
            payload_response = await self._create_payload(selected_tree, goal, gather_result)
            if self._abort_requested(session_id, goal_handle):
                return self._finish_aborted(goal_handle, result)
            if payload_response is None:
                goal_handle.succeed()
                self._set_lifecycle_state(self.STATE_FAILED)
                result.accepted = False
                result.outcome_message = 'CreatePayload failed.'
                self._publish_status(result.outcome_message)
                return result

            self._publish_active_subtree(selected_tree)
            refinement_iteration = 0
            plan_review = await self._review_plan(
                selected_tree,
                goal,
                gather_result,
                payload_response,
                operator_feedback=self._operator_feedback.get(session_id, ''),
            )
            if self._abort_requested(session_id, goal_handle):
                return self._finish_aborted(goal_handle, result)
            auto_review_refinements = 0
            while (
                self._plan_review_status(plan_review) == 'reject'
                and auto_review_refinements < self.params.plan_review_max_refinements
            ):
                auto_review_refinements += 1
                refinement_iteration += 1
                feedback_text = self._review_feedback_for_refinement(plan_review)
                self._publish_status(
                    'Plan reviewer rejected the generated payload; '
                    f'auto-refining once (iteration={auto_review_refinements}).'
                )
                refined = await self._refine_rejected_plan(
                    selected_tree,
                    goal,
                    gather_result,
                    feedback_text,
                    refinement_iteration,
                    payload_response,
                )
                if refined is None:
                    break
                gather_result, payload_response = refined
                plan_review = await self._review_plan(
                    selected_tree,
                    goal,
                    gather_result,
                    payload_response,
                    operator_feedback=feedback_text,
                )
            if self._abort_requested(session_id, goal_handle):
                return self._finish_aborted(goal_handle, result)

            if self._route_is_blocked(payload_response, plan_review):
                return self._finish_blocked(
                    goal_handle, result, payload_response, plan_review
                )

            while (
                self._requires_operator_accept(goal)
                or self._plan_review_requires_operator(plan_review)
            ):
                self._set_lifecycle_state(self.STATE_WAITING_APPROVAL)
                plan = self._build_pending_plan(
                    selected_tree,
                    goal,
                    gather_result,
                    payload_response,
                    operator_feedback=self._operator_feedback.get(session_id, ''),
                    refinement_iteration=refinement_iteration,
                    plan_review=plan_review,
                )
                self._publish_pending_plan(plan)
                should_execute = await self._await_operator_decision(
                    str(plan['session_id']), selected_tree
                )
                if should_execute:
                    break

                if self._abort_requested(session_id, goal_handle):
                    return self._finish_aborted(goal_handle, result)

                feedback_text = (self._operator_feedback.get(session_id, '') or '').strip()
                if not feedback_text:
                    goal_handle.succeed()
                    self._set_lifecycle_state(self.STATE_CANCELED)
                    result.accepted = False
                    result.outcome_message = 'Mission canceled by operator.'
                    self._publish_status(result.outcome_message)
                    return result

                refinement_iteration += 1
                refined = await self._refine_rejected_plan(
                    selected_tree,
                    goal,
                    gather_result,
                    feedback_text,
                    refinement_iteration,
                    payload_response,
                )
                if self._abort_requested(session_id, goal_handle):
                    return self._finish_aborted(goal_handle, result)
                if refined is None:
                    goal_handle.succeed()
                    self._set_lifecycle_state(self.STATE_FAILED)
                    result.accepted = False
                    result.outcome_message = (
                        'Unable to refine the rejected plan with operator feedback.'
                    )
                    self._publish_status(result.outcome_message)
                    return result
                gather_result, payload_response = refined
                plan_review = await self._review_plan(
                    selected_tree,
                    goal,
                    gather_result,
                    payload_response,
                    operator_feedback=feedback_text,
                )
                if self._abort_requested(session_id, goal_handle):
                    return self._finish_aborted(goal_handle, result)
                # Hard guards apply to operator-refined plans too, never only once.
                if self._route_is_blocked(payload_response, plan_review):
                    return self._finish_blocked(
                        goal_handle, result, payload_response, plan_review
                    )

            self._set_lifecycle_state(self.STATE_EXECUTING)
            self._log_debug(f'Selected tree {selected_tree}, dispatching to BT executor.')
            node_status, executor_message, aborted = await self._execute_behavior_tree(
                selected_tree, goal, payload_response.payload_json
            )

            if aborted and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.succeed()
            success = node_status == NodeStatus.SUCCESS and not aborted
            result.accepted = success
            result.outcome_message = executor_message
            if aborted:
                self._set_lifecycle_state(self.STATE_CANCELED)
                self._publish_status(f'Behavior tree {selected_tree} aborted by operator.')
            elif success:
                self._set_lifecycle_state(self.STATE_SUCCEEDED)
                self._publish_status(f'Behavior tree {selected_tree} completed successfully.')
            else:
                self._set_lifecycle_state(self.STATE_FAILED)
                self._publish_status(
                    f'Behavior tree {selected_tree} finished with status {node_status}.'
                )
            return result
        except Exception as exc:
            self.get_logger().error(f'Unhandled mission execution error: {exc}')
            goal_handle.abort()
            result.accepted = False
            result.outcome_message = f'Mission coordinator error: {exc}'
            self._set_lifecycle_state(self.STATE_FAILED)
            self._publish_status(result.outcome_message)
            return result
        finally:
            self._set_last_result(
                {
                    'session_id': session_id,
                    'accepted': bool(result.accepted),
                    'outcome_message': result.outcome_message,
                    'lifecycle_state': self._snapshot_state().get('lifecycle_state', ''),
                }
            )
            self._clear_pending_plan()
            self._clear_active_session()
            self._set_lifecycle_state(self.STATE_IDLE)
            self._publish_active_subtree('idle')

    def _abort_requested(self, session_id: str, goal_handle=None) -> bool:
        if goal_handle is not None and goal_handle.is_cancel_requested:
            return True
        with self._state_lock:
            return self._abort_requested_session == session_id

    def _finish_aborted(self, goal_handle, result) -> MissionCommand.Result:
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        self._set_lifecycle_state(self.STATE_CANCELED)
        result.accepted = False
        result.outcome_message = 'Mission aborted by operator.'
        self._publish_status(result.outcome_message)
        return result

    def _finish_blocked(
        self, goal_handle, result, payload, plan_review
    ) -> MissionCommand.Result:
        goal_handle.succeed()
        self._set_lifecycle_state(self.STATE_FAILED)
        result.accepted = False
        result.outcome_message = self._blocked_route_message(payload, plan_review)
        self._publish_status(result.outcome_message)
        return result

    def _track_inflight(self, cancel) -> None:
        """Register how to cancel the awaited call; cancel at once if abort is pending."""
        with self._state_lock:
            self._inflight_cancel = cancel
            abort_pending = bool(self._abort_requested_session)
        if abort_pending:
            cancel()

    def _clear_inflight(self) -> None:
        with self._state_lock:
            self._inflight_cancel = None

    # endregion

    def _parse_tree_catalog(self, entries) -> list[Tuple[str, str]]:
        catalog = []
        if isinstance(entries, list):
            for entry in entries:
                if isinstance(entry, str):
                    if '::' in entry:
                        tree_id, desc = entry.split('::', 1)
                    else:
                        tree_id, desc = entry, ''
                    tree_id = tree_id.strip()
                    if tree_id:
                        catalog.append((tree_id, desc.strip()))
        if not catalog:
            catalog = [
                tuple(entry.split('::', 1))
                for entry in DEFAULT_KNOWN_TREE_ENTRIES
            ]
        self._log_debug(f'Parsed tree catalog: {catalog}')
        return catalog

    def _load_tree_metadata(self, metadata_file: str) -> Dict[str, dict]:
        """Load tree metadata from YAML file."""
        metadata = {}
        
        if not metadata_file:
            self._log_debug('No tree_metadata_file specified, using empty metadata.')
            return metadata
        
        metadata_path = Path(metadata_file).expanduser()
        if not metadata_path.exists():
            self.get_logger().warn(f'Tree metadata file not found: {metadata_path}')
            return metadata
        
        try:
            with open(metadata_path, 'r') as f:
                data = yaml.safe_load(f)
            
            if data and 'trees' in data:
                for tree in data['trees']:
                    tree_id = tree.get('id')
                    if tree_id:
                        metadata[tree_id] = {
                            'description': tree.get('description', ''),
                            'context_requirements': tree.get('context_requirements', []),
                            'blackboard_contract': tree.get('blackboard_contract', {}),
                            'mission_intents': tree.get('mission_intents', []),
                            'required_capabilities': tree.get('required_capabilities', []),
                            'unsupported_requirements': tree.get(
                                'unsupported_requirements', []
                            ),
                            'selection_constraints': tree.get(
                                'selection_constraints', {}
                            ),
                        }
            
            self.get_logger().info(f'Loaded metadata for {len(metadata)} trees from {metadata_path}')
            
        except Exception as e:
            self.get_logger().error(f'Failed to load tree metadata: {e}')
        
        return metadata

    def _build_reasoner_tree_catalog_json(self) -> str:
        trees = []
        for tree_id, description in self._tree_catalog:
            metadata = self._tree_metadata.get(tree_id, {})
            trees.append(
                {
                    'id': tree_id,
                    'description': metadata.get('description') or description,
                    'mission_intents': metadata.get('mission_intents', []),
                    'required_capabilities': metadata.get('required_capabilities', []),
                    'unsupported_requirements': metadata.get(
                        'unsupported_requirements', []
                    ),
                    'selection_constraints': metadata.get('selection_constraints', {}),
                }
            )
        return json.dumps({'trees': trees}, ensure_ascii=False)

    async def _validate_mission(
        self, goal: MissionCommand.Goal
    ) -> Optional[List[str]]:
        if not self.params.enable_mission_reasoner:
            return [tree_id for tree_id, _ in self._tree_catalog]
        self._publish_status('Validating mission against robot capabilities.')
        if not self._wait_for_service(
            self._mission_reasoner_client, self.params.mission_reasoner_service
        ):
            message = 'Mission reasoner unavailable; refusing mission before selection.'
            self.get_logger().warn(message)
            self._publish_status(message)
            return None
        request = ValidateMission.Request()
        request.session_id = goal.session_id or 'unknown'
        request.user_command = goal.command or ''
        request.context_json = self._mission_reasoner_context_json(goal)
        request.tree_catalog_json = self._build_reasoner_tree_catalog_json()
        try:
            response = await self._call_service_with_timeout(
                self._mission_reasoner_client,
                request,
                self.params.llm_timeout_sec,
            )
        except TimeoutError:
            message = (
                f'Mission reasoner timed out after {self.params.llm_timeout_sec:.1f}s; '
                'refusing mission before selection.'
            )
            self.get_logger().warn(message)
            self._publish_status(message)
            return None
        if response is None:
            message = 'Mission reasoner returned no response.'
            self._publish_status(message)
            return None
        self._planning_trace['mission_reasoner'] = {
            'status_code': int(response.status_code),
            'message': response.message,
            'clarification_question': response.clarification_question,
            'reasoning': self._parse_reasoning_json(response.reasoning_json),
            'matched_capabilities': list(response.matched_capabilities),
            'missing_capabilities': list(response.missing_capabilities),
            'candidate_trees': list(response.candidate_trees),
        }
        self._write_evaluation_decision(
            request.session_id, int(response.status_code), response
        )
        if response.status_code == response.ACCEPT:
            candidates = list(response.candidate_trees)
            if not candidates:
                candidates = [tree_id for tree_id, _ in self._tree_catalog]
            self._publish_status(response.message or 'Mission capability check passed.')
            self.get_logger().info(
                'Mission reasoner accepted mission '
                f'(session={request.session_id}, candidates={candidates}, '
                f'matched={list(response.matched_capabilities)})'
            )
            self._log_debug(
                f'Mission reasoner accepted mission; candidates={candidates}, '
                f'matched={list(response.matched_capabilities)}'
            )
            return candidates
        if response.status_code == response.CLARIFY:
            message = response.clarification_question or response.message
            self._publish_status(message)
            self._log_debug(f'Mission reasoner requested clarification: {message}')
            return None
        if response.status_code == response.REFUSE:
            message = self._format_reasoner_rejection(response)
            self._publish_status(message)
            self._log_debug(
                f'Mission reasoner refused mission; missing={list(response.missing_capabilities)}'
            )
            return None
        message = response.message or 'Mission reasoner failed to validate mission.'
        self._publish_status(message)
        return None

    def _write_evaluation_decision(
        self, session_id: str, status_code: int, response: ValidateMission.Response
    ) -> None:
        """Record the admission decision for offline scoring in evaluation mode."""
        evidence_root = os.environ.get('GENERALIST_BT_EVIDENCE_ROOT', '').strip()
        if not evidence_root or not session_id or '/' in session_id:
            return
        decision = {
            response.ACCEPT: 'accept',
            response.CLARIFY: 'clarify',
            response.REFUSE: 'refuse',
        }.get(status_code, 'error')
        record = {
            'session_id': session_id,
            'decision': decision,
            'status_code': status_code,
            'message': response.message,
            'clarification_question': response.clarification_question,
            'matched_capabilities': list(response.matched_capabilities),
            'missing_capabilities': list(response.missing_capabilities),
            'candidate_trees': list(response.candidate_trees),
            'reasoning': self._parse_reasoning_json(response.reasoning_json),
        }
        directory = Path(evidence_root).expanduser() / session_id
        try:
            directory.mkdir(parents=True, exist_ok=True)
            (directory / 'mission_decision.json').write_text(
                json.dumps(record, indent=2, ensure_ascii=False) + '\n',
                encoding='utf-8',
            )
        except OSError as exc:
            self.get_logger().warn(f'Could not write evaluation decision: {exc}')

    def _format_reasoner_rejection(self, response: ValidateMission.Response) -> str:
        base_message = response.message or 'Mission refused by capability reasoner.'
        reasoning = self._parse_reasoning_json(response.reasoning_json)
        llm_requirements = reasoning.get('llm_requirements', {})
        if not isinstance(llm_requirements, dict):
            llm_requirements = {}

        requested = self._string_list(
            reasoning.get('requested_capabilities')
            or llm_requirements.get('required_capabilities')
        )
        matched = self._string_list(response.matched_capabilities)
        missing = self._string_list(response.missing_capabilities)
        candidates = self._string_list(response.candidate_trees)
        available = self._string_list(reasoning.get('available_trees'))
        mission_intents = self._string_list(llm_requirements.get('mission_intents'))
        ambiguities = self._string_list(llm_requirements.get('ambiguities'))
        unsupported_notes = self._string_list(reasoning.get('unsupported_explanations'))

        lines = [base_message, '', 'Reasoner details:']
        if requested:
            lines.append(f"- Required capabilities: {', '.join(requested)}")
        if matched:
            lines.append(f"- Capabilities matched by the robot: {', '.join(matched)}")
        if missing:
            lines.append(
                "- Capabilities blocking a catalogue match: "
                f"{', '.join(missing)}"
            )
        lines.append(
            "- Candidate behavior trees: "
            f"{', '.join(candidates) if candidates else 'none'}"
        )
        if available:
            lines.append(f"- Available behavior trees checked: {', '.join(available)}")
        if mission_intents:
            lines.append(f"- Mission intents inferred: {', '.join(mission_intents)}")
        if ambiguities:
            lines.append(f"- Ambiguities: {'; '.join(ambiguities)}")
        constraints = llm_requirements.get('constraints')
        if isinstance(constraints, dict) and constraints:
            constraint_text = ', '.join(
                f'{key}={value}'
                for key, value in sorted(constraints.items())
                if value is not None
            )
            if constraint_text:
                lines.append(f"- Constraints inferred: {constraint_text}")
        if unsupported_notes:
            lines.append(f"- Unsupported capability notes: {' '.join(unsupported_notes)}")

        return '\n'.join(lines)

    @staticmethod
    def _parse_reasoning_json(reasoning_json: str) -> Dict[str, Any]:
        if not reasoning_json:
            return {}
        try:
            parsed = json.loads(reasoning_json)
        except Exception:
            return {}
        return parsed if isinstance(parsed, dict) else {}

    @staticmethod
    def _string_list(value) -> List[str]:
        if value is None:
            return []
        if isinstance(value, str):
            return [value] if value else []
        if isinstance(value, (list, tuple, set)):
            return [str(item) for item in value if str(item)]
        return []

    async def _select_behavior_tree(
        self,
        goal: MissionCommand.Goal,
        candidate_tree_ids: Optional[List[str]] = None,
    ) -> Optional[str]:
        if not self._tree_catalog:
            self._log_debug('Tree catalog empty, cannot select behavior.')
            return None
        allowed = set(candidate_tree_ids or [])
        catalog = [
            (tree_id, description)
            for tree_id, description in self._tree_catalog
            if not allowed or tree_id in allowed
        ]
        if not catalog:
            self._log_debug('Mission reasoner left no candidate trees for selection.')
            return None
        if len(catalog) == 1:
            selected_tree = catalog[0][0]
            self._planning_trace['tree_selection'] = {
                'mode': 'single_reasoner_candidate',
                'candidate_trees': [selected_tree],
                'selected_tree': selected_tree,
            }
            self.get_logger().info(
                'Skipping SelectBehaviorTree service because mission reasoner '
                f'returned one candidate: {selected_tree}'
            )
            return selected_tree
        self.get_logger().info(
            'Calling SelectBehaviorTree service '
            f'with candidates={[tree_id for tree_id, _ in catalog]}'
        )
        self._log_debug('Waiting for SelectBehaviorTree service...')
        if not self._wait_for_service(self._select_tree_client, self.params.llm_select_service):
            return None
        request = SelectBehaviorTree.Request()
        request.session_id = goal.session_id or 'unknown'
        request.user_command = goal.command
        request.available_trees = [tree_id for tree_id, _ in catalog]
        request.tree_descriptions = [desc for _, desc in catalog]
        request.context_snapshot = self._mission_reasoner_context_json(goal)
        self._log_debug(f'Calling selection service for session={request.session_id}')
        try:
            response = await self._call_service_with_timeout(
                self._select_tree_client,
                request,
                self.params.selection_timeout_sec,
            )
        except TimeoutError:
            fallback = self._fallback_select_behavior_tree(goal.command, catalog)
            self._planning_trace['tree_selection'] = {
                'mode': 'timeout_fallback',
                'candidate_trees': [tree_id for tree_id, _ in catalog],
                'selected_tree': fallback,
            }
            self.get_logger().warn(
                'SelectBehaviorTree timed out '
                f'after {self.params.selection_timeout_sec:.1f}s; '
                f'using fallback tree {fallback}'
            )
            return fallback
        if not response or response.status_code != 0:
            self._planning_trace['tree_selection'] = {
                'mode': 'service_no_match',
                'candidate_trees': [tree_id for tree_id, _ in catalog],
                'status_code': getattr(response, 'status_code', None),
                'reason': getattr(response, 'reason', ''),
            }
            self.get_logger().warn('SelectBehaviorTree returned no match.')
            if response:
                self._log_debug(f'Select service response: status={response.status_code}, reason="{response.reason}"')
            return None
        self._planning_trace['tree_selection'] = {
            'mode': 'llm',
            'candidate_trees': [tree_id for tree_id, _ in catalog],
            'selected_tree': response.selected_tree,
            'confidence': response.confidence,
            'reason': response.reason,
        }
        self._log_debug(
            f'Selection response -> tree={response.selected_tree}, confidence={response.confidence}, reason="{response.reason}"'
        )
        return response.selected_tree

    def _fallback_select_behavior_tree(
        self,
        command: str,
        catalog: List[Tuple[str, str]],
    ) -> Optional[str]:
        if not catalog:
            return None
        command_lower = (command or '').lower()
        command_tokens = {
            token for token in command_lower.replace('_', ' ').split()
            if len(token) > 2
        }
        geographic_route = any(
            keyword in command_lower
            for keyword in (
                'gps',
                'latitude',
                'longitude',
                'lat/lon',
                'geographic',
                'openstreetmap',
                'osm',
                'hollerner',
                'lake',
            )
        )

        best_tree = catalog[0][0]
        best_score = -1
        for tree_id, description in catalog:
            haystack = f'{tree_id} {description}'.lower()
            haystack_tokens = set(haystack.replace('_', ' ').split())
            score = len(command_tokens & haystack_tokens)
            if any(word in command_lower for word in ('temperature', 'temp', 'thermal')):
                score += 5 if 'temperature' in haystack else 0
            if any(word in command_lower for word in ('photo', 'picture', 'image', 'rgb', 'camera')):
                score += 5 if any(word in haystack for word in ('photo', 'photograph', 'image', 'rgb')) else 0
            if any(word in command_lower for word in ('explore', 'survey', 'area', 'search')):
                score += 5 if 'explore' in haystack else 0
            if geographic_route:
                score += 8 if 'gps' in haystack or 'geographic' in haystack else 0
            if score > best_score:
                best_tree = tree_id
                best_score = score
        return best_tree

    def _context_requirements_for_tree(self, tree_id: str) -> List[str]:
        """Get context requirements from metadata."""
        if tree_id in self._tree_metadata:
            return self._tree_metadata[tree_id].get('context_requirements', [])
        return []

    def _subtree_contract_for_tree(self, tree_id: str) -> str:
        """Get blackboard contract from metadata as JSON string."""
        if tree_id in self._tree_metadata:
            contract = self._tree_metadata[tree_id].get('blackboard_contract', {})
            return json.dumps(contract, ensure_ascii=False)
        return '{}'

    def _build_context_gather_hint(
        self,
        tree_id: str,
        goal: MissionCommand.Goal,
        operator_feedback: str = '',
        prior_payload_json: str = '',
        prior_reasoning: str = '',
        refinement_history: Optional[List[Dict[str, Any]]] = None,
    ) -> str:
        raw_context = (goal.context_json or '').strip()
        hint_payload: Dict[str, Any] = {}
        if raw_context:
            try:
                parsed_context = json.loads(raw_context)
            except Exception:
                hint_payload['original_goal_context'] = raw_context
            else:
                if isinstance(parsed_context, dict):
                    hint_payload.update(parsed_context)
                else:
                    hint_payload['original_goal_context'] = parsed_context

        hint_payload['MISSION_REQUEST'] = self._mission_request_hint(tree_id, goal)
        if operator_feedback:
            hint_payload['MISSION_REFINEMENT'] = {
                'requested': True,
                'operator_feedback': operator_feedback,
                'prior_reasoning': prior_reasoning,
                'prior_payload_json': prior_payload_json,
                'history': list(refinement_history or []),
                'prompt': self._compose_payload_user_command(
                    goal.command,
                    operator_feedback,
                    prior_payload_json=prior_payload_json,
                    prior_reasoning=prior_reasoning,
                    refinement_history=refinement_history,
                ),
            }
        return json.dumps(hint_payload, ensure_ascii=False)

    @staticmethod
    def _mission_request_hint(tree_id: str, goal: MissionCommand.Goal) -> Dict[str, Any]:
        return {
            'session_id': goal.session_id or 'unknown',
            'subtree_id': tree_id,
            'mission_text': goal.command or '',
        }

    def _compose_payload_user_command(
        self,
        mission_text: str,
        operator_feedback: str = '',
        prior_payload_json: str = '',
        prior_reasoning: str = '',
        refinement_history: Optional[List[Dict[str, Any]]] = None,
    ) -> str:
        command = (mission_text or '').strip()
        feedback = (operator_feedback or '').strip()
        history = list(refinement_history or [])
        if not feedback and not prior_payload_json and not prior_reasoning and not history:
            return command
        sections = [command]
        if feedback:
            sections.extend(
                [
                    'OPERATOR_REFINEMENT_FEEDBACK:',
                    feedback,
                ]
            )
        if prior_reasoning:
            sections.extend(
                [
                    'PRIOR_REJECTED_PLAN_REASONING:',
                    prior_reasoning,
                ]
            )
        if prior_payload_json:
            sections.extend(
                [
                    'PRIOR_REJECTED_PAYLOAD_JSON:',
                    prior_payload_json,
                ]
            )
        if history:
            sections.extend(
                [
                    'SESSION_REFINEMENT_HISTORY_JSON:',
                    json.dumps(history, ensure_ascii=False, indent=2),
                ]
            )
        sections.append(
            'Refine the mission payload to address the rejected plan details above.'
        )
        return '\n\n'.join(section for section in sections if section)

    async def _gather_context(
        self,
        tree_id: str,
        goal: MissionCommand.Goal,
        operator_feedback: str = '',
        prior_payload_json: str = '',
        prior_reasoning: str = '',
        refinement_history: Optional[List[Dict[str, Any]]] = None,
    ):
        evaluation_context = self._evaluation_context(goal)
        if evaluation_context is not None:
            goal_context = self._goal_context(goal)
            attachments = goal_context.get('evaluation_attachment_uris', [])
            result = GatherContext.Result()
            result.success = True
            # Mirror the live context gatherer, which embeds the geo_hint as REQUEST_HINTS.
            replayed_context = dict(evaluation_context)
            replayed_context['REQUEST_HINTS'] = {
                'MISSION_REQUEST': self._mission_request_hint(tree_id, goal)
            }
            result.context_json = json.dumps(replayed_context, ensure_ascii=False)
            result.attachment_uris = (
                [str(uri) for uri in attachments]
                if isinstance(attachments, list)
                else []
            )
            result.message = 'Replayed frozen evaluation context.'
            self.get_logger().info(
                f'Replayed evaluation context (session={goal.session_id or "unknown"}, '
                f'subtree={tree_id}, context_bytes={len(result.context_json)}, '
                f'attachments={len(result.attachment_uris)})'
            )
            return result

        if not self._wait_for_action(
            self._context_gather_client, self.params.context_gather_action
        ):
            return None
        gather_goal = GatherContext.Goal()
        gather_goal.session_id = goal.session_id or 'unknown'
        gather_goal.subtree_id = tree_id
        gather_goal.context_requirements = self._context_requirements_for_tree(tree_id)
        gather_goal.timeout_sec = float(self.params.gather_timeout_sec)
        gather_goal.geo_hint = self._build_context_gather_hint(
            tree_id,
            goal,
            operator_feedback,
            prior_payload_json=prior_payload_json,
            prior_reasoning=prior_reasoning,
            refinement_history=refinement_history,
        )
        req_label = ','.join(gather_goal.context_requirements) or 'none'
        self.get_logger().info(
            f'Requesting context gather (session={gather_goal.session_id}, subtree={tree_id}, '
            f'reqs=[{req_label}], timeout={gather_goal.timeout_sec:.1f}s)'
        )

        send_future = self._context_gather_client.send_goal_async(
            gather_goal, feedback_callback=self._gather_feedback
        )
        goal_handle = await send_future
        if goal_handle is None or not goal_handle.accepted:
            self._publish_status('Context gatherer rejected the goal.')
            return None
        result_future = goal_handle.get_result_async()

        def _cancel_gather():
            goal_handle.cancel_goal_async()
            result_future.cancel()

        self._track_inflight(_cancel_gather)
        try:
            result = await result_future
        finally:
            self._clear_inflight()
        if result is None:
            self._publish_status('Context gatherer result unavailable.')
            return None
        if result.result.success:
            context_size = len(result.result.context_json or '')
            attachments = len(result.result.attachment_uris)
            self.get_logger().info(
                f'Context gather result (session={gather_goal.session_id}, subtree={tree_id}, '
                f'success=True, context_bytes={context_size}, attachments={attachments})'
            )
            self._log_debug('Context gather success.')
        else:
            self.get_logger().warn(
                f'Context gather result (session={gather_goal.session_id}, subtree={tree_id}, '
                f'success=False, message="{result.result.message}")'
            )
            self._publish_status(f'Context gather failed: {result.result.message}')
        return result.result

    def _gather_feedback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self._publish_status(f'Context gather: {feedback.stage} {feedback.detail}')
        self._log_debug(f'Context gather feedback: {feedback.stage} {feedback.detail}')

    async def _create_payload(
        self,
        tree_id: str,
        goal: MissionCommand.Goal,
        gather_result,
        operator_feedback: str = '',
        prior_payload_json: str = '',
        prior_reasoning: str = '',
        refinement_history: Optional[List[Dict[str, Any]]] = None,
    ) -> Optional[CreatePayload.Response]:
        if not self._wait_for_service(
            self._create_payload_client, self.params.create_payload_service
        ):
            return None
        request = CreatePayload.Request()
        request.session_id = goal.session_id or 'unknown'
        request.subtree_id = tree_id
        request.user_command = self._compose_payload_user_command(
            goal.command,
            operator_feedback,
            prior_payload_json=prior_payload_json,
            prior_reasoning=prior_reasoning,
            refinement_history=refinement_history,
        )
        request.subtree_contract_json = self._subtree_contract_for_tree(tree_id)
        request.context_snapshot_json = gather_result.context_json
        request.attachment_uris = list(gather_result.attachment_uris)
        context_size = len(request.context_snapshot_json or '')
        self.get_logger().info(
            f'CreatePayload request (session={request.session_id}, subtree={tree_id}, '
            f'context_bytes={context_size}, attachments={len(request.attachment_uris)})'
        )
        self._log_debug('Calling CreatePayload service.')
        try:
            response = await self._call_service_with_timeout(
                self._create_payload_client,
                request,
                self.params.payload_timeout_sec,
            )
        except TimeoutError:
            message = (
                f'CreatePayload timed out after {self.params.payload_timeout_sec:.1f}s.'
            )
            self.get_logger().warn(message)
            self._publish_status(message)
            return None
        if response is None:
            self._publish_status('CreatePayload returned no response.')
            return None
        if response.status_code == response.RETRY and response.payload_json not in ('', '{}'):
            self._publish_status(
                'Generated GPS route needs stairway replanning; sending draft to plan reviewer.'
            )
            return response
        if response.status_code != response.SUCCESS:
            self.get_logger().warn(
                f'CreatePayload failed (session={request.session_id}, subtree={tree_id}, '
                f'status={response.status_code}): {response.reasoning}'
            )
            self._publish_status(f'CreatePayload failed: {response.reasoning}')
            return None
        payload_log = self._truncate_for_log(response.payload_json or '{}')
        reasoning_log = self._truncate_for_log(response.reasoning or '')
        self.get_logger().info(
            f'CreatePayload response (session={request.session_id}, subtree={tree_id}, '
            f'status={response.status_code}): reasoning="{reasoning_log}", payload={payload_log}'
        )
        self._log_debug(f'CreatePayload succeeded: {response.reasoning}')
        return response

    async def _review_plan(
        self,
        tree_id: str,
        goal: MissionCommand.Goal,
        gather_result,
        payload: CreatePayload.Response,
        operator_feedback: str = '',
    ) -> Optional[Dict[str, Any]]:
        if not self.params.enable_plan_review:
            return None
        if not self._wait_for_service(
            self._plan_review_client, self.params.plan_review_service
        ):
            return {
                'status': 'error',
                'summary': 'Plan review service unavailable.',
                'findings': [],
                'review_image_uri': '',
                'recommended_action': 'submit_to_operator',
            }

        request = ReviewPlan.Request()
        request.session_id = goal.session_id or 'unknown'
        request.subtree_id = tree_id
        request.user_command = goal.command or ''
        request.operator_feedback = operator_feedback or ''
        request.payload_json = payload.payload_json or '{}'
        request.context_snapshot_json = getattr(gather_result, 'context_json', '')
        request.attachment_uris = list(getattr(gather_result, 'attachment_uris', []) or [])
        request.subtree_contract_json = self._subtree_contract_for_tree(tree_id)

        self._publish_status(f'Reviewing generated plan for {tree_id}.')
        try:
            response = await self._call_service_with_timeout(
                self._plan_review_client,
                request,
                self.params.plan_review_timeout_sec,
            )
        except TimeoutError:
            self.get_logger().warn(
                f'Plan review timed out after {self.params.plan_review_timeout_sec:.1f}s.'
            )
            return {
                'status': 'error',
                'summary': 'Plan review timed out.',
                'findings': [],
                'review_image_uri': '',
                'recommended_action': 'submit_to_operator',
            }

        if response is None:
            return {
                'status': 'error',
                'summary': 'Plan review returned no response.',
                'findings': [],
                'review_image_uri': '',
                'recommended_action': 'submit_to_operator',
            }

        findings = []
        try:
            parsed_findings = json.loads(response.findings_json or '[]')
            if isinstance(parsed_findings, list):
                findings = parsed_findings
        except Exception:
            self._log_debug('Failed to parse plan review findings_json.')

        review = {
            'status': self._status_from_plan_review_response(response),
            'summary': response.summary,
            'findings': findings,
            'review_image_uri': response.review_image_uri,
            'recommended_action': response.recommended_action,
        }
        self._publish_status(
            f"Plan review {review['status']}: {review['summary']}"
        )
        return review

    @staticmethod
    def _status_from_plan_review_response(response: ReviewPlan.Response) -> str:
        if response.status_code == response.PASS:
            return 'pass'
        if response.status_code == response.WARN:
            return 'warn'
        if response.status_code == response.REJECT:
            return 'reject'
        return 'error'

    @staticmethod
    def _plan_review_status(plan_review: Optional[Dict[str, Any]]) -> str:
        if not isinstance(plan_review, dict):
            return ''
        return str(plan_review.get('status') or '').lower()

    @staticmethod
    def _guard_findings(plan_review: Optional[Dict[str, Any]]) -> List[Dict[str, Any]]:
        """Findings from deterministic validators; each carries a `guard` key."""
        return [
            finding
            for finding in ((plan_review or {}).get('findings') or [])
            if isinstance(finding, dict) and finding.get('guard')
        ]

    @classmethod
    def _route_is_blocked(
        cls,
        payload: CreatePayload.Response,
        plan_review: Optional[Dict[str, Any]],
    ) -> bool:
        return (
            payload.status_code != payload.SUCCESS
            or str((plan_review or {}).get('recommended_action') or '') == 'block'
            or bool(cls._guard_findings(plan_review))
        )

    @classmethod
    def _blocked_route_message(
        cls,
        payload: CreatePayload.Response,
        plan_review: Optional[Dict[str, Any]],
    ) -> str:
        reasons = [
            str(finding.get('description') or finding.get('guard'))
            for finding in cls._guard_findings(plan_review)
        ]
        if not reasons and payload.status_code != payload.SUCCESS:
            reasons.append(str(payload.reasoning or 'Generated payload failed validation.'))
        if not reasons:
            reasons.append(
                str((plan_review or {}).get('summary') or 'Plan reviewer blocked the plan.')
            )
        return 'Plan blocked by safety checks: ' + '; '.join(reasons)

    def _plan_review_requires_operator(
        self,
        plan_review: Optional[Dict[str, Any]],
    ) -> bool:
        status = self._plan_review_status(plan_review)
        return status in ('warn', 'reject', 'error')

    @staticmethod
    def _review_feedback_for_refinement(plan_review: Optional[Dict[str, Any]]) -> str:
        if not isinstance(plan_review, dict):
            return 'Plan reviewer rejected the payload.'
        lines = [
            'PLAN_REVIEW_REJECTION:',
            str(plan_review.get('summary') or 'Plan reviewer rejected the payload.'),
        ]
        findings = plan_review.get('findings')
        if isinstance(findings, list) and findings:
            lines.append('PLAN_REVIEW_FINDINGS_JSON:')
            lines.append(json.dumps(findings, ensure_ascii=False, indent=2))
        action = plan_review.get('recommended_action')
        if action:
            lines.extend(['PLAN_REVIEW_RECOMMENDED_ACTION:', str(action)])
        return '\n'.join(lines)

    def _requires_operator_accept(self, goal: MissionCommand.Goal) -> bool:
        if self._goal_context(goal).get('evaluation_mode') is True:
            return True
        if not self.params.require_operator_accept:
            return False
        auto_execute = False
        if goal.context_json:
            try:
                context = json.loads(goal.context_json)
                auto_execute = bool(context.get('auto_execute', False))
            except Exception:
                self._log_debug('Failed to parse context_json for auto_execute flag.')
        return not auto_execute

    def _build_pending_plan(
        self,
        tree_id: str,
        goal: MissionCommand.Goal,
        gather_result,
        payload: CreatePayload.Response,
        operator_feedback: str = '',
        refinement_iteration: int = 0,
        plan_review: Optional[Dict[str, Any]] = None,
    ) -> dict:
        return {
            'session_id': goal.session_id or 'unknown',
            'tree_id': tree_id,
            'mission': goal.command,
            'summary': payload.reasoning,
            'payload_json': payload.payload_json,
            'tool_trace_json': payload.tool_trace_json,
            'context_snapshot_json': getattr(gather_result, 'context_json', ''),
            'attachment_uris': list(getattr(gather_result, 'attachment_uris', []) or []),
            'operator_feedback': operator_feedback,
            'refinement_iteration': int(refinement_iteration),
            'plan_review': plan_review or {},
            'planning_trace': dict(getattr(self, '_planning_trace', {})),
            'operator_decision_service': self._operator_service_name,
        }

    async def _await_operator_decision(self, session_id: str, tree_id: str) -> bool:
        session_id = session_id or 'unknown'
        self._operator_feedback.pop(session_id, None)
        self._publish_status(
            f'Awaiting operator confirmation for session={session_id} (tree={tree_id}).'
        )
        self.get_logger().info(
            f'Waiting for operator decision (session={session_id}, tree={tree_id}).'
        )
        future = Future()
        self._pending_decisions[session_id] = future
        try:
            decision = await future
            self.get_logger().info(
                f'Operator decision received (session={session_id}, approve={bool(decision)}).'
            )
        finally:
            self._pending_decisions.pop(session_id, None)
            self._clear_pending_plan()
        return bool(decision)

    async def _refine_rejected_plan(
        self,
        tree_id: str,
        goal: MissionCommand.Goal,
        gather_result,
        operator_feedback: str,
        refinement_iteration: int,
        prior_payload: CreatePayload.Response,
    ) -> Optional[Tuple[Any, CreatePayload.Response]]:
        session_id = goal.session_id or 'unknown'
        prior_payload_json = prior_payload.payload_json or '{}'
        prior_reasoning = prior_payload.reasoning or ''
        history = self._append_refinement_history_entry(
            session_id,
            tree_id,
            refinement_iteration,
            operator_feedback,
            prior_payload_json,
            prior_reasoning,
        )
        self._publish_status(
            f'Refining rejected plan for session={session_id} '
            f'(iteration={refinement_iteration}) using existing context.'
        )

        if not gather_result or not gather_result.success:
            self._publish_status(
                'Refinement cannot reuse the original context.'
                if not gather_result
                else f'Refinement cannot reuse original context: {gather_result.message}'
            )
            return None

        self._set_lifecycle_state(self.STATE_BUILDING_PAYLOAD)
        payload_response = await self._create_payload(
            tree_id,
            goal,
            gather_result,
            operator_feedback=operator_feedback,
            prior_payload_json=prior_payload_json,
            prior_reasoning=prior_reasoning,
            refinement_history=history,
        )
        if payload_response is None:
            self._publish_status('Refinement payload generation failed.')
            return None

        self._publish_status(
            'Updated plan generated from operator feedback; awaiting confirmation.'
        )
        return gather_result, payload_response

    def _append_refinement_history_entry(
        self,
        session_id: str,
        tree_id: str,
        refinement_iteration: int,
        operator_feedback: str,
        prior_payload_json: str,
        prior_reasoning: str,
    ) -> List[Dict[str, Any]]:
        session_key = self._normalize_session_id(session_id)
        entry = {
            'iteration': int(refinement_iteration),
            'tree_id': tree_id,
            'operator_feedback': (operator_feedback or '').strip(),
            'prior_reasoning': (prior_reasoning or '').strip(),
            'prior_payload_json': prior_payload_json or '{}',
            'payload_waypoints': self._extract_waypoints_for_history(prior_payload_json),
        }
        history = self._refinement_history.setdefault(session_key, [])
        history.append(entry)
        return [dict(item) for item in history]

    def _extract_waypoints_for_history(self, payload_json: str) -> Any:
        if not payload_json:
            return None
        try:
            payload = json.loads(payload_json)
        except Exception:
            return None
        if not isinstance(payload, dict):
            return None
        for key in (
            'gps_waypoints',
            'waypoints',
            'route',
            'points',
            'targets',
            'goal_points',
        ):
            if key in payload:
                return payload.get(key)
        return None

    async def _execute_behavior_tree(
        self, tree_id: str, goal: MissionCommand.Goal, payload_json: str
    ) -> Tuple[int, str, bool]:
        self._log_debug('Waiting for bt_executor action server...')
        if not self._wait_for_bt_executor():
            return NodeStatus.FAILURE, 'BT executor unavailable.', False

        session_id = self._normalize_session_id(goal.session_id)
        with self._state_lock:
            if self._abort_requested_session == session_id:
                return NodeStatus.FAILURE, 'Mission aborted by operator.', True

        exec_goal = ExecuteTree.Goal()
        exec_goal.target_tree = tree_id
        exec_goal.payload = payload_json or '{}'

        send_future = self._bt_executor_client.send_goal_async(
            exec_goal, feedback_callback=self._bt_feedback
        )
        goal_handle = await send_future
        if goal_handle is None or not goal_handle.accepted:
            return NodeStatus.FAILURE, 'BT executor rejected the goal.', False
        with self._state_lock:
            self._active_bt_goal_handle = goal_handle
            abort_requested = self._abort_requested_session == session_id
        if abort_requested:
            # Abort arrived while the goal was being sent and saw no handle to cancel.
            goal_handle.cancel_goal_async()
        result_future = goal_handle.get_result_async()
        result = await result_future
        with self._state_lock:
            self._active_bt_goal_handle = None
        if result is None:
            return NodeStatus.FAILURE, 'BT executor result unavailable.', False

        aborted = bool(result.status == GoalStatus.STATUS_CANCELED)
        with self._state_lock:
            if self._abort_requested_session == session_id:
                aborted = True
        if aborted:
            return NodeStatus.FAILURE, 'Mission aborted by operator.', True

        self._log_debug(
            f'BT executor finished with status={result.result.node_status.status}, message="{result.result.return_message}"'
        )
        return result.result.node_status.status, result.result.return_message, False

    def _bt_feedback(self, feedback_msg):
        self._publish_status(f"BT feedback: {feedback_msg.feedback.message}")
        self._log_debug(f'BT feedback: {feedback_msg.feedback.message}')

    def _handle_operator_decision(
        self, request: OperatorDecision.Request, response: OperatorDecision.Response
    ) -> OperatorDecision.Response:
        ok, message = self._apply_operator_decision(
            self._normalize_session_id(request.session_id),
            bool(request.approve),
            request.feedback or '',
        )
        response.accepted = ok
        response.message = message
        return response

    def _wait_for_service(self, client, name: str) -> bool:
        for _ in range(10):
            if client.wait_for_service(timeout_sec=1.0):
                return True
            time.sleep(0.1)
        self.get_logger().warn(f'Service {name} unavailable.')
        return False

    def _wait_for_action(self, client, name: str) -> bool:
        for _ in range(10):
            if client.wait_for_server(timeout_sec=1.0):
                return True
            time.sleep(0.1)
        self.get_logger().warn(f'Action server {name} unavailable.')
        return False

    def _wait_for_bt_executor(self) -> bool:
        for _ in range(10):
            if self._bt_executor_client.wait_for_server(timeout_sec=1.0):
                return True
            time.sleep(0.1)
        self.get_logger().warn('BT executor action server unavailable.')
        return False

    async def _call_service_with_timeout(self, client, request, timeout_sec: float):
        # Await the rclpy future directly so the task sleeps until the response or the
        # one-shot timer cancels it; a cancelled future resumes the awaiting task.
        future = client.call_async(request)
        timed_out = False

        def _on_timeout():
            nonlocal timed_out
            timer.cancel()
            if not future.done():
                timed_out = True
                future.cancel()

        timer = self.create_timer(
            max(0.1, timeout_sec),
            _on_timeout,
            callback_group=self._service_callback_group,
        )
        # An abort cancels the future too; the call then returns None.
        self._track_inflight(future.cancel)
        try:
            result = await future
        finally:
            self._clear_inflight()
            timer.cancel()
            self.destroy_timer(timer)
        if timed_out:
            raise TimeoutError(f'service call timed out after {timeout_sec:.1f}s')
        return result

    @staticmethod
    def _truncate_for_log(text: str, limit: int = 1200) -> str:
        if len(text) <= limit:
            return text
        return f'{text[:limit]}...(truncated {len(text) - limit} chars)'

    def _log_debug(self, message: str) -> None:
        if self.debug_logging:
            self.get_logger().info(f'[trace] {message}')


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = MissionCoordinatorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('MissionCoordinatorNode interrupted, shutting down.')
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


__all__ = ['MissionCoordinatorNode', 'main']
