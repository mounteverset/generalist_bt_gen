import os
import json
import sys
import types
from types import SimpleNamespace


def _install_ros_stubs() -> None:
    if 'rclpy' not in sys.modules:
        sys.modules['rclpy'] = types.ModuleType('rclpy')

    if 'rclpy.node' not in sys.modules:
        node_module = types.ModuleType('rclpy.node')

        class DummyNode:
            pass

        node_module.Node = DummyNode
        sys.modules['rclpy.node'] = node_module

    if 'rclpy.parameter' not in sys.modules:
        parameter_module = types.ModuleType('rclpy.parameter')

        class DummyParameter:
            class Type:
                STRING_ARRAY = object()

        parameter_module.Parameter = DummyParameter
        sys.modules['rclpy.parameter'] = parameter_module

    if 'gen_bt_interfaces.srv' not in sys.modules:
        gen_srv_module = types.ModuleType('gen_bt_interfaces.srv')
        sys.modules['gen_bt_interfaces.srv'] = gen_srv_module
    gen_srv_module = sys.modules['gen_bt_interfaces.srv']

    class DummySrv:
        class Request:
            pass

        class Response:
            SUCCESS = 0
            RETRY = 1
            ERROR = 2

    gen_srv_module.CreatePayload = getattr(gen_srv_module, 'CreatePayload', DummySrv)
    gen_srv_module.ExtractMissionRequirements = getattr(
        gen_srv_module, 'ExtractMissionRequirements', DummySrv
    )
    gen_srv_module.PlanSubtree = getattr(gen_srv_module, 'PlanSubtree', DummySrv)
    gen_srv_module.SelectBehaviorTree = getattr(
        gen_srv_module, 'SelectBehaviorTree', DummySrv
    )


def _install_langchain_stubs() -> None:
    if 'langchain_core' not in sys.modules:
        sys.modules['langchain_core'] = types.ModuleType('langchain_core')
    if 'langchain_core.prompts' not in sys.modules:
        prompts_module = types.ModuleType('langchain_core.prompts')

        class DummyPromptTemplate:
            @staticmethod
            def from_template(template):
                return template

        prompts_module.PromptTemplate = DummyPromptTemplate
        sys.modules['langchain_core.prompts'] = prompts_module

    if 'langchain_core.messages' not in sys.modules:
        messages_module = types.ModuleType('langchain_core.messages')

        class DummyHumanMessage:
            def __init__(self, content):
                self.content = content

        class DummyAIMessage(DummyHumanMessage):
            pass

        messages_module.HumanMessage = DummyHumanMessage
        messages_module.AIMessage = DummyAIMessage
        sys.modules['langchain_core.messages'] = messages_module

    if 'langchain_core.runnables' not in sys.modules:
        runnables_module = types.ModuleType('langchain_core.runnables')

        class DummyRunnableLambda:
            def __init__(self, function):
                self.function = function

        runnables_module.RunnableLambda = DummyRunnableLambda
        sys.modules['langchain_core.runnables'] = runnables_module

    if 'langchain_google_genai' not in sys.modules:
        llm_module = types.ModuleType('langchain_google_genai')

        class DummyLLM:
            init_calls = []

            def __init__(self, *args, **kwargs):
                type(self).init_calls.append(kwargs)

        llm_module.ChatGoogleGenerativeAI = DummyLLM
        sys.modules['langchain_google_genai'] = llm_module

    if 'langchain_openai' not in sys.modules:
        openai_module = types.ModuleType('langchain_openai')

        class DummyOpenAILLM:
            init_calls = []

            def __init__(self, *args, **kwargs):
                type(self).init_calls.append(kwargs)

        openai_module.ChatOpenAI = DummyOpenAILLM
        sys.modules['langchain_openai'] = openai_module

    if 'langchain_openrouter' not in sys.modules:
        openrouter_module = types.ModuleType('langchain_openrouter')

        class DummyOpenRouterLLM:
            init_calls = []

            def __init__(self, *args, **kwargs):
                type(self).init_calls.append(kwargs)

            def _create_chat_result(self, response):
                return SimpleNamespace(
                    generations=[
                        SimpleNamespace(
                            message=SimpleNamespace(response_metadata={})
                        )
                    ]
                )

        openrouter_module.ChatOpenRouter = DummyOpenRouterLLM
        sys.modules['langchain_openrouter'] = openrouter_module


_install_ros_stubs()
_install_langchain_stubs()

import llm_interface.node as node_module
from llm_interface.node import DEFAULT_PAYLOAD_PROMPT, LLMInterfaceNode
from llm_interface.payload_validation import generated_payload_errors


def test_evaluation_audit_preserves_prompt_raw_response_and_usage(tmp_path):
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._evaluation_evidence_root = tmp_path
    node._openrouter_provider_only = ['darkbloom']
    node._openrouter_allow_fallbacks = True
    node._openrouter_seed = 42
    node._openrouter_service_tier = 'flex'

    audit = node._audit_request(
        'E1-M1-P2-method3-gemma-r1',
        'payload',
        'openrouter',
        'google/gemma',
        'exact prompt',
        ['file:///tmp/map.png'],
    )
    node._audit_response(
        audit,
        result=SimpleNamespace(
            content='{"gps_waypoints":"48.0,11.0"}',
            response_metadata={
                'model': 'google/gemma',
                'openrouter_provider': 'Darkbloom',
                'openrouter_service_tier': 'flex',
                'openrouter_cost_usd': 0.0123,
            },
            usage_metadata={'input_tokens': 10, 'output_tokens': 4},
        ),
    )

    files = sorted(
        (tmp_path / 'E1-M1-P2-method3-gemma-r1' / 'llm_calls').glob('*.json')
    )
    assert len(files) == 2
    request = json.loads(files[0].read_text())
    response = json.loads(files[1].read_text())
    assert request['prompt'] == 'exact prompt'
    assert request['requested_provider_only'] == ['darkbloom']
    assert request['seed'] == 42
    assert request['cache_disabled_requested'] is True
    assert request['max_output_tokens'] == 4096
    assert request['requested_service_tier'] == 'flex'
    assert response['raw_content'] == '{"gps_waypoints":"48.0,11.0"}'
    assert response['usage_metadata']['input_tokens'] == 10
    assert response['returned_provider'] == 'Darkbloom'
    assert response['provider_verified'] is True
    assert response['returned_service_tier'] == 'flex'
    assert response['service_tier_verified'] is True
    assert response['cost_usd'] == 0.0123


def test_evaluation_audit_preserves_provider_error_details(tmp_path):
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._evaluation_evidence_root = tmp_path
    class ErrorResponse(SimpleNamespace):
        def __bool__(self):
            return False

    response = ErrorResponse(
        status_code=502,
        text='{"error":{"message":"upstream failed"}}',
        headers={'content-type': 'application/json', 'x-request-id': 'req-123'},
    )

    class ProviderError(Exception):
        status_code = 502
        body = response.text
        raw_response = response

    audit = node._audit_request('pilot-r2', 'payload', 'openrouter', 'gemma', 'prompt')
    node._audit_response(audit, error=node._exception_details(ProviderError('failed')))

    path = next((tmp_path / 'pilot-r2' / 'llm_calls').glob('*_response.json'))
    saved = json.loads(path.read_text())
    assert saved['error']['type'].endswith('.ProviderError')
    assert saved['error']['status_code'] == 502
    assert saved['error']['body'] == response.text
    assert saved['error']['response_headers']['x-request-id'] == 'req-123'


def test_exception_details_handles_unread_streaming_response():
    class StreamingResponse:
        status_code = 502
        headers = {'content-type': 'application/json'}

        @property
        def text(self):
            raise RuntimeError('response not read')

    error = RuntimeError('provider failed')
    error.response = StreamingResponse()
    details = LLMInterfaceNode._exception_details(error)

    assert details['status_code'] == 502
    assert details['body'].startswith('<unavailable: RuntimeError:')


def test_stair_collision_returns_reviewable_but_non_executable_draft():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    payload = {'gps_waypoints': '48.28485,11.60695;48.28475,11.60715'}
    context = {
        'OSM_CONTEXT': {
            'center': {'lat': 48.2848, 'lon': 11.6071},
            'radius_m': 1200,
            'steps_features': [{
                'osm_id': 485792666,
                'coordinates': [
                    {'lat': 48.2848323, 'lon': 11.6070147},
                    {'lat': 48.2848002, 'lon': 11.6070885},
                ],
            }],
        },
    }
    contract = {'gps_waypoints': {'type': 'string', 'required': True}}
    node._generate_payload_via_llm = lambda **_kwargs: payload
    node._generated_payload_errors = (
        lambda _tree, candidate, requirements, snapshot:
        generated_payload_errors(candidate, requirements, snapshot)
    )
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)
    request = SimpleNamespace(
        context_snapshot_json=json.dumps(context),
        subtree_contract_json=json.dumps(contract),
        subtree_id='gps_temperature_logging.xml',
        session_id='test',
        user_command='drive around the lake',
        attachment_uris=[],
    )
    response = SimpleNamespace(SUCCESS=0, RETRY=1, ERROR=2)

    node.handle_create_payload(request, response)

    assert response.status_code == response.RETRY
    assert json.loads(response.payload_json) == payload
    assert '485792666' in response.reasoning

    request.context_snapshot_json = json.dumps(
        {'OSM_CONTEXT': {'status': 'unavailable'}}
    )
    node.handle_create_payload(request, response)
    assert response.status_code == response.ERROR
    assert response.payload_json == '{}'


def test_geographic_payload_prompts_allow_context_supported_off_path_travel():
    params_path = os.path.join(
        os.path.dirname(__file__), '..', 'config', 'llm_interface_params.yaml'
    )
    with open(params_path, encoding='utf-8') as handle:
        params = handle.read()

    assert 'not a mandatory' in DEFAULT_PAYLOAD_PROMPT
    assert 'off-path travel' in DEFAULT_PAYLOAD_PROMPT
    assert 'explicitly requests or permits off-path travel' in params
    assert 'Coverage lanes may leave OSM linear features' in params
    assert 'never infer off-path safety from satellite imagery alone' in params


def test_fallback_selection_prefers_gps_tree_for_named_lake_route():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    tree_ids = ['temperature_logging.xml', 'gps_temperature_logging.xml']
    descriptions = [
        'Navigate through map-frame waypoints and log temperature.',
        'Follow a geographic OSM/GPS route and log temperature.',
    ]

    selection = node._fallback_selection(
        tree_ids,
        descriptions,
        'Drive a roundtrip around Hollerner Lake and log temperature.',
    )

    assert selection is not None
    assert tree_ids[selection[0]] == 'gps_temperature_logging.xml'


def test_fallback_selection_uses_plain_gps_tree_without_sensing_request():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    tree_ids = ['gps_waypoint_navigation.xml', 'gps_temperature_logging.xml']
    descriptions = [
        'Follow a geographic OSM/GPS route.',
        'Follow a geographic OSM/GPS route and log temperature.',
    ]

    selection = node._fallback_selection(
        tree_ids,
        descriptions,
        'Drive a roundtrip around Hollerner Lake.',
    )

    assert selection is not None
    assert tree_ids[selection[0]] == 'gps_waypoint_navigation.xml'


def test_extract_refinement_notes_prefers_structured_context():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    context = {
        'REQUEST_HINTS': {
            'MISSION_REFINEMENT': {
                'operator_feedback': 'the target is the second doorway',
                'prompt': 'Refine the mission payload to address the operator feedback above.',
                'prior_reasoning': 'The prior plan stopped at the first doorway.',
                'prior_payload_json': '{"waypoints": "1.0,2.0,0.0"}',
                'history': [
                    {
                        'iteration': 1,
                        'operator_feedback': 'the target is the second doorway',
                        'prior_payload_json': '{"waypoints": "1.0,2.0,0.0"}',
                    }
                ],
            }
        }
    }

    notes = node._extract_refinement_notes(
        context,
        'inspect hallway\n\nOPERATOR_REFINEMENT_FEEDBACK:\nthe target is the second doorway',
    )

    assert 'the target is the second doorway' in notes
    assert 'Refinement prompt:' in notes
    assert (
        node._extract_prior_plan_reasoning(context, 'inspect hallway')
        == 'The prior plan stopped at the first doorway.'
    )
    assert (
        node._extract_prior_plan_payload_json(context, 'inspect hallway')
        == '{"waypoints": "1.0,2.0,0.0"}'
    )
    assert '"iteration": 1' in node._extract_refinement_history_json(
        context, 'inspect hallway'
    )


def test_render_payload_prompt_includes_operator_refinement_notes():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._payload_prompts = {}
    node._payload_prompt_default = DEFAULT_PAYLOAD_PROMPT
    context = {
        'REQUEST_HINTS': {
            'MISSION_REFINEMENT': {
                'operator_feedback': 'use the waypoint near the loading ramp',
                'prior_reasoning': 'The prior payload missed the loading ramp waypoint.',
                'prior_payload_json': '{"waypoints": "0.0,0.0,0.0"}',
                'history': [
                    {
                        'iteration': 1,
                        'operator_feedback': 'missed loading ramp',
                        'prior_payload_json': '{"waypoints": "0.0,0.0,0.0"}',
                    }
                ],
            }
        }
    }

    prompt = node._render_payload_prompt(
        subtree_id='temperature_logging.xml',
        user_command='inspect the loading zone',
        context=context,
        contract={'waypoints': {'type': 'string'}},
        attachment_uris=[],
    )

    assert 'OPERATOR_REFINEMENT_NOTES:' in prompt
    assert 'SESSION_REFINEMENT_HISTORY_JSON:' in prompt
    assert '"iteration": 1' in prompt
    assert 'use the waypoint near the loading ramp' in prompt
    assert 'PRIOR_REJECTED_PLAN_REASONING:' in prompt
    assert 'The prior payload missed the loading ramp waypoint.' in prompt
    assert 'PRIOR_REJECTED_PAYLOAD_JSON:' in prompt
    assert '{"waypoints": "0.0,0.0,0.0"}' in prompt
    assert '"REQUEST_HINTS"' in prompt


def test_prepare_llm_json_text_extracts_json_from_content_parts():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    raw_content = [
        {
            'type': 'text',
            'text': '{"tree_id": "temperature_logging.xml", "confidence": 0.85}',
            'extras': {'signature': 'abc123'},
        }
    ]

    cleaned = node._prepare_llm_json_text(raw_content)

    assert cleaned == '{"tree_id": "temperature_logging.xml", "confidence": 0.85}'


def test_prepare_llm_json_text_extracts_embedded_json_snippet():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)

    cleaned = node._prepare_llm_json_text(
        'Here is the payload:\n```json\n{"waypoints": "1.0,2.0,0.0"}\n```'
    )

    assert cleaned == '{"waypoints": "1.0,2.0,0.0"}'


def test_create_chat_llm_supports_openrouter_provider():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._openrouter_app_url = 'https://generalist.example'
    node._openrouter_app_title = 'Generalist BT'
    node._payload_timeout_sec = 120.0
    node._max_output_tokens = 4096
    node._openrouter_provider_only = ['darkbloom']
    node._openrouter_allow_fallbacks = True
    node._openrouter_seed = 42
    node._openrouter_service_tier = 'flex'
    openrouter_cls = sys.modules['langchain_openrouter'].ChatOpenRouter
    openrouter_cls.init_calls.clear()
    original_key = os.environ.get('OPENROUTER_API_KEY')
    os.environ['OPENROUTER_API_KEY'] = 'test-openrouter-key'

    try:
        llm = node._create_chat_llm(
            provider_name='openrouter',
            model_name='openai/gpt-4o-mini',
            temperature=0.0,
            purpose='payload',
        )
    finally:
        if original_key is None:
            os.environ.pop('OPENROUTER_API_KEY', None)
        else:
            os.environ['OPENROUTER_API_KEY'] = original_key

    assert isinstance(llm, openrouter_cls)
    assert openrouter_cls.init_calls == [
        {
            'model': 'openai/gpt-4o-mini',
            'temperature': 0.0,
            'max_tokens': 4096,
            'max_retries': 0,
            'timeout': 120000,
            'seed': 42,
            'model_kwargs': {'service_tier': 'flex'},
            'openrouter_provider': {
                'only': ['darkbloom'],
                'allow_fallbacks': True,
                'require_parameters': True,
                'data_collection': 'deny',
            },
            'app_url': 'https://generalist.example',
            'app_title': 'Generalist BT',
        }
    ]
    result = llm._create_chat_result(
        {'provider': 'Darkbloom', 'service_tier': 'flex'}
    )
    assert result.generations[0].message.response_metadata == {
        'openrouter_provider': 'Darkbloom',
        'openrouter_service_tier': 'flex',
    }


def test_openrouter_provider_falls_back_to_generation_metadata(monkeypatch):
    monkeypatch.setattr(
        node_module,
        '_openrouter_generation_metadata',
        lambda generation_id: {
            'provider_name': 'Makora',
            'total_cost': 0.0123,
        },
    )
    llm = node_module._provider_recording_openrouter(model='google/gemma')

    result = llm._create_chat_result({'id': 'gen-1'})

    assert result.generations[0].message.response_metadata == {
        'openrouter_provider': 'Makora',
        'openrouter_cost_usd': 0.0123,
    }


def test_create_chat_llm_passes_openrouter_reasoning_config():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._openrouter_app_url = ''
    node._openrouter_app_title = ''
    node._max_output_tokens = 4096
    openrouter_cls = sys.modules['langchain_openrouter'].ChatOpenRouter
    openrouter_cls.init_calls.clear()
    original_key = os.environ.get('OPENROUTER_API_KEY')
    os.environ['OPENROUTER_API_KEY'] = 'test-openrouter-key'

    try:
        llm = node._create_chat_llm(
            provider_name='openrouter',
            model_name='openai/gpt-5.5',
            temperature=0.0,
            purpose='payload',
            reasoning_effort='medium',
            reasoning_summary='auto',
        )
    finally:
        if original_key is None:
            os.environ.pop('OPENROUTER_API_KEY', None)
        else:
            os.environ['OPENROUTER_API_KEY'] = original_key

    assert isinstance(llm, openrouter_cls)
    assert openrouter_cls.init_calls == [
        {
            'model': 'openai/gpt-5.5',
            'temperature': 0.0,
            'max_tokens': 4096,
            'max_retries': 0,
            'reasoning': {'effort': 'medium', 'summary': 'auto'},
        }
    ]


def test_create_chat_llm_supports_openai_provider():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._openrouter_app_url = ''
    node._openrouter_app_title = ''
    node._max_output_tokens = 4096
    openai_cls = sys.modules['langchain_openai'].ChatOpenAI
    openai_cls.init_calls.clear()
    original_key = os.environ.get('OPENAI_API_KEY')
    os.environ['OPENAI_API_KEY'] = 'test-openai-key'

    try:
        llm = node._create_chat_llm(
            provider_name='openai',
            model_name='gpt-4o-mini',
            temperature=0.0,
            purpose='selection',
        )
    finally:
        if original_key is None:
            os.environ.pop('OPENAI_API_KEY', None)
        else:
            os.environ['OPENAI_API_KEY'] = original_key

    assert isinstance(llm, openai_cls)
    assert openai_cls.init_calls == [
        {
            'model': 'gpt-4o-mini',
            'temperature': 0.0,
            'max_tokens': 4096,
        }
    ]


def test_create_chat_llm_can_omit_temperature():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._openrouter_app_url = ''
    node._openrouter_app_title = ''
    node._max_output_tokens = 8192
    node._omit_temperature = True
    openrouter_cls = sys.modules['langchain_openrouter'].ChatOpenRouter
    openrouter_cls.init_calls.clear()
    original_key = os.environ.get('OPENROUTER_API_KEY')
    os.environ['OPENROUTER_API_KEY'] = 'test-openrouter-key'

    try:
        node._create_chat_llm(
            provider_name='openrouter',
            model_name='openai/gpt-5.6-sol',
            temperature=0.0,
            purpose='payload',
            reasoning_effort='xhigh',
        )
    finally:
        if original_key is None:
            os.environ.pop('OPENROUTER_API_KEY', None)
        else:
            os.environ['OPENROUTER_API_KEY'] = original_key

    assert openrouter_cls.init_calls == [
        {
            'model': 'openai/gpt-5.6-sol',
            'max_tokens': 8192,
            'max_retries': 0,
            'reasoning': {'effort': 'xhigh'},
        }
    ]


def test_create_chat_llm_passes_openai_reasoning_config():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._openrouter_app_url = ''
    node._openrouter_app_title = ''
    node._max_output_tokens = 4096
    openai_cls = sys.modules['langchain_openai'].ChatOpenAI
    openai_cls.init_calls.clear()
    original_key = os.environ.get('OPENAI_API_KEY')
    os.environ['OPENAI_API_KEY'] = 'test-openai-key'

    try:
        llm = node._create_chat_llm(
            provider_name='openai',
            model_name='gpt-5.5',
            temperature=0.0,
            purpose='payload',
            reasoning_effort='high',
        )
    finally:
        if original_key is None:
            os.environ.pop('OPENAI_API_KEY', None)
        else:
            os.environ['OPENAI_API_KEY'] = original_key

    assert isinstance(llm, openai_cls)
    assert openai_cls.init_calls == [
        {
            'model': 'gpt-5.5',
            'temperature': 0.0,
            'max_tokens': 4096,
            'reasoning': {'effort': 'high'},
        }
    ]


def test_normalize_provider_name_accepts_openrouter_aliases():
    assert LLMInterfaceNode._normalize_provider_name('google') == 'gemini'
    assert LLMInterfaceNode._normalize_provider_name('open_ai') == 'openai'
    assert LLMInterfaceNode._normalize_provider_name('open_router') == 'openrouter'


def test_coerce_explore_area_payload_fields_to_contract_strings():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    payload = {
        'waypoints': [{'x': 1, 'y': 2, 'yaw': 0}],
        'area_polygon': [
            {'x': 0, 'y': 0},
            {'x': 5, 'y': 0},
            {'x': 5, 'y': 4},
            {'x': 0, 'y': 4},
        ],
        'frontiers': [{'x': 2, 'y': 1, 'yaw': 1.57}],
        'area_polygon_geo': [
            {'lat': 48.1, 'lon': 11.5},
            {'lat': 48.1, 'lon': 11.6},
            {'lat': 48.2, 'lon': 11.6},
        ],
        'frontiers_geo': [{'lat': 48.15, 'lon': 11.55}],
    }
    contract = {
        'waypoints': {'type': 'string'},
        'area_polygon': {'type': 'string'},
        'frontiers': {'type': 'string'},
        'area_polygon_geo': {'type': 'string'},
        'frontiers_geo': {'type': 'string'},
    }

    coerced = node._coerce_payload_to_contract(payload, contract)

    assert coerced['waypoints'] == '1.0,2.0,0.0'
    assert coerced['area_polygon'] == '0.0,0.0; 5.0,0.0; 5.0,4.0; 0.0,4.0'
    assert coerced['frontiers'] == '2.0,1.0,1.57'
    assert coerced['area_polygon_geo'] == '48.1,11.5; 48.1,11.6; 48.2,11.6'
    assert coerced['frontiers_geo'] == '48.15,11.55'


def test_coerce_structured_gps_waypoints_to_contract_string():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    payload = {
        'gps_waypoints': [
            {
                'latitude': 48.2848,
                'longitude': 11.6077,
                'yaw': 1.2,
            },
            {
                'position': {
                    'lat': 48.2851,
                    'lon': 11.6074,
                    'altitude': 473.0,
                },
                'heading': -0.5,
            },
        ]
    }
    contract = {'gps_waypoints': {'type': 'string'}}

    coerced = node._coerce_payload_to_contract(payload, contract)

    assert coerced['gps_waypoints'] == (
        '48.2848,11.6077,0.0,1.2; 48.2851,11.6074,473.0,-0.5'
    )


def test_coerce_gps_waypoints_from_common_route_key():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    payload = {
        'waypoints': [
            {'latitude': 48.2848, 'longitude': 11.6077, 'yaw': 1.2},
        ]
    }

    coerced = node._coerce_payload_to_contract(
        payload, {'gps_waypoints': {'type': 'string'}}
    )

    assert coerced['gps_waypoints'] == '48.2848,11.6077,0.0,1.2'


def test_normalizer_coerces_structured_gps_waypoints_before_validation():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    node._selection_llm_enabled = True
    node._payload_schema_max_retries = 1
    node._payload_normalizer_chain = types.SimpleNamespace(
        invoke=lambda _: types.SimpleNamespace(
            content=(
                '{"gps_waypoints": [{"latitude": 48.2848, '
                '"longitude": 11.6077, "yaw": 1.2}]}'
            )
        )
    )
    node.get_logger = lambda: types.SimpleNamespace(warning=lambda _: None)
    contract = {
        'gps_waypoints': {
            'type': 'string',
            'required': True,
            'schema': {'type': 'string'},
        }
    }

    normalized = node._normalize_payload_with_llm('prompt', contract, '{}')

    assert normalized['gps_waypoints'] == '48.2848,11.6077,0.0,1.2'


def test_coerce_payload_materializes_contract_defaults():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'gps_fix_timeout_sec': {'type': 'double', 'default': 10.0},
        'station_hold_ms': {'type': 'int', 'default': 10000},
    }

    coerced = node._coerce_payload_to_contract(
        {'station_hold_ms': 5000}, contract
    )

    assert coerced == {'gps_fix_timeout_sec': 10.0, 'station_hold_ms': 5000}


def test_gps_payload_validation_accepts_geographic_waypoints():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'gps_waypoints': {
            'type': 'string',
            'required': True,
            'schema': {'type': 'string'},
        }
    }
    payload = {
        'gps_waypoints': (
            '48.2848,11.6077,0.0,1.2; '
            '48.2851,11.6074,473.0,-0.5'
        )
    }

    errors = node._generated_payload_errors(
        'gps_temperature_logging.xml', payload, contract, {}
    )

    assert errors == []


def test_gps_payload_validation_rejects_out_of_range_coordinates():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'gps_waypoints': {
            'type': 'string',
            'required': True,
            'schema': {'type': 'string'},
        }
    }
    payload = {'gps_waypoints': '91.0,181.0,0.0,0.0'}

    errors = node._generated_payload_errors(
        'gps_temperature_logging.xml', payload, contract, {}
    )

    assert any('latitude' in error for error in errors)
    assert any('longitude' in error for error in errors)


def test_explore_payload_validation_rejects_missing_required_polygon():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'waypoints': {'type': 'string', 'required': True},
        'area_polygon': {'type': 'string', 'required': True},
        'frontiers': {'type': 'string', 'required': True},
    }
    payload = {
        'waypoints': '1.0,2.0,0.0',
        'frontiers': '1.0,2.0,0.0',
    }

    errors = node._generated_payload_errors('explore_area.xml', payload, contract, {})

    assert "missing required key 'area_polygon'" in errors


def test_explore_payload_validation_rejects_lat_lon_waypoints():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'waypoints': {'type': 'string', 'required': True},
        'area_polygon': {'type': 'string', 'required': True},
        'frontiers': {'type': 'string', 'required': True},
    }
    context = {
        'SATELLITE_MAP': {
            'map_metadata': {
                'bounds': {
                    'north': 48.3,
                    'south': 48.0,
                    'east': 11.8,
                    'west': 11.4,
                }
            }
        },
        'GPS_FIX': {'latitude': 48.1, 'longitude': 11.5},
        'ROBOT_POSE': {'x': 0.0, 'y': 0.0},
    }
    payload = {
        'waypoints': '48.2,11.5,0.0; 48.21,11.51,1.57',
        'area_polygon': '0.0,0.0; 5.0,0.0; 5.0,5.0; 0.0,5.0',
        'frontiers': '1.0,1.0,0.0',
    }

    errors = node._generated_payload_errors('explore_area.xml', payload, contract, context)

    assert any('lat/lon' in error for error in errors)


def test_temperature_payload_validation_rejects_lat_lon_waypoints():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'waypoints': {'type': 'string', 'required': True},
        'logfile_path': {'type': 'string', 'required': False},
    }
    context = {
        'SATELLITE_MAP': {
            'map_metadata': {
                'bounds': {
                    'north': 48.3,
                    'south': 48.0,
                    'east': 11.8,
                    'west': 11.4,
                }
            }
        },
        'GPS_FIX': {'latitude': 48.1, 'longitude': 11.5},
        'ROBOT_POSE': {'x': 0.0, 'y': 0.0},
    }
    payload = {
        'waypoints': '48.2,11.5,0.0; 48.21,11.51,1.57',
        'logfile_path': '/tmp/temperature_log.txt',
    }

    errors = node._generated_payload_errors(
        'temperature_logging.xml', payload, contract, context
    )

    assert any('lat/lon' in error for error in errors)


def test_explore_payload_validation_rejects_satellite_without_map_anchor():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'waypoints': {'type': 'string', 'required': True},
        'area_polygon': {'type': 'string', 'required': True},
        'frontiers': {'type': 'string', 'required': True},
    }
    payload = {
        'waypoints': '1.0,1.0,0.0',
        'area_polygon': '0.0,0.0; 5.0,0.0; 5.0,5.0; 0.0,5.0',
        'frontiers': '1.0,1.0,0.0',
    }
    context = {
        'SATELLITE_MAP': {
            'map_metadata': {
                'bounds': {
                    'north': 48.3,
                    'south': 48.0,
                    'east': 11.8,
                    'west': 11.4,
                }
            }
        }
    }

    errors = node._generated_payload_errors('explore_area.xml', payload, contract, context)

    assert any('GPS_FIX and ROBOT_POSE' in error for error in errors)


def test_temperature_payload_validation_rejects_satellite_without_map_anchor():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    contract = {
        'waypoints': {'type': 'string', 'required': True},
        'logfile_path': {'type': 'string', 'required': False},
    }
    payload = {
        'waypoints': '0.0,0.0,0.0; -25.0,-15.0,-2.47',
        'logfile_path': '/tmp/temperature_log.txt',
    }
    context = {
        'SATELLITE_MAP': {
            'map_metadata': {
                'bounds': {
                    'north': 48.3,
                    'south': 48.0,
                    'east': 11.8,
                    'west': 11.4,
                }
            }
        },
        'GPS_FIX': {'latitude': 48.1, 'longitude': 11.5},
    }

    errors = node._generated_payload_errors(
        'temperature_logging.xml', payload, contract, context
    )

    assert any('GPS_FIX and ROBOT_POSE' in error for error in errors)


def test_multimodal_payload_preserves_response_metadata():
    node = LLMInterfaceNode.__new__(LLMInterfaceNode)
    response = object()

    class FakeLLM:
        def invoke(self, _message):
            return response

    node._get_payload_llm = lambda: FakeLLM()
    node._payload_max_attachments = 1
    node._attachment_to_image_part = lambda _uri: {
        'type': 'image_url',
        'image_url': {'url': 'data:image/png;base64,AA=='},
    }

    assert node._invoke_multimodal_payload('prompt', ['image.png']) is response


def _coercion_node():
    return LLMInterfaceNode.__new__(LLMInterfaceNode)


def test_map_waypoint_coercion_keeps_each_waypoint():
    node = _coercion_node()

    assert node._coerce_waypoints_value('1,2; 3,4') == '1.0,2.0,0.0; 3.0,4.0,0.0'
    assert node._coerce_waypoints_value('1.0,2.0;3.0,4.0;5.0,6.0') == (
        '1.0,2.0,0.0; 3.0,4.0,0.0; 5.0,6.0,0.0'
    )
    assert node._coerce_waypoints_value('1,2,0.5; 3,4,1.0') == '1.0,2.0,0.5; 3.0,4.0,1.0'
    assert node._coerce_waypoints_value('[1,2,0.5]\n(3, 4)|5,6,1;') == (
        '1.0,2.0,0.5; 3.0,4.0,0.0; 5.0,6.0,1.0'
    )
    assert node._coerce_waypoints_value('[[1,2,0],[3,4,0]]') == '1.0,2.0,0.0; 3.0,4.0,0.0'


def test_map_waypoint_coercion_rejects_malformed_routes():
    node = _coercion_node()

    assert node._coerce_waypoints_value('1,2,0; garbage') is None
    assert node._coerce_waypoints_value('1,,2') is None
    assert node._coerce_waypoints_value('1,2,3,4') is None
    assert node._coerce_waypoints_value('nan,1') is None
    assert node._coerce_waypoints_value([{'x': 'abc', 'y': 1}]) is None
    assert node._coerce_waypoints_value([{'x': 1, 'y': 2}, {'x': 'abc', 'y': 1}]) is None
    assert node._coerce_waypoints_value([[1, 2, 0, 9]]) is None
    assert node._coerce_waypoints_value(['1,2,0; 3,4,0']) is None
    assert node._coerce_waypoints_value([{'x': 1, 'y': 2, 'yaw': 'north'}]) is None


def test_malformed_map_route_fails_contract_check_instead_of_being_rewritten():
    node = _coercion_node()
    contract = {
        'waypoints': {
            'type': 'string',
            'required': True,
            'schema': {
                'type': 'string',
                'pattern': (
                    r'^-?\d+(\.\d+)?,-?\d+(\.\d+)?,-?\d+(\.\d+)?'
                    r'(;\s*-?\d+(\.\d+)?,-?\d+(\.\d+)?,-?\d+(\.\d+)?)*$'
                ),
            },
        }
    }

    coerced = node._coerce_payload_to_contract({'waypoints': '1,2,0; garbage'}, contract)

    assert coerced['waypoints'] == '1,2,0; garbage'
    assert generated_payload_errors(coerced, contract)


def test_gps_waypoint_coercion_rejects_malformed_tokens():
    node = _coercion_node()

    assert node._coerce_gps_waypoints_value('48.1,11.2; nope; 48.3,11.4') is None
    assert node._coerce_gps_waypoints_value(['48.1,11.2', 'nope']) is None
    assert node._coerce_gps_waypoints_value('48.1,nan') is None
    assert node._coerce_gps_waypoints_value('48.1,11.2; 48.3,11.4;') == (
        '48.1,11.2,0.0,0.0; 48.3,11.4,0.0,0.0'
    )
