from collections import deque
from types import SimpleNamespace

from fastapi.testclient import TestClient
import pytest

from user_interface.web_ui_node import AUTH_COOKIE, WebInterfaceNode


def _client(token=''):
    node = WebInterfaceNode.__new__(WebInterfaceNode)
    node.ui_title = 'Test UI'
    node.web_auth_token = token
    node.status_snapshot = 'Idle'
    node.active_subtree = 'unknown'
    node.messages = deque()
    node.diagnostics = {}
    node.plan_preview = None
    node.pending_plan = None
    node._active_mission_session_id = ''
    commands = []

    async def handle_user_input(text, auto_execute=False):
        commands.append((text, auto_execute))
        return {'ok': True, 'message': 'sent'}

    async def send_control(_command, session_id='', note=''):
        return True, 'ok'

    node.handle_user_input = handle_user_input
    node.gateway = SimpleNamespace(send_control=send_control)
    return TestClient(node.build_app()), commands


@pytest.mark.parametrize('path', ['/state', '/artifacts?uri=file:///tmp/x.png'])
def test_token_protects_read_routes(path):
    client, _commands = _client('s3cret')

    assert client.get(path).status_code == 401
    assert client.get(path, headers={'Authorization': 'Bearer wrong'}).status_code == 401


def test_token_protects_state_changing_routes():
    client, commands = _client('s3cret')

    for path, body in (
        ('/command', {'text': 'drive', 'auto_execute': True}),
        ('/approve', {'session_id': 's1'}),
        ('/cancel', {'session_id': 's1'}),
        ('/abort', {'session_id': 's1'}),
    ):
        assert client.post(path, json=body).status_code == 401, path
    assert commands == []


def test_valid_bearer_token_or_login_cookie_is_accepted():
    client, commands = _client('s3cret')
    headers = {'Authorization': 'Bearer s3cret'}

    assert client.get('/state', headers=headers).status_code == 200
    assert client.post(
        '/command', json={'text': 'drive', 'auto_execute': True}, headers=headers
    ).status_code == 200
    assert commands == [('drive', True)]

    assert client.get('/').status_code == 401
    assert client.post('/login', data={'token': 'wrong'}).status_code == 401
    login = client.post('/login', data={'token': 's3cret'}, follow_redirects=False)
    assert login.status_code == 303
    assert AUTH_COOKIE in login.cookies
    assert client.get('/state').status_code == 200
    assert client.post('/abort', json={'session_id': 's1'}).status_code == 200


def test_no_token_keeps_routes_open():
    client, _commands = _client('')

    assert client.get('/state').status_code == 200
    assert client.post('/abort', json={'session_id': 's1'}).status_code == 200


def test_loopback_detection():
    assert WebInterfaceNode._is_loopback_host('127.0.0.1')
    assert WebInterfaceNode._is_loopback_host('localhost')
    assert WebInterfaceNode._is_loopback_host('::1')
    assert not WebInterfaceNode._is_loopback_host('0.0.0.0')
    assert not WebInterfaceNode._is_loopback_host('192.168.1.10')
