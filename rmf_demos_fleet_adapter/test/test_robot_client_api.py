# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Unit tests for RobotClientAPI."""

from unittest.mock import MagicMock
from unittest.mock import patch
from urllib.parse import parse_qs
from urllib.parse import urlsplit

import pytest
import requests
from rmf_demos_fleet_adapter.RobotClientAPI import (
    RobotAPI,
    RobotAPIResult,
    RobotUpdateData,
)


def _robot_payload(name='tinyRobot1', completed=2, replan=False):
    return {
        'robot_name': name,
        'map_name': 'L1',
        'position': {'x': 1.0, 'y': 2.0, 'yaw': 0.5},
        'battery': 80.0,
        'replan': replan,
        'last_completed_request': completed,
    }


def _mock_response(payload=None, status_error=None):
    resp = MagicMock()
    resp.json.return_value = payload
    if status_error is not None:
        resp.raise_for_status.side_effect = status_error
    return resp


@pytest.fixture(name='client_api')
def _client_api_fixture():
    """Return a RobotAPI instance configured for unit tests."""
    return RobotAPI('http://127.0.0.1:22011', 'user', 'password')


def test_get_data_all_robots_success(client_api):
    """Parse nested data.all_robots when success is True."""
    payload = {
        'data': {
            'all_robots': [
                _robot_payload('tinyRobot1', completed=1),
                _robot_payload('tinyRobot2', completed=3, replan=True),
            ]
        },
        'success': True,
        'msg': '',
    }
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.get',
        return_value=_mock_response(payload),
    ) as mock_get:
        result = client_api.get_data()

    mock_get.assert_called_once_with(
        'http://127.0.0.1:22011/open-rmf/rmf_demos_fm/status',
        timeout=client_api.timeout,
    )
    assert isinstance(result, list)
    assert len(result) == 2
    assert isinstance(result[0], RobotUpdateData)
    assert result[0].robot_name == 'tinyRobot1'
    assert result[0].position == [1.0, 2.0, 0.5]
    assert result[0].map == 'L1'
    assert result[0].battery_soc == pytest.approx(0.8)
    assert result[0].requires_replan is False
    assert result[0].is_command_completed(1) is True
    assert result[1].robot_name == 'tinyRobot2'
    assert result[1].requires_replan is True


def test_get_data_single_robot_success(client_api):
    """Parse nested data for a named robot when success is True."""
    payload = {
        'data': _robot_payload('tinyRobot1', completed=4),
        'success': True,
        'msg': '',
    }
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.get',
        return_value=_mock_response(payload),
    ) as mock_get:
        result = client_api.get_data('tinyRobot1')

    mock_get.assert_called_once_with(
        'http://127.0.0.1:22011/open-rmf/rmf_demos_fm/status'
        '?robot_name=tinyRobot1',
        timeout=client_api.timeout,
    )
    assert isinstance(result, RobotUpdateData)
    assert result.robot_name == 'tinyRobot1'
    assert result.is_command_completed(4) is True
    assert result.is_command_completed(3) is False


@pytest.mark.parametrize(
    'robot_name,payload',
    [
        (None, {'data': {'all_robots': [_robot_payload()]}, 'success': False}),
        (None, {'data': {'all_robots': []}, 'success': False}),
        ('tinyRobot1', {'data': {}, 'success': False}),
        ('tinyRobot1', {'data': _robot_payload(), 'success': False}),
        (None, {'data': {}}),
    ],
)
def test_get_data_returns_none_when_unsuccessful_or_malformed(
    client_api, robot_name, payload
):
    """Return None when success is False or response keys are missing."""
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.get',
        return_value=_mock_response(payload),
    ):
        assert client_api.get_data(robot_name) is None


@pytest.mark.parametrize(
    'patch_kwargs',
    [
        {
            'return_value': _mock_response(
                status_error=requests.exceptions.HTTPError('500 Server Error')
            )
        },
        {'side_effect': requests.exceptions.Timeout('timed out')},
    ],
)
def test_get_data_returns_none_on_request_error(client_api, patch_kwargs):
    """Catch HTTP and transport errors and return None."""
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.get',
        **patch_kwargs,
    ):
        assert client_api.get_data() is None


@pytest.mark.parametrize(
    'payload,expected',
    [
        ({'data': {'all_robots': [_robot_payload()]}, 'success': True}, True),
        ({'data': {'all_robots': []}, 'success': True}, True),
        (
            {'data': {'all_robots': [_robot_payload()]}, 'success': False},
            False,
        ),
    ],
)
def test_check_connection(client_api, payload, expected):
    """Reflect whether get_data() succeeds for all robots."""
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.get',
        return_value=_mock_response(payload),
    ):
        assert client_api.check_connection() is expected


def test_stop_uses_keyword_timeout_and_handles_http_error(client_api):
    """Pass timeout as keyword arg in stop() and return False on HTTPError."""
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.get',
        return_value=_mock_response({'success': True}),
    ) as mock_get:
        assert client_api.stop('tinyRobot1', 1, 2) is True

    mock_get.assert_called_once_with(
        'http://127.0.0.1:22011/open-rmf/rmf_demos_fm/stop_robot'
        '?robot_name=tinyRobot1&running_cmd_id=1&stop_cmd_id=2',
        timeout=client_api.timeout,
    )

    err = requests.exceptions.HTTPError('404 Not Found')
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.get',
        return_value=_mock_response(status_error=err),
    ):
        assert client_api.stop('tinyRobot1', 1, 2) is False


@pytest.mark.parametrize(
    'payload,status_error,expected',
    [
        (
            {
                'success': True,
                'data': {'path': {'map_name': 'L1', 'path': []}},
            },
            None,
            (RobotAPIResult.SUCCESS, {'map_name': 'L1', 'path': []}),
        ),
        ({'success': False}, None, RobotAPIResult.IMPOSSIBLE),
        (
            None,
            requests.exceptions.HTTPError('503'),
            RobotAPIResult.RETRY,
        ),
    ],
)
def test_start_activity_results(client_api, payload, status_error, expected):
    """Return SUCCESS, IMPOSSIBLE, or RETRY based on response."""
    with patch(
        'rmf_demos_fleet_adapter.RobotClientAPI.requests.post',
        return_value=_mock_response(payload, status_error=status_error),
    ):
        result = client_api.start_activity('tinyRobot1', 1, 'dock', 'dock_a')
        assert result == expected


@pytest.mark.parametrize('method, args', [
    ('get_data', ()),
    ('navigate', (1, [0, 0, 0], 'L1')),
    ('start_activity', (1, 'clean', 'zone')),
    ('stop', (1, 2)),
    ('toggle_teleop', (True,)),
    ('toggle_attach', (True, 1)),
])
def test_robot_name_round_trip(client_api, method, args):
    """Preserve URL delimiters in robot names across all endpoints."""
    with patch('requests.Session.send', return_value=_mock_response(
        {'success': False}
    )) as send:
        getattr(client_api, method)('cart+1 & #2', *args)

    url = send.call_args.args[0].url
    assert parse_qs(urlsplit(url).query)['robot_name'] == ['cart+1 & #2']
