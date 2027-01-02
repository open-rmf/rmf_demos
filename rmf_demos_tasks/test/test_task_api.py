# Copyright 2027 Moksh Rohilla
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
"""Test JSON input validation for task requests."""

import json

import pytest

from rmf_demos_tasks.task_api import read_json_object


@pytest.mark.parametrize('value', [
    None,
    False,
    42,
    'category description',
    ['category', 'description'],
    {'category': 'patrol'},
    {'description': {}},
])
def test_reject_invalid_task_object(tmp_path, value):
    """Reject non-objects and objects missing a required field."""
    path = tmp_path / 'task.json'
    path.write_text(json.dumps(value))

    with pytest.raises(RuntimeError, match='category.*description'):
        read_json_object(path)


def test_preserve_task_object(tmp_path):
    """Keep the complete task object, including extra fields."""
    path = tmp_path / 'task.json'
    task = {
        'category': 'patrol',
        'description': {'places': ['A', 'B']},
        'requester': 'test',
    }
    path.write_text(json.dumps(task))

    assert read_json_object(path) == task
