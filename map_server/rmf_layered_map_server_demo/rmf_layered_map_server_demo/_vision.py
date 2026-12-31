# Copyright 2026 Open Source Robotics Foundation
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

"""Ask the local Qwen3-VL server about the current obstruction."""

import base64
from io import BytesIO
import json
from urllib.request import Request, urlopen

from PIL import Image


_LABELS = {
    'passing': 'already crossing or being moved',
    'temporary': 'someone paused in the way who may move soon',
    'stationary': 'an unattended object or permanent obstruction',
    'uncertain': 'cannot tell',
}
_PROMPT = '\n'.join([
    'What is the subject blocking the robot\'s path likely to do next? '
    'Look for someone using or moving it.',
    *(f'{label}: {meaning}' for label, meaning in _LABELS.items()),
    'Reply with the label only.',
])


def _jpeg(msg):
    """Encode an RGB camera frame, respecting row padding."""
    if (msg.encoding != 'rgb8' or not msg.width or not msg.height
            or msg.step < 3 * msg.width or len(msg.data) != msg.height * msg.step):
        return None
    image = Image.frombytes(
        'RGB', (msg.width, msg.height), bytes(msg.data), 'raw', 'RGB', msg.step
    )
    buffer = BytesIO()
    image.save(buffer, 'JPEG', quality=95)
    return buffer.getvalue()


def _classify(jpeg, port, timeout):
    image = 'data:image/jpeg;base64,' + base64.b64encode(jpeg).decode()
    payload = {
        'model': 'qwen3-vl:4b-instruct',
        'temperature': 0,
        'max_tokens': 6,
        'grammar': 'root ::= ' + ' | '.join(map(json.dumps, _LABELS)),
        'messages': [
            {
                'role': 'user',
                'content': [
                    {'type': 'image_url', 'image_url': {'url': image}},
                    {'type': 'text', 'text': _PROMPT},
                ],
            }
        ],
    }
    request = Request(
        f'http://127.0.0.1:{port}/v1/chat/completions',
        data=json.dumps(payload).encode(),
        headers={'Content-Type': 'application/json'},
    )
    with urlopen(request, timeout=timeout) as response:
        answer = json.load(response)['choices'][0]['message']['content']
    if answer not in _LABELS:
        raise ValueError(f'Unexpected answer {answer!r}')
    return answer
