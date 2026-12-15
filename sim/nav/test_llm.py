"""Checks the Qwen prose lane (llm.py): one grounded sentence, or None.

Run offline - no ollama required, except the single marked live test:

    python3 -m pytest sim/nav/test_llm.py -v

The fake transports below stand in for ollama's HTTP API at the one
injected seam (``transport(url, body, timeout_s) -> bytes``). What is
pinned: the happy path words the state in one sentence; a timeout, a
refused connection, an HTTP/model error, and malformed JSON all return
None (never raise) so loop.reply()'s template takes over; ROBOT_LLM=0
disables the lane without touching the network; the request itself is
grounded (low temperature, fixed seed, thinking off, state-only prompt).

The live test skips unless ollama answers on 127.0.0.1:11434 with the
model resident, so a human can prove the real connection with:

    ROBOT_LLM_LIVE=1 python3 -m pytest sim/nav/test_llm.py -v -k live
"""

import json
import os
import sys
import urllib.error
import urllib.request

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import llm  # noqa: E402  (module under test)


@pytest.fixture(autouse=True)
def _clean_env(monkeypatch):
    """Hermetic: a developer's ROBOT_LLM* env must not flip these tests
    (e.g. ROBOT_LLM=0 exported for `./sim/ask.sh` would silently make
    every happy-path test see None)."""
    for var in ('ROBOT_LLM', 'ROBOT_LLM_MODEL', 'ROBOT_LLM_URL',
                'ROBOT_LLM_TIMEOUT'):
        monkeypatch.delenv(var, raising=False)

STATE = ('in the kitchen: centre apple, centre cup; '
         'not seen though expected: fork')


def ok_transport(content, record=None):
    """Fake ollama: records the request, replies with ``content``."""
    def _transport(url, body, timeout_s):
        if record is not None:
            record.update(url=url, timeout_s=timeout_s,
                          payload=json.loads(body))
        return json.dumps(
            dict(model=llm.MODEL, message=dict(role='assistant',
                                               content=content),
                 done=True)).encode('utf-8')
    return _transport


# ---------------------------------------------------------------- happy path

def test_happy_path_returns_one_sentence():
    out = llm.generate_sentence(STATE, transport=ok_transport(
        'In the kitchen there is an apple and a cup.'))
    assert out == 'In the kitchen there is an apple and a cup.'


def test_happy_path_trims_extra_sentences_and_whitespace():
    out = llm.generate_sentence(STATE, transport=ok_transport(
        '  The robot sees an apple.\nIt also sees a cup.  '))
    assert out == 'The robot sees an apple.'


def test_request_is_grounded_and_deterministic_shaped():
    record = {}
    llm.generate_sentence(STATE, timeout=7,
                          transport=ok_transport('A sentence.', record))
    payload = record['payload']
    assert record['url'].endswith('/api/chat')
    assert record['timeout_s'] == 7  # hard timeout reaches the transport
    assert payload['model'] == llm.MODEL
    assert payload['think'] is False  # no thinking block eating the budget
    assert payload['stream'] is False
    options = payload['options']
    assert options['temperature'] <= 0.3  # low: transcripts shouldn't wander
    assert options['seed'] is not None    # fixed seed, same reason
    messages = {m['role']: m['content'] for m in payload['messages']}
    assert STATE in messages['user']      # only the caller's state summary
    # The grounding instruction: one sentence, no invention, missing != present.
    assert 'one' in messages['system'] and 'sentence' in messages['system']
    assert 'missing' in messages['system']


def test_model_override_via_env(monkeypatch):
    record = {}
    monkeypatch.setenv('ROBOT_LLM_MODEL', 'some-other-model')
    llm.generate_sentence(STATE, transport=ok_transport('Hi.', record))
    assert record['payload']['model'] == 'some-other-model'


def test_import_does_not_connect():
    # Importing llm must not touch the network: the module imported (above)
    # with no server required. The live test below is the only place a
    # socket is opened by design.
    assert callable(llm.generate_sentence)


def test_exactly_one_instruction_prefix_reaches_the_model():
    # Regression pin (double-prefix bug): loop.reply() used to pre-wrap the
    # summary in its own 'Say, in one sentence...' AND llm.py wrapped it
    # again, so the wire saw the instruction twice and the 1.7b parroted the
    # raw fragment. llm.py owns the instruction: the user message must carry
    # it exactly once and contain the state text verbatim after it. Asserted
    # on the request body, so rewording either side cannot silently re-form
    # the double prefix without failing here.
    record = {}
    out = llm.generate_sentence(STATE, transport=ok_transport('Ok.', record))
    assert out == 'Ok.'
    user = [m['content'] for m in record['payload']['messages']
            if m['role'] == 'user'][0]
    assert user.count('Say, in one sentence') == 1
    assert user.endswith(STATE)


# ------------------------------------------------------------------- failures

def test_timeout_returns_none():
    def slow(url, body, timeout_s):
        raise TimeoutError('timed out')  # what urlopen raises on expiry
    assert llm.generate_sentence(STATE, timeout=0.01, transport=slow) is None


def test_connection_refused_returns_none():
    def refused(url, body, timeout_s):
        raise urllib.error.URLError(
            ConnectionRefusedError(111, 'Connection refused'))
    assert llm.generate_sentence(STATE, transport=refused) is None


def test_dead_port_returns_none_without_fake(monkeypatch):
    # Real socket, discard port: the default transport must swallow the
    # refusal, not raise it.
    monkeypatch.setenv('ROBOT_LLM_URL', 'http://127.0.0.1:9')
    assert llm.generate_sentence(STATE, timeout=2) is None


def test_http_and_model_errors_return_none():
    def http_error(url, body, timeout_s):
        raise urllib.error.HTTPError(url, 404, 'Not Found', None, None)
    assert llm.generate_sentence(STATE, transport=http_error) is None

    def garbage(url, body, timeout_s):
        return b'not json'
    assert llm.generate_sentence(STATE, transport=garbage) is None

    def empty(url, body, timeout_s):
        return json.dumps(dict(message=dict(content='   '))).encode()
    assert llm.generate_sentence(STATE, transport=empty) is None


def test_disabled_lane_returns_none_and_never_calls_transport(monkeypatch):
    monkeypatch.setenv('ROBOT_LLM', '0')
    calls = []
    out = llm.generate_sentence(
        STATE, transport=lambda *a: calls.append(a) or b'{}')
    assert out is None
    assert calls == []  # off means off: no socket, no model


@pytest.mark.parametrize('value', ['0', 'false', 'FALSE', 'no', 'off'])
def test_disable_spellings(monkeypatch, value):
    monkeypatch.setenv('ROBOT_LLM', value)
    assert llm.enabled() is False


def test_empty_state_returns_none():
    assert llm.generate_sentence('', transport=ok_transport('Hi.')) is None
    assert llm.generate_sentence('   ', transport=ok_transport('Hi.')) is None


def test_timeout_env_override(monkeypatch):
    record = {}
    monkeypatch.setenv('ROBOT_LLM_TIMEOUT', '3.5')
    llm.generate_sentence(STATE, transport=ok_transport('Hi.', record))
    assert record['timeout_s'] == 3.5


# ----------------------------------------------------------------------- live

def test_live_model_one_sentence():
    """Real local Qwen, on the RTX 4090. Skips unless explicitly enabled
    and ollama actually answers - never a default-suite requirement."""
    if os.environ.get('ROBOT_LLM_LIVE') != '1':
        pytest.skip('set ROBOT_LLM_LIVE=1 to run against live ollama')
    base = llm._base_url()
    try:
        with urllib.request.urlopen(base + '/api/version',
                                    timeout=3) as response:
            json.loads(response.read())
        with urllib.request.urlopen(base + '/api/tags',
                                    timeout=3) as response:
            names = [m.get('name') for m in
                     json.loads(response.read()).get('models', [])]
    except Exception:
        pytest.skip('ollama not reachable at %s' % base)
    if llm._model() not in names:
        pytest.skip('%s not resident in ollama (have %r)'
                    % (llm._model(), names))
    out = llm.generate_sentence(STATE)
    assert out, 'live model returned no sentence'
    # One sentence: terminal punctuation, no extra prose trimmed or left.
    assert out[-1] in '.!?'
    assert '  ' not in out and '\n' not in out
