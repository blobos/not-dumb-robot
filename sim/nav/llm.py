"""The prose lane: ask the local Qwen (ollama) for one grounded sentence.

``loop._generate()`` delegates here. That is the whole job of this module:
turn the state summary the caller passes into a single short sentence of
prose for the user. It never chooses an action - action selection is
Laya's (``resolve.py``), per Docs/Proposal.md ("For chat or report, LLM
replies to user"). Nothing here can move the robot.

Stdlib only (``urllib`` against ollama's HTTP API); this repo vendors no
SDK and gets none for one sentence. Importing this module connects to
nothing and loads no model: the socket is opened only when
``generate_sentence()`` is called.

Failure contract - the reason ``loop.reply()`` has a template at all:
every failure returns ``None``, never raises. Disabled
(``ROBOT_LLM=0``), ollama not running (connection refused), a model error
(HTTP 404 etc.), a malformed reply, or the hard timeout expiring all mean
``None``, and ``reply()`` falls back to its deterministic template. A slow
or dead prose lane must never hang or kill a robot turn.

Env vars (all optional):

    ROBOT_LLM          default on ("use it if reachable, else template");
                       0/false/no/off disables the lane outright, so
                       ./sim/ask.sh and the tests run with no server.
    ROBOT_LLM_MODEL    model name (default: ``MODEL`` below).
    ROBOT_LLM_URL      ollama base URL (default http://127.0.0.1:11434).
    ROBOT_LLM_TIMEOUT  hard per-call timeout in seconds (default 30).

The 30 s default is sized from measurement on the RTX 4090: a warm
``qwen3.6:27b`` answers one sentence in ~1.6 s, but a cold call (model
just loaded, ~17 GB off disk) took ~18.7 s. 30 s covers that first call
with headroom and still bounds a hung server. Lower it if a turn must
never wait on prose; the template is always there.
"""

import json
import os
import urllib.request

__all__ = ['generate_sentence', 'MODEL']

# The one place the model name lives. qwen3.6:27b (17 GB, Q4_K_M) is
# already resident in the local ollama on the RTX 4090 (24 GB VRAM) -
# `ollama list` evidence, chosen over the proposal's dated "Qwen 1.7b"
# naming: far better prose, comfortably resident. Override with
# ROBOT_LLM_MODEL without touching code.
MODEL = 'qwen3.6:27b'
DEFAULT_BASE_URL = 'http://127.0.0.1:11434'
DEFAULT_TIMEOUT_S = 30.0

_SYSTEM = (
    'You are the reporting voice of a small robot. Reply with exactly one '
    'short sentence describing only what the given robot state says. '
    'Do not speculate, do not add objects, rooms or actions that are not '
    'in the state, and do not describe things listed as missing or not '
    'seen as if they were present. Reply with the sentence only - no '
    'preamble, no quotes, no explanation.'
)

_OFF = frozenset({'0', 'false', 'no', 'off'})


def enabled():
    """True unless ROBOT_LLM says otherwise (default: on)."""
    return os.environ.get('ROBOT_LLM', '').strip().lower() not in _OFF


def _model():
    return os.environ.get('ROBOT_LLM_MODEL') or MODEL


def _base_url():
    return (os.environ.get('ROBOT_LLM_URL') or DEFAULT_BASE_URL).rstrip('/')


def _timeout_s(timeout):
    if timeout is not None:
        return timeout
    try:
        return float(os.environ['ROBOT_LLM_TIMEOUT'])
    except (KeyError, ValueError):
        return DEFAULT_TIMEOUT_S


def _default_transport(url, body, timeout_s):
    """POST ``body`` to ollama and return the raw response bytes."""
    request = urllib.request.Request(
        url, data=body, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(request, timeout=timeout_s) as response:
        return response.read()


def _one_sentence(text):
    """First sentence of ``text``, whitespace-collapsed, or '' if none."""
    flat = ' '.join((text or '').split()).strip().strip('"').strip()
    if not flat:
        return ''
    for i, ch in enumerate(flat):
        if ch in '.!?' and (i == len(flat) - 1 or flat[i + 1] == ' '):
            return flat[:i + 1]
    return flat


def generate_sentence(state_text, *, timeout=None, transport=None):
    """One grounded sentence for ``state_text``, or None (see module doc).

    ``state_text`` is the only state grounding sent: typically the
    summary ``loop.reply()`` builds from ``state.py`` output, whose
    ``missing`` list names what was expected but not seen - absence the
    system prompt forbids inventing into presence. ``timeout`` (seconds)
    overrides ROBOT_LLM_TIMEOUT/DEFAULT_TIMEOUT_S; ``transport`` is an
    injected ``(url, body_bytes, timeout_s) -> bytes`` callable so tests
    need no server. Low temperature and a fixed seed keep a demo
    transcript from wandering between runs.
    """
    if not enabled():
        return None
    if not state_text or not str(state_text).strip():
        return None
    payload = dict(
        model=_model(),
        stream=False,
        think=False,  # qwen3 thinking block would eat the whole timeout
        messages=[
            dict(role='system', content=_SYSTEM),
            dict(role='user',
                 content='Say, in one sentence, what the robot sees: %s'
                 % str(state_text).strip()),
        ],
        options=dict(temperature=0.2, seed=42, num_predict=80,
                     num_ctx=4096),  # one sentence needs no long context
    )
    body = json.dumps(payload).encode('utf-8')
    url = _base_url() + '/api/chat'
    try:
        raw = (transport or _default_transport)(url, body,
                                                _timeout_s(timeout))
        data = json.loads(raw)
        content = (data.get('message') or {}).get('content') or \
            data.get('response') or ''
    except Exception:
        # Deliberately broad: refused, timed out, HTTP error, bad JSON -
        # all are "no prose this turn", and reply() templates over them.
        return None
    return _one_sentence(content) or None
