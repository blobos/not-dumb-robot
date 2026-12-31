"""Typed sentence in, one robot action out: the natural-language resolver.

    resolve("what is on the table")
    # {'intent': 'inspect', 'args': {'room': 'kitchen', 'object': None,
    #  'task': None}, 'confidence': 0.83, 'margin': 0.61, 'route': 'auto',
    #  'raw': {...laya answers, verbatim...}}

Front door for a caller (demo transcript, CLI, future voice loop).
``decide.py`` is the lower-level evidence/gating machinery; this module is
the one-call wrapper with a stable plain-dict contract, so a caller never
has to know Laya's answer shape.

* **One Laya call per utterance** over ``actions.questions(labels)`` (the
  ``action`` choice plus ``room``/``object`` slot choices). ``actions.py``
  owns the vocabulary; nothing is duplicated here. ``decide.decide`` instead
  asks slots in a second call after the action is accepted; ``resolve``
  trades that for one call and compensates by only trusting a slot when the
  final intent needs it (below).
* **Gate on ``route`` and ``margin``, never a bare confidence.** Docs say
  gate on route. ``route == "review"`` (abstained / conformal set > 1) or a
  margin under :data:`MIN_MARGIN` -> ``ask_clarification``, with candidates
  and probabilities preserved (``candidates`` + verbatim ``raw``) so the
  caller can turn them into a real question. ``answer_confidence`` is
  reported, never gated on.
* **Principled slots, no substring matching.** ``room`` only from Laya's
  room answer, only when the intent's ``args`` include ``room``
  (navigate/inspect), only if in ``actions.ROOM_SLOTS`` and Laya did not
  abstain on it; else ``None`` and the caller decides (inspect with no room
  -> "look here", room_nav token ``"s"``; ``actions.to_command`` maps roomed
  inspect/navigate to ``1``/``2``/``3``). ``object`` likewise only from
  Laya's object answer for pickup/drop, else ``None`` - a wrong object
  silently poisons the next decision.
* **pickup/drop reported, never downgraded:** intent + object kept,
  ``unsupported: True`` (``actions.available`` is False; no executor).
* **Emergency words win over everything:** un-negated whole-word
  stop/halt/freeze -> ``stop`` without consulting the model.
* **"Where are you" is not a look.** The robot has no pose in its state
  (``state.py``: no x/y, no yaw; ``room`` is only the waypoint of the last
  scan), so a question about its own location cannot be answered by looking.
  A whole-word pattern for exactly that phrasing short-circuits to
  ``report`` with ``args['task'] = 'self_location'`` - terminal, no drive,
  no scan, no ninth action label - and ``loop.reply`` answers it from what
  the state actually holds. Measured before the rule existed:
  ``resolve('where are you right now?')`` came back ``inspect`` with room
  ``living`` and ``command='3'`` - a drive and a scan the question never
  asked for.
* **State via ``state.prompt()``** (reused, lazily imported because
  ``state.py`` sits on the cv2 stack; falls back to ``summary`` like
  ``decide._render``). No ROS imports; runs on the host.
* **Injectable + lazy:** ``resolve(utt, agent=...)`` for fakes; default
  constructs ``laya.Agent()`` lazily, cached per process. Importing this
  module loads neither ``laya`` nor ``torch``.
"""

import copy
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions  # noqa: E402

__all__ = ['resolve', 'classify_batch', 'MIN_MARGIN']

# Runner-up margin below which a decision is ambiguous even when Laya
# routes it "auto". route is the primary gate; this catches a near
# coin-flip it let through. 0.45/0.35 asks; 0.60/0.20 acts.
MIN_MARGIN = 0.10

_EMERGENCY_WORDS = frozenset({'stop', 'halt', 'freeze'})
_NEGATION_WORDS = frozenset({'no', 'not', 'never', "don't", 'dont', "isn't",
                             'isnt', "can't", 'cant'})
_WORD_RE = re.compile(r"[a-z]+(?:'[a-z]+)?")

# "Where are you" - a question about the robot's own location. Matched as a
# whole-word pattern, like the emergency words above, and answered from the
# state rather than by looking: the robot has no pose in its state (see
# _self_location_result). Kept narrow on purpose - it must not swallow
# "where is the cup" (objects) or "tell me what you saw" (report).
_SELF_LOCATION_RES = (
    re.compile(r"\bwhere\s+are\s+you\b"),
    re.compile(r"\bwhere\s+am\s+i\b"),
    re.compile(r"\bwhere(?:'s|\s+is)\s+(?:the\s+)?robot\b"),
    re.compile(r"\b(?:what|which)\s+room\s+(?:are\s+you|is\s+the\s+robot)\b"),
)

# Per-process cache for the default agent; None until first real use, so
# importing this module loads no checkpoint.
_cached_agent = None


def _default_agent():
    """The process-wide real Laya agent, constructed lazily on first use."""
    global _cached_agent
    if _cached_agent is None:
        import laya  # here so import of resolve stays free
        _cached_agent = laya.Agent()
    return _cached_agent


def _call(agent, text, questions):
    """One Laya call (predict/system_one). No min_confidence: we gate."""
    predict = getattr(agent, 'predict', None) or getattr(agent, 'system_one')
    return predict(text, questions)


def _call_batch(agent, texts, questions):
    """predict_batch when offered (shared passes), else None -> loop."""
    predict_batch = getattr(agent, 'predict_batch', None)
    if predict_batch is None:
        return None
    return predict_batch(list(texts), questions)


def _candidate_labels(state):
    if isinstance(state, dict):
        return list(state.get('labels') or ())
    return []


def _render_state(state):
    """state.prompt(), lazily (state sits on cv2); summary fallback."""
    if isinstance(state, str):
        return state
    if not isinstance(state, dict):
        return str(state)
    try:
        import state as world_state
        return world_state.prompt(state)
    except Exception:
        return state.get('summary') or ''


def _typed_sentence(utterance, state=None):
    """Request first, then what the robot sees (state.prompt() rendering)."""
    parts = []
    if utterance and utterance.strip():
        parts.append('The user said: %s' % utterance.strip())
    if state:
        rendered = _render_state(state)
        if rendered:
            parts.append('The robot currently sees:\n%s' % rendered)
    if not parts:
        parts.append('The robot has no state and no request yet.')
    return '\n\n'.join(parts)


def _answers_of(raw):
    """The answers mapping, tolerating a fake that returns it flat."""
    if not isinstance(raw, dict):
        return {}
    answers = raw.get('answers')
    if isinstance(answers, dict):
        return answers
    if 'action' in raw and isinstance(raw.get('action'), dict):
        return raw
    return {}


def _probabilities(answer):
    probs = (answer or {}).get('probabilities') or {}
    out = {}
    for label, p in probs.items():
        try:
            out[label] = float(p)
        except (TypeError, ValueError):
            continue
    return out


def _candidates(answer):
    return [dict(intent=label, probability=p)
            for label, p in sorted(_probabilities(answer).items(),
                                   key=lambda kv: -kv[1])]


def _margin(answer):
    """Top minus runner-up; explicit margin field wins; None if unreported."""
    if not answer:
        return None
    explicit = answer.get('margin')
    if explicit is not None:
        try:
            return float(explicit)
        except (TypeError, ValueError):
            pass
    values = sorted(_probabilities(answer).values(), reverse=True)
    if not values:
        return None
    return values[0] if len(values) == 1 else values[0] - values[1]


def _confidence(answer):
    """Calibrated confidence to report. Reported, never gated on."""
    if not answer:
        return None
    for value in (answer.get('answer_confidence'),
                  _probabilities(answer).get(answer.get('choice')),
                  answer.get('confidence')):
        if value is not None:
            try:
                return float(value)
            except (TypeError, ValueError):
                continue
    return None


def _abstains(answer):
    if not answer:
        return True
    if answer.get('abstain'):
        return True
    if answer.get('abstention') in ('abstained', 'unevaluated'):
        return True
    if answer.get('route') == 'review':
        return True
    return False


def _route_of(answer):
    route = (answer or {}).get('route')
    if route in ('auto', 'review'):
        return route
    return 'review' if _abstains(answer) else 'auto'


def _slot_value(answers, slot, intent, allowed):
    """Slot only if intent needs it, Laya committed, choice in vocabulary."""
    if slot not in actions.ACTIONS[intent]['args']:
        return None
    answer = answers.get(slot)
    if not answer or _abstains(answer):
        return None
    choice = answer.get('choice')
    if choice is None or (allowed is not None and choice not in allowed):
        return None
    return choice


def _is_emergency(utterance):
    """Un-negated whole-word stop/halt/freeze. 'stopwatch'/'don't stop' no."""
    words = _WORD_RE.findall((utterance or '').lower())
    for i, word in enumerate(words):
        if word not in _EMERGENCY_WORDS:
            continue
        if any(w in _NEGATION_WORDS for w in words[max(0, i - 2):i]):
            continue
        return True
    return False


def _is_self_location(utterance):
    """A question about where the robot itself is: 'where are you', 'where am
    I', 'what room are you in', 'where is the robot'.

    Whole-word pattern, like ``_is_emergency``: it is a phrasing rule, not
    a substring test, and it must not swallow 'where is the cup' or
    'tell me what you saw'. See ``_self_location_result`` for why these
    questions are short-circuited instead of being given to the model.
    """
    text = (utterance or '').lower()
    return any(rx.search(text) for rx in _SELF_LOCATION_RES)


def _base_result(intent, confidence=None, margin=None, route=None,
                 candidates=(), unsupported=False, command=None,
                 reason=None, raw=None):
    return {
        'intent': intent,
        'args': {'room': None, 'object': None, 'task': None},
        'confidence': confidence,
        'margin': margin,
        'route': route,
        'candidates': list(candidates),
        'unsupported': bool(unsupported),
        'command': command,
        'reason': reason,
        'raw': raw if raw is not None else {},
    }


def _emergency_result(utterance):
    return _base_result(
        'stop', confidence=1.0, margin=1.0, route='auto',
        candidates=[dict(intent='stop', probability=1.0)],
        reason='emergency stop word in %r; model not consulted' % utterance,
        raw={})


def _self_location_result(utterance):
    """Terminal answer for a question about the robot's own location.

    It is a ``report`` (terminal, no ``command``) rather than a new ninth
    label: ``actions.ACTIONS`` is the proposal's eight-action vocabulary and
    ``test_actions.py`` pins it, and nothing in it means "say where you
    are". ``args['task'] = 'self_location'`` marks the turn so
    ``loop.reply`` answers from what the state actually holds - ``room`` is
    the waypoint of the last scan and ``state.py`` has no pose (no x/y, no
    yaw), so a look cannot answer "where are you". Answering it honestly
    means saying so, not driving to the living room to scan a table.
    """
    return _base_result(
        'report', confidence=1.0, margin=1.0, route='auto',
        candidates=[dict(intent='report', probability=1.0)],
        reason=('self-location question in %r; model not consulted - this '
                'stack has no pose in its state, so a look cannot answer it')
               % utterance,
        raw={})


def _self_location(outcome):
    """Mark an outcome as the self-location short-circuit (args.task)."""
    outcome['args']['task'] = 'self_location'
    return outcome


def _finalize(utterance, raw, state=None):
    """Shape one raw Laya result into the public contract."""
    answers = _answers_of(raw)
    answer = answers.get('action') or {}
    candidates = _candidates(answer)
    confidence = _confidence(answer)
    margin = _margin(answer)
    route = _route_of(answer) if answer else 'review'
    choice = answer.get('choice')
    verbatim = copy.deepcopy(raw) if isinstance(raw, dict) else raw

    def clarify(reason):
        return _base_result('ask_clarification', confidence=confidence,
                            margin=margin, route=route,
                            candidates=candidates, reason=reason,
                            raw=verbatim)

    if not answer:
        return clarify('Laya returned no answer for the action question')
    if choice not in actions.ACTIONS:
        return clarify('Laya choice %r is not in the action vocabulary'
                       % (choice,))
    # The gate: route first, then margin. Never a bare confidence number.
    if route == 'review' or _abstains(answer):
        return clarify('Laya routed this to review (abstain or a conformal '
                       'set holding more than one option); asking instead '
                       'of guessing')
    if margin is not None and margin < MIN_MARGIN:
        return clarify('runner-up margin %.3f is under %.2f; asking '
                       'instead of guessing' % (margin, MIN_MARGIN))

    result = _base_result(choice, confidence=confidence, margin=margin,
                          route=route, candidates=candidates, raw=verbatim)
    result['args']['room'] = _slot_value(answers, 'room', choice,
                                         actions.ROOM_SLOTS)
    result['args']['object'] = _slot_value(answers, 'object', choice, None)
    if not actions.available(choice):
        result['unsupported'] = True
        result['reason'] = '%s is in the vocabulary, but %s' % (
            choice, actions.CAPABILITY[actions.ACTIONS[choice]['capability']])
    result['command'] = actions.to_command(choice, result['args'])
    return result


def resolve(utterance, state=None, agent=None):
    """Resolve one typed sentence to one robot action.

    ``state`` is the JSON dict from ``state.py`` (or None); ``agent`` is an
    injected Laya-compatible agent, defaulting to the lazily built,
    per-process cached ``laya.Agent()``. Result keys: intent, args
    (room/object/task), confidence, margin, route, candidates, unsupported,
    command, reason, raw. One Laya call per utterance.
    """
    if utterance is None or not str(utterance).strip():
        return _base_result('ask_clarification', route='review',
                            reason='empty utterance; nothing to resolve')
    if _is_emergency(utterance):
        return _emergency_result(utterance)
    if _is_self_location(utterance):
        return _self_location(_self_location_result(utterance))
    agent = agent if agent is not None else _default_agent()
    text = _typed_sentence(utterance, state)
    questions = actions.questions(_candidate_labels(state))
    raw = _call(agent, text, questions)
    return _finalize(utterance, raw, state)


def classify_batch(utterances, state=None, agent=None):
    """Resolve many utterances reusing one agent (predict_batch if offered).

    Results stay in input order; emergency/empty/self-location utterances
    short-circuit locally. An empty batch returns [] without loading a model.
    """
    utterances = list(utterances or ())
    if not utterances:
        return []
    agent = agent if agent is not None else _default_agent()
    questions = actions.questions(_candidate_labels(state))
    results = [None] * len(utterances)
    pending, texts = [], []
    for i, utterance in enumerate(utterances):
        if utterance is None or not str(utterance).strip():
            results[i] = _base_result(
                'ask_clarification', route='review',
                reason='empty utterance; nothing to resolve')
        elif _is_emergency(utterance):
            results[i] = _emergency_result(utterance)
        elif _is_self_location(utterance):
            results[i] = _self_location(_self_location_result(utterance))
        else:
            pending.append(i)
            texts.append(_typed_sentence(utterance, state))
    if not pending:
        return results
    raws = _call_batch(agent, texts, questions)
    if raws is None:
        for i in pending:
            results[i] = resolve(utterances[i], state=state, agent=agent)
        return results
    for i, raw in zip(pending, raws):
        results[i] = _finalize(utterances[i], raw, state)
    return results
