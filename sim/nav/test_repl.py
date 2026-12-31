"""The REPL in loop.py: how a turn is interrupted, and how the prompt is left.

Run offline, no sim, no checkpoint, no torch:

    python3 -m pytest sim/nav/test_repl.py -v

Pins the presenter-visible contract in Docs/Demo-Walkthrough.md: the prompt
says how to leave; Ctrl-C at the prompt leaves cleanly; Ctrl-C during a turn
drops that turn instead of dumping a traceback, never reports it as done, and
returns to the prompt. demo.sh runs this REPL in its own process group, so what
happens here decides whether the demo carries on to stage 7.
"""

import builtins
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import loop  # noqa: E402  (module under test)


@pytest.fixture(autouse=True)
def _prose_lane_off(monkeypatch):
    """Hermetic: the REPL must not reach a live ollama in these tests."""
    monkeypatch.setenv('ROBOT_LLM', '0')


def drive_repl(monkeypatch, keys, turns):
    """Run loop._main([]) with scripted prompt input and a fake _run_turn.

    ``keys`` is a list of what input() returns or raises: a str is the line
    typed, an exception instance (EOFError(), KeyboardInterrupt()) is raised.
    ``turns`` collects every utterance _run_turn is handed. Returns
    (exit_code, prompts_seen).
    """
    it = iter(keys)
    printed = []

    def fake_input(prompt=''):
        printed.append(prompt)
        item = next(it)
        if isinstance(item, BaseException):
            raise item
        return item

    def fake_run_turn(utterance, state, args, step_fn=None, input_fn=input,
                      print_fn=print):
        turns.append(utterance)
        if utterance == 'interrupt me':
            raise KeyboardInterrupt
        print_fn('reply to: %s' % utterance)
        return dict(state=state, next='done'), 0

    monkeypatch.setattr(builtins, 'input', fake_input)
    monkeypatch.setattr(loop, '_run_turn', fake_run_turn)
    code = loop._main([])
    return code, printed



def test_banner_and_prompt_say_how_to_leave(capsys, monkeypatch):
    turns = []
    code, prompts = drive_repl(monkeypatch, [EOFError()], turns)

    assert code == 0 and turns == []
    out = capsys.readouterr().out
    assert 'blank line' in out and 'Ctrl-D' in out and 'Ctrl-C' in out
    # the prompt itself, where the presenter is looking, says it too
    assert any('blank line' in p and 'Ctrl-C' in p for p in prompts)


def test_eof_at_the_prompt_leaves_cleanly(capsys, monkeypatch):
    turns = []
    assert drive_repl(monkeypatch, [EOFError()], turns)[0] == 0
    assert turns == []


def test_ctrl_c_at_the_prompt_leaves_cleanly(capsys, monkeypatch):
    turns = []
    assert drive_repl(monkeypatch, [KeyboardInterrupt()], turns)[0] == 0
    assert turns == []


def test_blank_line_leaves_cleanly(capsys, monkeypatch):
    turns = []
    assert drive_repl(monkeypatch, ['   '], turns)[0] == 0
    assert turns == []


def test_ctrl_c_mid_turn_drops_the_turn_and_returns_to_the_prompt(
        capsys, monkeypatch):
    # The forbidden outcome: a traceback and a dead REPL (which used to take
    # the whole demo with it). The turn must be dropped, not reported as done,
    # and the next turn must still run.
    turns = []
    code, _prompts = drive_repl(
        monkeypatch, ['interrupt me', 'hello', EOFError()], turns)

    out = capsys.readouterr().out
    assert code == 0
    assert turns == ['interrupt me', 'hello']
    assert 'Traceback' not in out and 'KeyboardInterrupt' not in out
    assert 'Stopped that turn' in out
    # the interrupted turn is not claimed as finished, and the next one is real
    assert 'reply to: interrupt me' not in out
    assert 'reply to: hello' in out


def test_a_completed_turn_still_prints_its_reply(capsys, monkeypatch):
    turns = []
    drive_repl(monkeypatch, ['hello', EOFError()], turns)
    assert 'reply to: hello' in capsys.readouterr().out.splitlines()
