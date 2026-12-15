"""Checks the audio lanes: speech in (stt.py), speech out (tts.py), gates.

Run offline - no microphone, no sim, no optional venv required:

    python3 -m pytest sim/nav/test_audio.py -v

The fake seams are the whole point on this host (a PC driving the sim,
with no verified mic): ``record_fn``/``transcribe_fn`` stand in for
arecord and ``.venv-audio``, ``runner``/``which`` for ``.venv-tts`` and
the audio players, and ``loop.step`` is replaced by a spy. Pinned:
an empty/garbage transcript never reaches step(); a usable one is
shown and confirmed first (rejection executes nothing); a failed STT
(runner error) executes nothing; TTS off and TTS broken both leave
reply()'s sentence printed and the turn alive; ROBOT_TTS=0 beats
--speak; nothing here imports faster_whisper/piper in the Laya venv.

The live round trip skips unless both venvs and the piper voice are
present, so the base suite stays green on a machine with no audio:

    ROBOT_AUDIO_LIVE=1 python3 -m pytest sim/nav/test_audio.py -k live -v
"""

import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import loop  # noqa: E402
import stt  # noqa: E402
import tts  # noqa: E402


@pytest.fixture(autouse=True)
def _clean_env(monkeypatch):
    """Hermetic: no developer ROBOT_TTS*/ROBOT_LLM* may flip these tests."""
    for var in ('ROBOT_TTS', 'ROBOT_TTS_VOICE', 'ROBOT_TTS_PYTHON',
                'ROBOT_TTS_TIMEOUT', 'ROBOT_LLM'):
        monkeypatch.delenv(var, raising=False)
    monkeypatch.setenv('ROBOT_LLM', '0')  # reply() = deterministic template


def _proc(returncode=0, stdout='', stderr=''):
    return subprocess.CompletedProcess([], returncode,
                                       stdout=stdout, stderr=stderr)


def _fake_runner(calls=None, synth_rc=0, play_rc=0, synth_exc=None):
    """Fake subprocess.run: synth (tts _worker cmds) vs play (players)."""
    def _run(cmd, timeout=None):
        if calls is not None:
            calls.append(list(cmd))
        if '_worker' in cmd:
            if synth_exc:
                raise synth_exc
            if synth_rc == 0:  # the worker writes the wav argument
                wav = cmd[cmd.index('_worker') + 2]
                with open(wav, 'wb') as fh:
                    fh.write(b'RIFFfake')
            return _proc(synth_rc, stderr='TTS: boom' if synth_rc else '')
        return _proc(play_rc, stderr='player boom' if play_rc else '')
    return _run


def _fake_which(name):
    return '/usr/bin/ffplay' if name == 'ffplay' else None


# --------------------------------------------------------------- is_usable

@pytest.mark.parametrize('text', [
    '', '   ', '...', '?!', 'thank you', 'Thank you!', 'subscribe',
    'alpha bravo charlie delta echo foxtrot golf hotel india',  # long salad
])
def test_is_usable_rejects_empty_and_garbage(text):
    assert stt.is_usable(text) is False


@pytest.mark.parametrize('text', [
    "what's on the table",
    'go to the kitchen',
    'stop',
    'I can see a cup, a plate, an apple and a fork in the kitchen.',
])
def test_is_usable_accepts_real_commands(text):
    assert stt.is_usable(text) is True


# ------------------------------------------------------------- stt.listen

def _listen(transcripts, answers):
    """listen() over fakes; returns (text, printed_lines)."""
    queue = list(transcripts)
    printed = []
    got = stt.listen(
        record_fn=lambda path, secs, dev: path,
        transcribe_fn=lambda path, model: queue.pop(0),
        input_fn=lambda prompt: answers.pop(0),
        print_fn=printed.append)
    return got, printed


def test_listen_empty_transcript_reasks_then_runs_confirmed():
    got, printed = _listen(['', "what's on the table"], ['y'])
    assert got == "what's on the table"
    assert any('nothing' in ln for ln in printed)  # empty was shown
    assert any('try again' in ln for ln in printed)  # ...and re-asked


def test_listen_garbage_twice_runs_nothing():
    got, printed = _listen(['', '...'], [])
    assert got == ''
    assert any('nothing run' in ln for ln in printed)


def test_listen_user_saying_no_runs_nothing():
    got, printed = _listen(["what's on the table"], ['n'])
    assert got == ''
    assert any('not running' in ln for ln in printed)


# --------------------------------------------------------- loop gate (CLI)

class _Spy(object):
    """Stands in for loop.step: records calls, returns a canned result."""

    def __init__(self):
        self.calls = []

    def __call__(self, utterance, state=None):
        self.calls.append(utterance)
        return dict(intent='report', args={}, state=dict(
            summary='in the kitchen: centre apple', room='kitchen',
            objects=[dict(label='apple')], labels=['apple'], missing=[]),
            next='done', executed=False)


def _patched_step(monkeypatch):
    spy = _Spy()
    monkeypatch.setattr(loop, 'step', spy)
    return spy


def test_wav_garbage_transcript_executes_nothing(monkeypatch, capsys):
    """The core safety pin: garbage in -> step() is never called."""
    spy = _patched_step(monkeypatch)
    monkeypatch.setattr(stt, 'transcribe', lambda path, model=None: '')
    code = loop._main(['--wav', 'clip.wav', '--yes'])
    assert code == 2
    assert spy.calls == []
    assert 'nothing run' in capsys.readouterr().out


def test_wav_good_transcript_confirmed_then_runs(monkeypatch, capsys):
    spy = _patched_step(monkeypatch)
    monkeypatch.setattr(stt, 'transcribe',
                        lambda path, model=None: "what's on the table")
    monkeypatch.setattr('builtins.input', lambda prompt='': 'y')
    code = loop._main(['--wav', 'clip.wav'])
    assert code == 0
    assert spy.calls == ["what's on the table"]  # unchanged, for Laya
    out = capsys.readouterr().out
    assert "what's on the table" in out  # transcript was shown
    assert 'centre apple' in out        # reply() sentence printed


def test_wav_user_rejects_transcript_executes_nothing(monkeypatch):
    spy = _patched_step(monkeypatch)
    monkeypatch.setattr(stt, 'transcribe',
                        lambda path, model=None: 'go to the kitchen')
    monkeypatch.setattr('builtins.input', lambda prompt='': 'n')
    assert loop._main(['--wav', 'clip.wav']) == 2
    assert spy.calls == []


def test_wav_yes_skips_prompt_but_not_the_gate(monkeypatch):
    spy = _patched_step(monkeypatch)
    monkeypatch.setattr(stt, 'transcribe',
                        lambda path, model=None: 'go to the kitchen')
    monkeypatch.setattr('builtins.input',
                        lambda prompt='': (_ for _ in ()).throw(
                            AssertionError('must not prompt with --yes')))
    assert loop._main(['--wav', 'clip.wav', '--yes']) == 0
    assert spy.calls == ['go to the kitchen']
    # ...and garbage is still refused even with --yes:
    monkeypatch.setattr(stt, 'transcribe', lambda path, model=None: '...')
    assert loop._main(['--wav', 'clip.wav', '--yes']) == 2
    assert spy.calls == ['go to the kitchen']  # unchanged


def test_stt_failure_executes_nothing_and_reports(monkeypatch, capsys):
    spy = _patched_step(monkeypatch)

    def boom(path, model=None):
        raise stt.STTError('transcription failed in .venv-audio: boom')
    monkeypatch.setattr(stt, 'transcribe', boom)
    assert loop._main(['--wav', 'clip.wav', '--yes']) == 2
    assert spy.calls == []
    err = capsys.readouterr().err
    assert 'nothing run' in err


def test_voice_empty_heard_executes_nothing(monkeypatch, capsys):
    """--voice path: fake record+transcribe, silence heard, zero steps."""
    spy = _patched_step(monkeypatch)
    monkeypatch.setattr(stt, 'default_record',
                        lambda path, secs, dev=None: path)
    monkeypatch.setattr(stt, '_transcribe_subprocess',
                        lambda path, model: '')
    # listen uses the real input for confirm only; garbage never reaches it.
    monkeypatch.setattr('builtins.input',
                        lambda prompt='': (_ for _ in ()).throw(
                            AssertionError('no confirm on garbage')))
    assert loop._main(['--voice']) == 2
    assert spy.calls == []
    assert 'nothing' in capsys.readouterr().out


# ------------------------------------------------------------------- TTS out

def test_tts_disabled_path_still_prints_reply(monkeypatch, capsys):
    """ROBOT_TTS off: reply() text prints, no synth, no crash (the pin)."""
    spy = _patched_step(monkeypatch)
    calls = []
    monkeypatch.setattr(tts, 'enabled', lambda: False)
    code = loop._main(["what's on the table"])
    assert code == 0
    assert spy.calls == ["what's on the table"]
    assert 'centre apple' in capsys.readouterr().out


def test_tts_speak_flag_voices_whatwas_printed(monkeypatch, capsys):
    spy = _patched_step(monkeypatch)
    calls = []
    monkeypatch.setattr(tts, '_default_runner', _fake_runner(calls))
    monkeypatch.setattr(tts, '_find_voice', lambda voice=None: '/fake/voice.onnx')
    monkeypatch.setattr(tts.shutil, 'which', _fake_which)
    code = loop._main(["what's on the table", '--speak'])
    assert code == 0
    out = capsys.readouterr().out
    assert 'centre apple' in out  # printed regardless of TTS outcome
    worker = [c for c in calls if '_worker' in c]
    assert worker and 'centre apple' in worker[0][-1]  # spoke reply()'s text


def test_tts_broken_lane_fails_soft_and_prints(monkeypatch, capsys):
    """Missing venv/player/device: sentence printed, exit 0, no raise."""
    spy = _patched_step(monkeypatch)
    monkeypatch.setattr(tts, '_tts_python', lambda: '/nonexistent/python')
    monkeypatch.setattr(tts, '_find_voice', lambda voice=None: '/fake/v.onnx')
    code = loop._main(["what's on the table", '--speak'])
    assert code == 0
    captured = capsys.readouterr()
    assert 'centre apple' in captured.out
    assert 'TTS:' in captured.err


def test_tts_speak_soft_failures_never_raise(tmp_path, capsys):
    voice = tmp_path / 'voice.onnx'
    voice.write_bytes(b'x')
    # synthesis timeout
    assert tts.speak('hello', voice=str(voice), force=True,
                     runner=_fake_runner(synth_exc=subprocess.TimeoutExpired(
                         ['x'], 1)),
                     which=_fake_which) is False
    # no player at all
    assert tts.speak('hello', voice=str(voice), force=True,
                     runner=_fake_runner(),
                     which=lambda name: None) is False
    # everything works -> spoken
    assert tts.speak('hello', voice=str(voice), force=True,
                     runner=_fake_runner(), which=_fake_which) is True
    assert 'TTS:' in capsys.readouterr().err


def test_tts_env_off_beats_speak_flag(monkeypatch, tmp_path):
    monkeypatch.setenv('ROBOT_TTS', '0')
    voice = tmp_path / 'voice.onnx'
    voice.write_bytes(b'x')
    calls = []
    assert tts.speak('hello', voice=str(voice), force=True,
                     runner=_fake_runner(calls), which=_fake_which) is False
    assert calls == []


def test_audio_modules_import_no_heavy_stack():
    """Importing stt/tts/loop must load no whisper/piper/torch stack.

    Runs in a fresh interpreter on purpose: in the shared pytest
    process, sibling suites (test_resolve etc.) may already have
    imported torch legitimately - that says nothing about *these*
    modules. The subprocess is the honest version of the claim.
    """
    code = (
        'import sys; sys.path.insert(0, %r)\n'
        'import loop, stt, tts\n'
        'bad = [m for m in ("faster_whisper", "piper_tts", "piper", '
        '"cv2", "torch", "ctranslate2", "av", "onnxruntime") '
        'if m in sys.modules]\n'
        'assert not bad, bad\n' % HERE)
    proc = subprocess.run([sys.executable, '-c', code],
                          capture_output=True, text=True, timeout=30)
    assert proc.returncode == 0, proc.stderr


# ------------------------------------------------------------- live round trip

_ATS = os.path.join(tts.ROOT, '.venv-tts', 'bin', 'python')
_AUDIO_PY = os.path.join(stt.ROOT, '.venv-audio', 'bin', 'python')
_LIVE_SENTENCE = ("I can see a cup, a plate, an apple and a fork "
                  "in the kitchen.")


@pytest.mark.skipif(os.environ.get('ROBOT_AUDIO_LIVE') != '1',
                    reason='opt-in live round trip: set ROBOT_AUDIO_LIVE=1')
def test_live_piper_whisper_round_trip(tmp_path):
    """piper speaks, whisper hears it back - the manual proof, automated.

    Skips cleanly when any lane is absent (venv, voice, whisper model),
    so the default suite never needs audio hardware. The WAV is
    generated at test time (~100-300 KB for one sentence): too big and
    too brittle to commit, and generation is exactly what setup_all.sh
    already proves. Asserts the transcript is usable speech - not the
    exact sentence, which ASR need not reproduce character-for-character.
    """
    voice = tts._find_voice()
    if not (os.path.exists(_ATS) and os.path.exists(_AUDIO_PY) and voice):
        pytest.skip('tts/audio venv or piper voice missing; '
                    'run ./sim/setup_all.sh')
    wav_path = str(tmp_path / 'roundtrip.wav')
    synth = subprocess.run(
        [_ATS, os.path.abspath(tts.__file__), '_worker',
         voice, wav_path, _LIVE_SENTENCE],
        capture_output=True, text=True, timeout=120)
    if synth.returncode != 0:
        pytest.skip('piper worker failed here: %s'
                    % (synth.stderr or '').strip()[-200:])
    assert os.path.getsize(wav_path) > 1000  # real audio, not an empty WAV
    transcript = stt.transcribe(wav_path)
    assert stt.is_usable(transcript), transcript
    lowered = transcript.lower()
    hits = sum(word in lowered for word in
               ('cup', 'plate', 'apple', 'fork', 'kitchen'))
    assert hits >= 4, transcript  # the sentence, allowing ASR wobble



