"""Speech out: speak whatever ``loop.reply()`` returned. That's all.

``loop.reply()`` is the single source of the sentence - Qwen prose via
``llm.py`` when that lane answers, the deterministic template when it
does not. This module reads that finished sentence and voices it; it
cannot see the state, choose words, or touch an action. Turning the
prose lane on or off (card 7886d's lane) changes the sentence, never
this contract.

Boundary: same subprocess discipline as ``stt.py``, mirrored. This
module runs in the Laya venv and imports no piper; synthesis happens
in ``.venv-tts`` via this file's ``_worker``
(``.venv-tts/bin/python sim/nav/tts.py _worker <voice> <wav> <text>``),
the only place ``piper_tts`` is imported, followed by the first
available player (ffplay/aplay/paplay/pw-play...). Nothing is installed
into ``.venv``; a shared venv was rejected for the same churn reasons
as in stt.py - piper's onnxruntime must never destabilise the Laya env
``setup_laya.sh`` owns.

Failure contract - the reason this lane is safe as an explicit opt-in:
every failure returns False and prints one plain line to stderr; it
never raises into the loop. No audio device, no voice model, a missing
venv, a missing player, a synthesizer error, a playback timeout: the
sentence was already printed by the loop, TTS just could not voice it,
and the turn ends exactly as it would with TTS off. Unlike STT there
is nothing to confirm - speech out moves nothing.

Enablement (opt-in, so ask.sh stays text-first by default):

    ROBOT_TTS=1 / --speak    on (default off)
    ROBOT_TTS=0/false/no/off explicit off
    ROBOT_TTS_VOICE          voice .onnx path (see _voice_candidates)
    ROBOT_TTS_PYTHON         tts venv python (default <repo>/.venv-tts/bin/python)
    ROBOT_TTS_TIMEOUT        hard per-call timeout, seconds (default 60)

As a CLI it voices one sentence: ``python3 sim/nav/tts.py "hello"``
(soft-fails to stderr, exit 1, when it cannot voice the sentence).
"""

import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))

__all__ = ['speak', 'enabled', 'VOICE_NAME']

VOICE_NAME = 'en_US-lessac-medium.onnx'  # setup_all.sh's pinned voice
_DEFAULT_TIMEOUT_S = 60.0
_ON = frozenset({'1', 'true', 'yes', 'on'})
_OFF = frozenset({'0', 'false', 'no', 'off'})  # explicit off beats --speak
# Playback order: ffplay (present here) beats aplay (ALSA route needed).
_PLAYERS = (
    ('ffplay', ('-nodisp', '-autoexit', '-loglevel', 'error')),
    ('paplay', ()),
    ('pw-play', ()),
    ('aplay', ()),
)


def enabled():
    """True only when ROBOT_TTS affirmatively turns the lane on."""
    return os.environ.get('ROBOT_TTS', '').strip().lower() in _ON


def _tts_python():
    return (os.environ.get('ROBOT_TTS_PYTHON')
            or os.path.join(ROOT, '.venv-tts', 'bin', 'python'))


def _timeout_s(timeout):
    if timeout is not None:
        return timeout
    try:
        return float(os.environ['ROBOT_TTS_TIMEOUT'])
    except (KeyError, ValueError):
        return _DEFAULT_TIMEOUT_S


def _voice_candidates(voice=None):
    """Where the voice may live, in order (first existing wins).

    ``ROBOT_TTS_VOICE``/explicit ``voice`` first, then the path
    ``setup_all.sh`` downloads to (``sim/voices/piper/``, gitignored),
    then ``/tmp/piper_voices/`` - where this host's hand-verified
    round trip actually put the model. Read-only: TTS never downloads
    anything and never writes outside a temp WAV.
    """
    paths = []
    if voice:
        paths.append(voice)
    env = os.environ.get('ROBOT_TTS_VOICE')
    if env:
        paths.append(env)
    paths.append(os.path.join(ROOT, 'sim', 'voices', 'piper', VOICE_NAME))
    paths.append(os.path.join('/tmp', 'piper_voices', VOICE_NAME))
    return paths


def _find_voice(voice=None):
    for path in _voice_candidates(voice):
        if path and os.path.exists(path):
            return path
    return None


def _worker(argv):
    """Runs ONLY under .venv-tts: piper synthesizes <text> into <wav>.

    ``TTS: ...`` lines go to stderr and exit is 1 on any failure, so the
    caller (in the Laya venv) needs no piper knowledge - it only reads
    the exit code. Synthesis, never playback, lives here: playback
    devices are a host property, not a venv property.
    """
    if len(argv) < 3:
        print('TTS: worker needs <voice> <wav> <text>', file=sys.stderr)
        return 2
    voice_path, wav_path, text = argv[0], argv[1], argv[2]
    try:
        from piper_tts import PiperVoice  # piper-tts 1.9.1 (see setup_all.sh)
    except ImportError as exc:
        print('TTS: piper unavailable in this venv: %s' % exc,
              file=sys.stderr)
        return 1
    try:
        import wave
        voice = PiperVoice.load(voice_path, use_cuda=False)
        with wave.open(wav_path, 'wb') as wf:
            voice.synthesize_wav(text, wf)
    except Exception as exc:
        print('TTS: %s: %s' % (type(exc).__name__, exc), file=sys.stderr)
        return 1
    return 0


def _fail(reason):
    print('TTS: %s (sentence printed above; continuing)' % reason,
          file=sys.stderr)
    return False


def _synthesize(text, voice_path, wav_path, timeout_s, runner):
    """(.venv-tts subprocess) -> True, or an error string."""
    python = _tts_python()
    if not os.path.exists(python):
        return ('tts venv missing (%s); run ./sim/setup_all.sh or set '
                'ROBOT_TTS_PYTHON' % python)
    cmd = [python, os.path.abspath(__file__), '_worker',
           voice_path, wav_path, text]
    try:
        proc = runner(cmd, timeout=timeout_s)
    except subprocess.TimeoutExpired:
        return 'synthesis timed out after %ss' % timeout_s
    except OSError as exc:
        return 'could not run the tts venv (%s)' % exc
    if proc.returncode != 0 or not os.path.exists(wav_path):
        lines = [ln.strip() for ln in (proc.stderr or '').splitlines()
                 if ln.strip()]
        return lines[-1] if lines else 'synthesis failed (exit %d)' \
            % proc.returncode
    return True


def _play(wav_path, timeout_s, runner, which=None):
    """First available player -> True, or an error string. Never raises."""
    find = which or shutil.which
    for name, flags in _PLAYERS:
        player = find(name)
        if not player:
            continue
        cmd = [player] + list(flags) + [wav_path]
        try:
            proc = runner(cmd, timeout=timeout_s)
        except subprocess.TimeoutExpired:
            return '%s timed out (no audio device responding?)' % name
        except OSError as exc:
            return 'could not run %s (%s)' % (name, exc)
        if proc.returncode != 0:
            return '%s exited %d - no usable audio device?' % (
                name, proc.returncode)
        return True
    return 'no audio player found (ffplay/paplay/pw-play/aplay)'


def _default_runner(cmd, timeout):
    return subprocess.run(cmd, capture_output=True, text=True,
                          timeout=timeout)


def speak(text, voice=None, timeout=None, runner=None, which=None,
          force=False):
    """Voice ``text``; True when spoken, False (with a stderr line) else.

    Soft-failure is the contract: a missing venv/voice/player/device,
    or any subprocess error, returns False and never raises, so the
    loop can call this unconditionally after printing. The lane is on
    when ``enabled()`` (ROBOT_TTS=1) or ``force`` (--speak); an injected
    ``runner``/``which`` also counts as opted in (tests, direct API
    use). ``runner(cmd, timeout) -> CompletedProcess`` and
    ``which(name) -> path|None`` are the injectable seams.
    """
    if os.environ.get('ROBOT_TTS', '').strip().lower() in _OFF:
        return False  # explicit off beats --speak, like ROBOT_LLM=0 in llm.py
    if not (enabled() or force or runner is not None or which is not None):
        return False  # lane off: stay silent; the caller already printed
    flat = ' '.join(str(text or '').split()).strip()
    if not flat:
        return _fail('nothing to say')
    timeout_s = _timeout_s(timeout)
    run = runner or _default_runner
    voice_path = _find_voice(voice)
    if not voice_path:
        return _fail('voice model not found (looked in: %s); '
                     'run ./sim/setup_all.sh'
                     % ', '.join(_voice_candidates(voice)))
    fd, wav_path = tempfile.mkstemp(suffix='.wav', prefix='robot-speak-')
    os.close(fd)
    try:
        made = _synthesize(flat, voice_path, wav_path, timeout_s, run)
        if made is not True:
            return _fail(made)
        played = _play(wav_path, timeout_s, run, which)
        if played is not True:
            return _fail(played)
    except Exception as exc:  # the seam discipline: never crash the loop
        return _fail('%s: %s' % (type(exc).__name__, exc))
    finally:
        try:
            os.unlink(wav_path)
        except OSError:
            pass
    return True


def _main(argv):
    """CLI: voice one sentence (soft-fail: exit 1 when not spoken)."""
    if argv and argv[0] == '_worker':
        return _worker(argv[1:])
    if not argv or argv[0] in ('-h', '--help'):
        print('usage: tts.py "one sentence"\n'
              'Voices a sentence via .venv-tts piper. Soft-fails: the '
              'sentence is meant to be printed by the caller first.')
        return 0 if argv else 2
    return 0 if speak(' '.join(argv), force=True) else 1


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))


