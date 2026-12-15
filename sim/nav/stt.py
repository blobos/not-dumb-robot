"""Speech in: turn a spoken utterance into the text ``loop.step()`` eats.

    User (Whisper) -> text -> Laya (resolve) -> ... -> loop.reply() -> ears

STT's whole job is producing text; it chooses nothing. Laya still makes
every action decision, so a misheard word lands in exactly the same
resolver (review route, confidence, clarifications) as a mistyped one -
the speech layer adds no policy of its own. What it deliberately adds,
because a misheard command must never silently drive the robot, is a
gate in ``loop._main``: the transcript is always shown, an empty or
garbage one is re-asked instead of executed (``is_usable`` below), and
anything heard needs an explicit "yes" before it moves (``--yes``
skips that, for file runs).

Boundary (the load-bearing decision): this module runs inside the Laya
venv (``.venv``, which ``setup_laya.sh`` owns and which must stay exactly
as that script leaves it) but imports nothing audio. Transcription is a
subprocess in ``.venv-audio`` running this same file with ``_worker``
as argv - ``.venv-audio/bin/python sim/nav/stt.py _worker <wav> <model>``
- which is the only place ``faster_whisper`` is imported. Recording is
``arecord`` (fixed clip), again a subprocess. The sibling lane mirrors
it: ``tts.py`` shells into ``.venv-tts``. A shared venv was rejected:
faster-whisper/ctranslate2/av and piper churn against the Laya env's
torch stack (``setup_all.sh`` already splits lanes for exactly this
reason), and with subprocess seams an audio failure can only ever mean
"no transcript this turn", never a broken loop environment.

Injectable seams (this host is a PC driving the sim; no verified mic):
``record_fn(out_path, seconds, device)`` and
``transcribe_fn(wav_path, model) -> str``; ``listen()`` takes both.
Tests fake both, and ``--wav`` transcribes a file, so everything except
the physical act of speaking is testable without a microphone.

Failure contract: failures raise ``STTError`` with a plain-English
message. STT is opt-in (``--voice``/``--wav``), so unlike the prose/TTS
lanes it may fail loudly - ``loop._main`` catches it, prints it, and
executes nothing. Nothing here ever falls back to executing silence.

Env vars (all optional):

    ROBOT_STT_MODEL    whisper model (default ``base.en``, matching
                       setup_all.sh; CPU/int8 there for GPU reasons).
    ROBOT_STT_PYTHON   audio venv python (default <repo>/.venv-audio/bin/python).
    ROBOT_STT_DEVICE   arecord device (default: ALSA default).
    ROBOT_STT_SECONDS  default clip length for --voice (default 5).

As a CLI it only transcribes files (no mic, no sim needed to check a
recording): ``python3 sim/nav/stt.py clip.wav [more.wav ...]``.
"""

import os
import shutil
import subprocess
import sys
import tempfile
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))

__all__ = ['listen', 'transcribe', 'record', 'is_usable', 'STTError',
           'MODEL', 'DEFAULT_SECONDS']

MODEL = 'base.en'
DEFAULT_SECONDS = 5
_TIMEOUT_S = 600  # includes first-run model load; a hung whisper must end


class STTError(RuntimeError):
    """No transcript this turn (missing venv/model/device, bad audio...)."""


def _audio_python():
    return (os.environ.get('ROBOT_STT_PYTHON')
            or os.path.join(ROOT, '.venv-audio', 'bin', 'python'))


def _model(model=None):
    return model or os.environ.get('ROBOT_STT_MODEL') or MODEL


def default_seconds():
    """Clip length for --voice: ROBOT_STT_SECONDS or DEFAULT_SECONDS."""
    try:
        seconds = int(os.environ.get('ROBOT_STT_SECONDS') or DEFAULT_SECONDS)
    except ValueError:
        return DEFAULT_SECONDS
    return seconds if seconds > 0 else DEFAULT_SECONDS


def _worker(argv):
    """Runs ONLY under .venv-audio: faster-whisper turns a WAV into stdout.

    The one place faster_whisper is imported. CPU/int8 mirrors
    setup_all.sh (deterministic, and no fight with a resident Qwen for
    the GPU). The av<17 pin lives in setup_all.sh; if it ever drifts,
    the mismatch surfaces here at runtime and returns exit 1, which the
    caller turns into an STTError - never into an executed command.
    """
    wav_path, model = argv[0], argv[1] if len(argv) > 1 else MODEL
    try:
        from faster_whisper import WhisperModel
    except ImportError as exc:
        print('faster-whisper unavailable in this venv: %s' % exc,
              file=sys.stderr)
        return 1
    try:
        whisper = WhisperModel(model, device='cpu', compute_type='int8')
        segments, _info = whisper.transcribe(wav_path)
        print(' '.join(seg.text for seg in segments).strip())
    except Exception as exc:  # model load, decode (av pin), ...
        print('%s: %s' % (type(exc).__name__, exc), file=sys.stderr)
        return 1
    return 0


def _stderr_tail(proc):
    lines = [ln.strip() for ln in (proc.stderr or '').splitlines() if ln.strip()]
    return lines[-1] if lines else 'exit %d' % proc.returncode


def _transcribe_subprocess(wav_path, model):
    """``.venv-audio/bin/python stt.py _worker <wav> <model>`` -> text."""
    if not os.path.exists(wav_path):
        raise STTError('no such audio file: %s' % wav_path)
    python = _audio_python()
    if not os.path.exists(python):
        raise STTError('audio venv missing (%s); run ./sim/setup_all.sh '
                       'or set ROBOT_STT_PYTHON' % python)
    cmd = [python, os.path.abspath(__file__), '_worker', str(wav_path), model]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True,
                              timeout=_TIMEOUT_S)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise STTError('transcription failed to run (%s)' % exc)
    if proc.returncode != 0:
        raise STTError('transcription failed in .venv-audio: %s'
                       % _stderr_tail(proc))
    return ' '.join((proc.stdout or '').split())

def default_record(out_path, seconds, device=None):
    """Record one fixed-length clip with arecord (16 kHz mono WAV).

    Fixed duration on purpose: no voice-activity library exists in this
    stack, and the empty/garbage gate plus the confirm prompt absorb a
    clip that stopped early or late. Injected/faked in tests rather
    than exercised against this host's (unverified) microphones.
    """
    arecord = shutil.which('arecord')
    if arecord is None:
        raise STTError('arecord not found - cannot record; use --wav '
                       'with a recorded file instead')
    cmd = [arecord, '-q', '-t', 'wav', '-f', 'S16_LE', '-r', '16000',
           '-c', '1', '-d', str(int(seconds))]
    dev = device or os.environ.get('ROBOT_STT_DEVICE')
    if dev:
        cmd[1:1] = ['-D', dev]
    cmd.append(str(out_path))
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True,
                              timeout=int(seconds) + 30)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise STTError('recording failed (%s)' % exc)
    if proc.returncode != 0 or not os.path.exists(out_path):
        detail = _stderr_tail(proc) if proc.returncode else 'no file written'
        raise STTError('recording failed: %s (set ROBOT_STT_DEVICE)' % detail)
    return str(out_path)


def record(seconds=None, device=None, path=None):
    """One fixed-length clip to ``path`` (a temp WAV when omitted)."""
    if path:
        return default_record(path, seconds or default_seconds(), device)
    fd, tmp = tempfile.mkstemp(suffix='.wav', prefix='robot-listen-')
    os.close(fd)
    try:
        return default_record(tmp, seconds or default_seconds(), device)
    except Exception:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


# Whisper's classic silence/noise hallucinations, matched on the
# punctuation-stripped lowercase form. A real command containing one of
# these *as the whole transcript* is still refused; the user re-speaks
# or types. The speech layer may refuse text; it may never rewrite it.
_HALLUCINATIONS = frozenset({
    'thank you', 'thanks for watching', 'thank you for watching',
    'please subscribe', 'subscribe', 'you', 'bye', 'okay', 'bye bye',
})


def is_usable(transcript):
    """True when a transcript may reach Laya at all (still needs confirm).

    False for empty text, punctuation-only noise, a bare whisper
    hallucination, and word salad (no word repeated enough to look like
    language rather than a noise burst). This is a safety gate, not
    understanding: anything plausible passes through untouched.
    """
    words = ''.join(ch if ch.isalnum() or ch.isspace() else ' '
                    for ch in (transcript or '')).lower().split()
    if not words:
        return False
    if ' '.join(words) in _HALLUCINATIONS:
        return False
    if len(words) > 8:
        # A noise burst decodes to a long run of distinct tokens; real
        # speech repeats ("...", "the"...) and common commands are short
        # ("go to the kitchen" has no repeat yet is plainly language).
        # Only long salad is refused here - the confirm prompt in
        # loop._main is the backstop for everything plausible-but-wrong.
        top = Counter(words).most_common(1)[0][1]
        if top < 2 and len(set(words)) == len(words):
            return False
    return True


def transcribe(wav_path, model=None, transcribe_fn=None):
    """Transcript of an existing WAV file (the --wav path)."""
    fn = transcribe_fn or _transcribe_subprocess
    return ' '.join(str(fn(wav_path, _model(model)) or '').split())


def listen(seconds=None, device=None, model=None, record_fn=None,
           transcribe_fn=None, input_fn=input, print_fn=print,
           max_attempts=2):
    """Speak -> show -> (re-ask) -> confirmed transcript, or '' to abort.

    ``record_fn(out_path, seconds, device) -> path`` and
    ``transcribe_fn(wav_path, model) -> str`` are the injectable seams;
    defaults: arecord and the .venv-audio subprocess. Every attempt's
    transcript is printed before any decision (confirm drives
    ``input_fn(prompt) -> str``, default ``input``); an empty/unusable
    transcript re-records up to ``max_attempts`` (default 2) instead of
    executing. ``--yes`` in loop.py skips the confirm on the *file*
    path only; the mic path always confirms, always shows.
    """
    rec = record_fn or default_record
    done = transcribe_fn or _transcribe_subprocess
    model = _model(model)
    secs = seconds or default_seconds()
    for attempt in range(1, max_attempts + 1):
        fd, wav_path = tempfile.mkstemp(
            suffix='.wav', prefix='robot-listen-')
        os.close(fd)
        try:
            try:
                path = rec(wav_path, secs, device) or wav_path
                transcript = ' '.join(
                    str(done(path, model) or '').split())
            except STTError:
                raise
            except Exception as exc:  # a failing seam is STT failing
                raise STTError('%s: %s' % (type(exc).__name__, exc))
            print_fn('you (heard): %s' % (transcript or '(nothing)'))
            if not is_usable(transcript):
                if attempt < max_attempts:
                    print_fn('I could not make that out - please try again.')
                continue
            answer = input_fn('run "%s"? [y/N] ' % transcript)
            if str(answer).strip().lower() in ('y', 'yes'):
                return transcript
            print_fn('Okay, not running that.')
            return ''
        finally:
            try:
                os.unlink(wav_path)
            except OSError:
                pass
    print_fn('I still could not make that out - nothing run. '
             'Type the command instead.')
    return ''


def _main(argv):
    """CLI: transcribe files; ``_worker`` is the .venv-audio entry point."""
    if argv and argv[0] == '_worker':
        return _worker(argv[1:])
    if not argv or argv[0] in ('-h', '--help'):
        print('usage: stt.py [--model NAME] <clip.wav> [clip2.wav ...]\n'
              'Transcribe WAV file(s) with .venv-audio faster-whisper.\n'
              'The robot loop uses --voice/--wav in loop.py instead.')
        return 0 if argv else 2
    model = None
    paths = list(argv)
    if paths[0] == '--model':
        if len(paths) < 2:
            print('error: --model needs a name', file=sys.stderr)
            return 2
        model, paths = paths[1], paths[2:]
    failures = 0
    for path in paths:
        try:
            text = transcribe(path, model=model)
            print('%s: %s' % (path, text or '(nothing)'))
        except STTError as exc:
            print('%s: error: %s' % (path, exc), file=sys.stderr)
            failures += 1
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
