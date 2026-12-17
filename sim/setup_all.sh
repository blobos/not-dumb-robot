#!/usr/bin/env bash
# Install and verify every host component in Docs/Proposal.md, in the pattern
# of sim/setup_laya.sh: one idempotent uv venv per lane, a real check per
# lane, and an end-to-end piper -> whisper round trip at the end.
#
#   ./sim/setup_all.sh                    # all lanes + downloads + checks
#   ./sim/setup_all.sh --cpu              # CPU-only torch builds (laya, vision)
#   ./sim/setup_all.sh --no-model         # skip checkpoint/weight/voice downloads
#   ./sim/setup_all.sh --skip vision,tts  # skip named lane(s):
#                                           #   laya vision audio tts ollama e2e
#
# Why four venvs and not one: the lanes pin incompatible things against each
# other (ultralytics' torch, cTranslate2, piper's onnxruntime churn), and
# laya's working environment must not be destabilised by any of them. Each
# lane gets its own venv so an upgrade in one cannot break another. The
# ollama lane has no venv: it is a system service, verified and never
# installed or pulled by this script.
#
# GPU contention is real on this host. The lane default is qwen3:1.7b (see
# llm.MODEL; commit 35f5cdb reversed the 27b after measurement), which is
# small enough to co-exist. The opt-in qwen3.6:27b is not: with it resident
# it holds ~22 GB of the RTX 4090's 24 GB, and a YOLO CUDA run then fails
# with `CUDA error: CUBLAS_STATUS_ALLOC_FAILED` (device='cpu' succeeds). So
# this script never runs CUDA inference: vision only constructs the model,
# and whisper runs int8 on CPU. Sequence GPU work yourself: unload ollama
# (`ollama stop qwen3.6:27b` if you opted into it) before CUDA
# detection/training, or keep detection on CPU while Qwen is resident.
#
# Honest limit, measured 2026-12-16: installing ultralytics does NOT make
# detection work on this scene. Stock yolo26n.pt on
# sim/captures/nav_scan_kitchen.png reports a single "sports ball 0.51" and
# nothing else (flat-shaded primitives are not COCO). Detection needs a
# model TRAINED on sim data (`gen_dataset.py` + `yolo train`) - see
# sim/README.md "Real object detection (YOLO)". This script only proves the
# lane loads.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
VENV_VISION="$ROOT/.venv-vision"
VENV_AUDIO="$ROOT/.venv-audio"
VENV_TTS="$ROOT/.venv-tts"
WEIGHTS_DIR="$ROOT/sim/weights"
VOICES_DIR="$ROOT/sim/voices/piper"
YOLO_WEIGHTS="$WEIGHTS_DIR/yolo26n.pt"
VOICE_MODEL="$VOICES_DIR/en_US-lessac-medium.onnx"
VOICE_URL="https://huggingface.co/rhasspy/piper-voices/resolve/v1.0.0/en/en_US/lessac/medium"
WHISPER_MODEL="base.en"
OLLAMA_MODEL="${ROBOT_LLM_MODEL:-qwen3:1.7b}"
OLLAMA_URL="${ROBOT_LLM_URL:-http://127.0.0.1:11434}"
BACKEND=auto
WANT_MODEL=1
SKIP=""
FAILED=0

while [ $# -gt 0 ]; do
  case "$1" in
    --cpu) BACKEND=cpu ;;
    --no-model) WANT_MODEL=0 ;;
    --skip)
      shift
      [ $# -gt 0 ] || { echo "error: --skip needs a lane name" >&2; exit 2; }
      SKIP="${SKIP:+$SKIP,}$1" ;;
    # Header = lines 2.. the `set -euo pipefail` line, exclusive: range is
    # derived, not a hardcoded line number, so editing the header cannot
    # silently truncate --help.
    -h|--help)
      sed -n '2,/^set -euo pipefail$/p' "${BASH_SOURCE[0]}" | sed '$d'
      exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
  shift
done

skipped() {
  case ",$SKIP," in
    *",$1,"*) return 0 ;;
    *) return 1 ;;
  esac
}

command -v uv >/dev/null 2>&1 || {
  echo "error: uv is not installed. See https://docs.astral.sh/uv/" >&2
  exit 1
}
# --- laya lane: owned by setup_laya.sh, so delegate rather than duplicate ---
if skipped laya; then
  echo "skipping laya lane (--skip laya)"
else
  echo "=== laya lane (.venv, via sim/setup_laya.sh) ==="
  laya_args=()
  [ "$BACKEND" = cpu ] && laya_args+=(--cpu)
  [ "$WANT_MODEL" = 0 ] && laya_args+=(--no-model)
  "$HERE/setup_laya.sh" ${laya_args[@]+"${laya_args[@]}"}
fi

# --- vision lane: ultralytics in its own venv, weights pinned to sim/weights ---
if skipped vision; then
  echo "skipping vision lane (--skip vision)"
else
  echo
  echo "=== vision lane (.venv-vision, ultralytics) ==="
  if [ ! -d "$VENV_VISION" ]; then
    echo "creating $VENV_VISION"
    uv venv "$VENV_VISION" --python 3.12
  fi

  echo "installing ultralytics (torch backend: $BACKEND)"
  uv pip install --python "$VENV_VISION/bin/python" --torch-backend="$BACKEND" ultralytics

  # Stock weights are a download artefact, not source: YOLO('yolo26n.pt')
  # fetches ~5 MB into the CWD, so the check below chdirs into sim/weights/
  # (gitignored, see .gitignore) to keep the repo root clean.
  mkdir -p "$WEIGHTS_DIR"
  echo "checking the vision lane (weights: $YOLO_WEIGHTS)"
  "$VENV_VISION/bin/python" - "$WEIGHTS_DIR" "$WANT_MODEL" <<'PY'
import os, sys
import torch
import ultralytics
from ultralytics import YOLO

weights_dir, want_model = sys.argv[1], sys.argv[2] == "1"
cuda = torch.cuda.get_device_name(0) if torch.cuda.is_available() else "none"
print(f"  ultralytics {ultralytics.__version__}  torch {torch.__version__}  cuda: {cuda}")

# YOLO('yolo26n.pt') downloads into the CWD when the file is missing, so run
# the construction inside sim/weights/ whether or not it already landed there.
os.chdir(weights_dir)
if not os.path.exists("yolo26n.pt") and not want_model:
    print("  yolo26n.pt absent and --no-model given: download skipped, "
          "model construction skipped (version/import check only)")
    sys.exit(0)

model = YOLO("yolo26n.pt")
names = model.names
first = ", ".join(list(names.values())[:5]) if isinstance(names, dict) else ", ".join(names[:5])
print(f"  yolo26n.pt loaded from {os.path.join(weights_dir, 'yolo26n.pt')}: "
      f"{len(names)} classes (first: {first})")
print("  note: stock COCO weights do not detect this scene - see sim/README.md")
PY
fi
# --- audio lane: faster-whisper, with av pinned below 17 (real gotcha) ---
if skipped audio; then
  echo "skipping audio lane (--skip audio)"
else
  echo
  echo "=== audio lane (.venv-audio, faster-whisper) ==="
  if [ ! -d "$VENV_AUDIO" ]; then
    echo "creating $VENV_AUDIO"
    uv venv "$VENV_AUDIO" --python 3.12
  fi

  # PIN av<17 (measured on this host, 2026-12-16): faster-whisper 1.2.1 with
  # av 19.1.0 installs fine but fails at runtime with
  #   TypeError: open() got an unexpected keyword argument 'metadata_errors'
  # av 16.1.0 works. Do not "fix" this by upgrading faster-whisper blindly;
  # re-verify the round trip below after any bump.
  echo "installing faster-whisper (av<17 pinned)"
  uv pip install --python "$VENV_AUDIO/bin/python" "faster-whisper" "av<17"

  echo "checking the audio lane (whisper model: $WHISPER_MODEL, cpu/int8)"
  "$VENV_AUDIO/bin/python" - "$WHISPER_MODEL" "$WANT_MODEL" <<'PY'
import sys
from importlib.metadata import version
import av
import ctranslate2
from faster_whisper import WhisperModel

model_name, want_model = sys.argv[1], sys.argv[2] == "1"
print(f"  faster-whisper {version('faster-whisper')}  ctranslate2 {ctranslate2.__version__}  av {av.__version__}")

# int8 on CPU on purpose: deterministic, and it does not compete with a
# resident Qwen for the GPU (see the header note on contention).
try:
    WhisperModel(model_name, device="cpu", compute_type="int8",
                 local_files_only=not want_model)
except Exception as exc:
    if want_model:
        raise
    print(f"  {model_name} not cached locally and --no-model given: load skipped ({exc})")
    sys.exit(0)
print(f"  whisper {model_name} loaded (device=cpu, compute=int8)")
PY
fi

# --- tts lane: piper-tts in its own venv, voice under sim/voices/ ---
if skipped tts; then
  echo "skipping tts lane (--skip tts)"
else
  echo
  echo "=== tts lane (.venv-tts, piper-tts) ==="
  if [ ! -d "$VENV_TTS" ]; then
    echo "creating $VENV_TTS"
    uv venv "$VENV_TTS" --python 3.12
  fi

  echo "installing piper-tts"
  uv pip install --python "$VENV_TTS/bin/python" piper-tts

  # The voice (~63 MB) lives in the repo at sim/voices/piper/ (gitignored),
  # not in /tmp, so it survives reboots and the e2e lane can find it again.
  if [ -f "$VOICE_MODEL" ] && [ -f "$VOICE_MODEL.json" ]; then
    echo "voice already present: $VOICE_MODEL"
  elif [ "$WANT_MODEL" = 0 ]; then
    echo "voice absent and --no-model given: download skipped (e2e lane will skip)"
  else
    echo "downloading piper voice en_US-lessac-medium (~63 MB) into $VOICES_DIR"
    mkdir -p "$VOICES_DIR"
    curl -fL --retry 3 -o "$VOICE_MODEL" "$VOICE_URL/en_US-lessac-medium.onnx"
    curl -fL --retry 3 -o "$VOICE_MODEL.json" "$VOICE_URL/en_US-lessac-medium.onnx.json"
  fi

  echo "checking the tts lane"
  "$VENV_TTS/bin/python" - "$VOICE_MODEL" <<'PY'
import sys, os
from importlib.metadata import version
# piper-tts 1.9.1 emits DeprecationWarning: The 'piper' package was renamed
# to 'piper_tts'; 'import piper' will stop working in piper 2.0. Use the new
# name everywhere, including here.
from piper_tts import PiperVoice

voice_path = sys.argv[1]
print(f"  piper-tts {version('piper-tts')} (import piper_tts)")
if not os.path.exists(voice_path):
    print(f"  voice absent ({voice_path}): load check skipped")
    sys.exit(0)
voice = PiperVoice.load(voice_path, use_cuda=False)
print(f"  voice loaded: {voice_path} (sample_rate {voice.config.sample_rate} Hz)")
PY
fi
# --- ollama lane: a system service. Verify only; never pull models here. ---
if skipped ollama; then
  echo "skipping ollama lane (--skip ollama)"
else
  echo
  echo "=== ollama lane (system service, verify only) ==="
  if ! command -v ollama >/dev/null 2>&1; then
    echo "  ollama not on PATH - install it from https://ollama.com, then re-run" >&2
    FAILED=1
  else
    echo "  ollama $(ollama --version 2>/dev/null | head -1)"
    if curl -fsS --max-time 5 "$OLLAMA_URL/api/version" >/dev/null 2>&1; then
      echo "  $OLLAMA_URL/api/version answers: $(curl -fsS --max-time 5 "$OLLAMA_URL/api/version")"
    else
      echo "  $OLLAMA_URL/api/version did not answer - is the ollama server running?" >&2
      FAILED=1
    fi
    if ollama list | awk '{print $1}' | grep -qx "$OLLAMA_MODEL"; then
      echo "  model present: $OLLAMA_MODEL"
      ollama list | sed 's/^/    /'
    elif ollama list | grep -q "^qwen"; then
      echo "  a qwen model is present, but not $OLLAMA_MODEL:" >&2
      ollama list | sed 's/^/    /'
      echo "  llm.py defaults to $OLLAMA_MODEL; either pull it or set ROBOT_LLM_MODEL" >&2
      FAILED=1
    else
      echo "  no qwen model found. This script does not pull models; run:" >&2
      echo "    ollama pull $OLLAMA_MODEL" >&2
      FAILED=1
    fi
  fi
fi

# --- end-to-end: piper speaks, whisper listens, transcript must be non-empty ---
if skipped e2e; then
  echo "skipping e2e lane (--skip e2e)"
elif [ ! -f "$VOICE_MODEL" ]; then
  echo
  echo "skipping e2e lane: piper voice absent (run without --no-model to fetch it)"
else
  echo
  echo "=== end-to-end lane (piper -> faster-whisper) ==="
  ROUNDTRIP_WAV="$(mktemp --suffix=.wav)"
  trap 'rm -f "$ROUNDTRIP_WAV"' EXIT
  SENTENCE="I can see a cup, a plate, an apple and a fork in the kitchen."

  echo "synthesizing with piper: \"$SENTENCE\""
  "$VENV_TTS/bin/python" - "$VOICE_MODEL" "$ROUNDTRIP_WAV" "$SENTENCE" <<'PY'
import os, sys, wave
from piper_tts import PiperVoice

voice_path, wav_path, text = sys.argv[1], sys.argv[2], sys.argv[3]
voice = PiperVoice.load(voice_path, use_cuda=False)
with wave.open(wav_path, "wb") as wf:
    voice.synthesize_wav(text, wf)
print(f"  wrote {wav_path} ({os.path.getsize(wav_path)} bytes, "
      f"sample_rate {voice.config.sample_rate} Hz)")
PY

  echo "transcribing with faster-whisper ($WHISPER_MODEL, cpu/int8)"
  "$VENV_AUDIO/bin/python" - "$ROUNDTRIP_WAV" "$WHISPER_MODEL" "$WANT_MODEL" <<'PY' || FAILED=1
import sys
from faster_whisper import WhisperModel

wav_path, model_name, want_model = sys.argv[1], sys.argv[2], sys.argv[3] == "1"
try:
    model = WhisperModel(model_name, device="cpu", compute_type="int8",
                         local_files_only=not want_model)
except Exception as exc:
    if want_model:
        raise
    print(f"  {model_name} not cached locally and --no-model given: e2e skipped ({exc})")
    sys.exit(0)
segments, info = model.transcribe(wav_path)
transcript = "".join(seg.text for seg in segments).strip()
print(f"  transcript ({info.language}, {info.duration:.2f}s): {transcript!r}")
assert transcript, "round trip produced an empty transcript"
print("  round trip OK: transcript is non-empty")
PY
fi

echo
if [ "$FAILED" = 1 ]; then
  echo "done with failures above (see the lane output); fix and re-run - this script is idempotent." >&2
  exit 1
fi

echo "done. Try:"
echo "  $ROOT/.venv/bin/python sim/nav/decide.py \"What's cooking?\" --state sim/captures/state_kitchen.json"
echo "  $ROOT/.venv-vision/bin/python -c \"from ultralytics import YOLO; m=YOLO('sim/weights/yolo26n.pt'); print(len(m.names))\""
echo "  $ROOT/.venv-audio/bin/python -c \"from faster_whisper import WhisperModel; print(WhisperModel('base.en', device='cpu', compute_type='int8'))\""
echo "  $ROOT/.venv-tts/bin/python -m piper_tts --help"
echo "  ollama list"
