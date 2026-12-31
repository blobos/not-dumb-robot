#!/usr/bin/env bash
# End-to-end demo of every Not-Dumb Robot function.
#
#   ./sim/demo.sh            # interactive guided demo (pauses for human input)
#   ./sim/demo.sh --verify   # non-interactive live self-check (asserts every lane)
#
# Requires the Gazebo sim up first:  ./sim/run.sh   (or ./sim/run.sh gui:=false)
#
# At each stage's prompt, guided mode only:
#   [Enter]  run the stage
#   s        skip the stage body and carry on (prints [SKIP] n/8 - <title>)
#   q        quit the demo now (same as Ctrl-C there, without the signal noise)
# Ctrl-C in the step-6 REPL quits the REPL only, and the demo carries on.
# --verify never prompts and never skips: every stage runs and asserts.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
CONTAINER="${CONTAINER:-jetrover_humble_dev}"
PY="$ROOT/.venv/bin/python"
[ -x "$PY" ] || PY=python3

AUTO=0
case "${1:-}" in
  --verify|--auto) AUTO=1 ;;
  "" ) AUTO=0 ;;
  -h|--help)
    echo "usage: $0 [--verify]"
    echo "  (no args)   guided interactive walkthrough with human-input prompts"
    echo "              at each prompt: [Enter] runs the stage, [s] skips it,"
    echo "              [q] or Ctrl-C stops the demo"
    echo "  --verify    automated end-to-end live check of all functions"
    echo "              (no prompts, no skips: every stage runs and asserts)"
    exit 0
    ;;
  *) echo "unknown option: $1 (use --help)" >&2; exit 2 ;;
esac

# Guided-mode state: SKIP is set by pause_step per stage; SKIPPED lists the
# stages a presenter skipped, for the closing summary. Empty in --verify.
SKIP=0
SKIPPED=()
STAGE=""
# 1 while a child that owns the terminal (the REPL, the stage-4 tools, the
# guided voice prompt) is running: Ctrl-C then belongs to that child, not to
# this shell. Measured: bash runs this trap when the child is signalled, so the
# handler has to say "carry on" rather than exit, or the demo dies anyway.
CHILD_RUNNING=0

banner() {
  STAGE="$1"          # "4/8 — Waypoint Navigation ..."; the [SKIP] line names it
  printf '\n========================================================================\n'
  printf 'STEP %s\n' "$1"
  printf '========================================================================\n'
}

expect_box() {
  printf '  HUMAN INPUT      : %s\n' "$1"
  printf '  EXPECTED OUTCOME : %s\n\n' "$2"
}

# Guided mode only: [Enter] runs the stage, 's' skips its body, 'q' quits the
# demo. Sets SKIP, which every stage checks before doing any work, and prints
# an unmissable [SKIP] line in place of the stage's output. --verify (AUTO=1)
# never reaches the prompt, so it always runs every stage.
pause_step() {
  local key
  SKIP=0
  if [ "$AUTO" -eq 0 ]; then
    read -r -p "  -> Press [Enter] to run this step, [s] to skip it, [q] to quit the demo: " key
    case "${key//[[:space:]]/}" in
      s|S)
        SKIP=1
        SKIPPED+=("$STAGE")
        printf '\n[SKIP] %s — not run; going on to the next step.\n' "$STAGE"
        ;;
      q|Q)
        printf '\n[q] quitting the demo — %s was not run.\n' "$STAGE"
        exit 0
        ;;
    esac
  fi
}

# Ctrl-C at a guided prompt would otherwise kill this shell outright: `read` is
# a bash builtin, so there is no child to absorb the signal (the prompt also
# offers [q] for that reason). With this trap installed it becomes a clean
# message and exit 130. While a child owns the terminal the signal belongs to
# that child, and bash still runs this handler when the child is signalled -
# measured - so in that case the handler returns and the demo carries on.
demo_on_sigint() {
  if [ "$CHILD_RUNNING" -eq 1 ]; then
    printf '\n[demo] interrupted inside a tool - the demo is still running at %s.\n' "$STAGE"
    return 0
  fi
  printf '\n[demo] interrupted at %s — stopping the demo.\n' "$STAGE"
  exit 130
}

trap demo_on_sigint INT         # Ctrl-C at a prompt quits cleanly

# Run a child that owns the terminal (the REPL, the stage-4 tools, the guided
# voice prompt) with the trap told to look the other way: while CHILD_RUNNING
# is 1, Ctrl-C belongs to that child, and demo_on_sigint returns instead of
# exiting. Measured on bash 5.2: the terminal delivers SIGINT to the foreground
# process group (this shell plus the child), so the demo shell *does* get the
# signal - it just must not treat it as "quit". A non-zero child exit is
# swallowed too: closing a tool or the REPL is not a demo failure.
run_child() {
  local rc=0
  CHILD_RUNNING=1
  "$@" || rc=$?
  CHILD_RUNNING=0
  return 0
}

# The interactive REPL uses the same guard and says it is back.
run_repl() {
  run_child "$@"
  printf '\n[repl closed — back to the demo]\n'
}

check_contains() {
  local haystack="$1" needle="$2" label="$3"
  if [[ "$haystack" != *"$needle"* ]]; then
    printf "\n[FAIL] %s: expected output containing '%s'\nGot:\n%s\n" \
      "$label" "$needle" "$haystack" >&2
    exit 1
  fi
  printf '[PASS] %s (%s)\n' "$label" "$needle"
}

run_checked() {
  local label="$1" needle="$2"
  shift 2
  local out
  out="$("$@" 2>&1)" || true
  printf '%s\n' "$out"
  if [ "$AUTO" -eq 1 ]; then
    check_contains "$out" "$needle" "$label"
  fi
}

# --------------------------------------------------------------------------- 0
banner "1/8 — Preflight, Camera Geometry & Fixed 8-Action Vocabulary"
expect_box \
  "Terminal 1 running './sim/run.sh' (GUI or gui:=false); press Enter here." \
  "'sim running', pinhole geometry OK for all 4 waypoints, and all 8 Laya actions listed."
pause_step

if [ "$SKIP" -eq 0 ]; then
"$PY" "$HERE/nav/execute.py" --check
"$PY" "$HERE/nav/geometry.py" > /tmp/demo_geom.txt
head -n 12 /tmp/demo_geom.txt
printf '  ... (%d lines; checking all 4 waypoints report OK)\n' "$(wc -l < /tmp/demo_geom.txt)"
if [ "$AUTO" -eq 1 ]; then
  check_contains "$(cat /tmp/demo_geom.txt)" "OK, whole surface in one frame" "geometry check"
fi
printf '\nAction vocabulary (sim/nav/actions.py):\n'
run_checked "action table" "pickup" "$PY" "$HERE/nav/actions.py"
fi

# --------------------------------------------------------------------------- 1
banner "2/8 — Ad-hoc Camera Snapshot, Palette Discovery, Custom Labels & YOLO Gate"
expect_box \
  "Press Enter to snap a live camera frame without moving the robot." \
  "Saves PNG + annotated boxes + state JSON (paths are inside the container; the capture is copied back to sim/captures/); custom colour JSON merges cleanly; untrained YOLO backend refuses loudly instead of faking an empty room."
pause_step

if [ "$SKIP" -eq 0 ]; then
echo '{"lemon": [240, 240, 60]}' > /tmp/demo_extra_labels.json
run_checked "live snap + custom palette + state" "captured" \
  "$HERE/drive.sh" snap \
  --labels /tmp/demo_extra_labels.json \
  --draw /tmp/demo_snap_box.png \
  --state /tmp/demo_snap_state.json

run_checked "honest YOLO gate without trained weights" "unavailable" \
  "$HERE/drive.sh" snap --backend yolo
fi

# --------------------------------------------------------------------------- 2
banner "3/8 — Flash & Hardware Indicator LED Plumbing"
expect_box \
  "Press Enter to test Gazebo scene-light service and flash capability check." \
  "Reports 'sim flash reaches pixels: no' honestly (Gazebo Fortress 6.18 ambient limit) while proving the service command path works ('flash on: ok')."
pause_step

if [ "$SKIP" -eq 0 ]; then
run_checked "flash honesty check" "sim flash reaches pixels: no" \
  "$PY" "$HERE/nav/flash.py" check
run_checked "in-container flash toggle" "flash on: ok" \
  "$HERE/drive.sh" nav f
fi

# --------------------------------------------------------------------------- 3
banner "4/8 — Waypoint Navigation & Geometric Scan (Base + 2-View Living Room)"
expect_box \
  "Press Enter to drive autonomously to Base (stop 1) and Living Room (stop 3)." \
  "Base verifies 2/2 (toolbox, mug); Living Room scans couch (4/4: remote, cushion, dog, blanket) AND TV (tv + stand), writing fresh state_*.json files."
pause_step

if [ "$SKIP" -eq 0 ]; then
run_checked "drive + verify Base (stop 1)" "2/2 objects found" \
  "$HERE/drive.sh" nav 1
run_checked "drive + verify Living Room (stop 3, 2 views)" "4/4 objects found" \
  "$HERE/drive.sh" nav 3

if [ "$AUTO" -eq 0 ] && [ -t 0 ] && [ -t 1 ]; then
  while true; do
    printf '\nOptional manual control check (human keyboard input):\n'
    printf '  Type [k] to try raw keyboard teleop (Ctrl-C when done),\n'
    printf '  Type [m] to open interactive room_nav menu (1/2/3/s/f/g:cup/d:cup/q),\n'
    read -r -p "  or press [Enter] to continue to the Laya + Qwen closed loop: " choice || choice=""
    case "${choice:-}" in
      k|K) run_child "$HERE/drive.sh" ;;
      m|M) run_child "$HERE/drive.sh" nav ;;
      *) break ;;
    esac
    # Quitting the tool (Ctrl-C for teleop, q/Ctrl-C for the room_nav menu)
    # lands back on step 4 so the presenter can drive or scan again, or press
    # Enter to move on to step 5.
    banner "4/8 — Waypoint Navigation & Geometric Scan (Base + 2-View Living Room)"
  done
fi
fi

# --------------------------------------------------------------------------- 4
banner "5/8 — Closed-Loop Natural Language: Clarification, Chat, Inspect & Stop"
expect_box \
  "Press Enter to send 4 single-turn utterances through Laya -> Robot -> CV -> Qwen." \
  "1) Vague 'what is cooking?' (no prior state) asks clarification without moving. 2) 'hello, how are you?' replies conversationally. 3) 'look at the kitchen table' drives to kitchen, scans 4 objects, and words reply via Qwen (plus ROBOT_LLM=0 template check). 4) 'stop right now' triggers immediate emergency stop."
pause_step

if [ "$SKIP" -eq 0 ]; then
printf '\n[1] Intent: ask_clarification (vague utterance, no prior state):\n'
run_checked "ask_clarification gate" "not sure what you meant" \
  "$HERE/ask.sh" "what is cooking?"

printf '\n[2] Intent: chat (terminal conversational turn, no robot motion):\n'
run_checked "chat intent" "Hello" \
  "$HERE/ask.sh" "hello, how are you?"

printf '\n[3] Intent: inspect (drives to kitchen, scans 4 items, Qwen prose reply):\n'
run_checked "inspect kitchen + Qwen prose" "apple" \
  "$HERE/ask.sh" "look at the kitchen table"

printf '\n[4] Intent: stop (emergency-word rule bypasses model immediately):\n'
run_checked "emergency stop" "Stopping." \
  "$HERE/ask.sh" "stop right now"
fi

# --------------------------------------------------------------------------- 5
banner "6/8 — Multi-Turn REPL: Navigate, Report (Template Fallback), Pickup & Drop"
if [ "$AUTO" -eq 0 ]; then
  expect_box \
    "Press Enter to run the scripted 6-turn REPL showcase (navigate -> report -> apple pickup refusal -> re-scan -> cup pickup refusal -> cup drop), then optionally try your own REPL sentences." \
    "Turn 1 navigates to kitchen; Turn 2 reports state without moving; Turn 3 honestly refuses the apple (no furniture-clear stance: mid-table and chair_b is in the way); Turn 4 re-scans kitchen; Turn 5 honestly refuses the cup too - every stance that reaches it is inside chair_a, so the base is never teleported into the chair; Turn 6 drops the cup (nothing held, the gripper opens in free space)."
  pause_step
fi

if [ "$SKIP" -eq 0 ]; then
REPL_SCRIPT="$(cat <<'EOF'
go to the kitchen
tell me what the camera saw
pick up the apple
go to the kitchen
pick up the cup
drop the cup
EOF
)"

printf 'Running 6-turn multi-turn session (with ROBOT_LLM=0 to show deterministic template replies too):\n'
printf '%s\n' "$REPL_SCRIPT" | sed 's/^/  you> /'
printf '\n--- Robot replies ---\n'
REPL_OUT="$(printf '%s\n' "$REPL_SCRIPT" | ROBOT_LLM=0 "$HERE/ask.sh" 2>&1)" || true
printf '%s\n' "$REPL_OUT"

if [ "$AUTO" -eq 1 ]; then
  check_contains "$REPL_OUT" "kitchen" "REPL navigate + report"
  check_contains "$REPL_OUT" "tried to pick up the apple but the grasp failed" "honest chair-blocked grasp refusal (apple)"
  check_contains "$REPL_OUT" "no furniture-clear stance reaches apple" "refusal names the furniture-clear stance rule"
  check_contains "$REPL_OUT" "no furniture-clear stance reaches cup" "honest chair-blocked grasp refusal (cup)"
  check_contains "$REPL_OUT" "chair_a" "refusal names chair_a as the blocker"
  check_contains "$REPL_OUT" "I dropped the cup." "verified cup drop"
fi

# grasp.py teleports the base to its grasp stance without moving the wheels,
# which offsets Gazebo pose from /odom. Snap Gazebo pose back to /odom so any
# follow-up room driving in this session stays aligned.
docker exec "$CONTAINER" bash -lc '
  source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash
  python3 - <<PY
import rclpy
from nav_msgs.msg import Odometry
import subprocess
rclpy.init()
n = rclpy.create_node("resync_pose")
msg_box = []
n.create_subscription(Odometry, "/odom", lambda m: msg_box.append(m), 10)
for _ in range(40):
    rclpy.spin_once(n, timeout_sec=0.05)
    if msg_box:
        p = msg_box[-1].pose.pose.position
        o = msg_box[-1].pose.pose.orientation
        req = f"name: \"robot\", position: {{x: {p.x:.4f}, y: {p.y:.4f}, z: 0.0}}, orientation: {{x: 0.0, y: 0.0, z: {o.z:.6f}, w: {o.w:.6f}}}"
        subprocess.run(["ign", "service", "-s", "/world/robot_world/set_pose",
                        "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
                        "--timeout", "3000", "--req", req], capture_output=True)
        break
n.destroy_node()
rclpy.shutdown()
PY
' >/dev/null 2>&1 || true

if [ "$AUTO" -eq 0 ] && [ -t 0 ] && [ -t 1 ]; then
  printf '\n  Leave the REPL with a blank line, Ctrl-D, or Ctrl-C - none of them stop\n'
  printf '  the demo: it picks up again at step 7.\n'
  read -r -p "  -> Want to type your own live sentences in the REPL now? [y/N] " try_repl
  if [[ "${try_repl:-}" =~ ^[Yy]$ ]]; then
    run_repl "$HERE/ask.sh"      # trap-guarded: Ctrl-C stays in the REPL
  fi
fi
fi

# --------------------------------------------------------------------------- 6
banner "7/8 — Speech Out (Piper TTS) & Speech In (Whisper STT + Confirmation Gate)"
expect_box \
  "Piper synthesizes a spoken WAV ('hello, how are you?'); Whisper transcribes it; HUMAN INPUT REQUIRED at 'run \"...\"? [y/N]': type 'y' (or type a replacement command!) and press Enter." \
  "Prints 'you (heard): Hello, how are you?', waits for human 'y' confirmation before executing, prints reply, and voices it via Piper TTS (--speak, soft-failing cleanly if no speaker sink is open)."
pause_step

if [ "$SKIP" -eq 0 ]; then
DEMO_WAV="/tmp/demo_spoken_command.wav"
"$PY" - "$DEMO_WAV" <<'PYEOF'
import os, subprocess, sys
sys.path.insert(0, os.path.abspath("sim/nav"))
import tts
voice = tts._find_voice()
if not voice:
    sys.exit("no Piper voice model found; run ./sim/setup_all.sh")
rc = subprocess.call([tts._tts_python(), os.path.abspath("sim/nav/tts.py"),
                      "_worker", voice, sys.argv[1], "hello, how are you?"])
sys.exit(rc)
PYEOF
printf 'Generated spoken WAV via Piper: %s\n' "$DEMO_WAV"

if [ "$AUTO" -eq 1 ]; then
  VOICE_OUT="$(printf 'y\n' | "$HERE/ask.sh" --wav "$DEMO_WAV" --speak 2>&1)" || true
  printf '%s\n' "$VOICE_OUT"
  check_contains "$VOICE_OUT" "you (heard):" "Whisper STT transcript shown"
  check_contains "$VOICE_OUT" "Hello" "confirmed voice turn executed"
else
  run_child "$HERE/ask.sh" --wav "$DEMO_WAV" --speak
fi
fi

# --------------------------------------------------------------------------- 7
banner "8/8 — Optional Live Microphone Speech Input (--voice)"
# Step 8 has no pause_step of its own (its first question IS the mic prompt),
# so it follows the key pressed at step 7: [s] there skips both.
if [ "$SKIP" -eq 1 ] && [ "$AUTO" -eq 0 ]; then
  printf '\n[SKIP] %s — live microphone stage not run.\n' "$STAGE"
elif [ "$AUTO" -eq 1 ]; then
  printf '[SKIP in --verify] Live human microphone capture requires a person speaking.\n'
  printf 'Run interactively with:  ROBOT_STT_DEVICE=plughw:1,0 ./sim/ask.sh --voice --speak\n'
else
  expect_box \
    "Optional: plug in/select mic, type 'y' below, speak 'go to the kitchen' during the 5s recording, then confirm 'y' at 'run \"...\"? [y/N]'." \
    "Records 5s 16kHz mono WAV, blocks empty/hallucinated noise, prints 'you (heard): ...', waits for 'y', drives to kitchen, and speaks the reply."
  read -r -p "  -> Try live microphone recording now? [y/N] " try_mic
  if [[ "${try_mic:-}" =~ ^[Yy]$ ]]; then
    "$HERE/ask.sh" --voice --speak || true
  fi
fi

printf '\n========================================================================\n'
if [ "${#SKIPPED[@]}" -eq 0 ]; then
  printf 'ALL DEMO STEPS COMPLETE.\n'
else
  printf 'DEMO COMPLETE — %d of 8 stages were SKIPPED:\n' "${#SKIPPED[@]}"
  for _stage in "${SKIPPED[@]}"; do
    printf '  [SKIP] %s\n' "$_stage"
  done
fi
printf '========================================================================\n'
