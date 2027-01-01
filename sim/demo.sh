#!/usr/bin/env bash
# End-to-end demo of every Not-Dumb Robot function.
#
#   ./sim/demo.sh            # interactive guided demo (pauses for human input)
#   ./sim/demo.sh --verify   # non-interactive live self-check (asserts every lane)
#
# Requires the Gazebo sim up first:  ./sim/run.sh   (or ./sim/run.sh gui:=false)
#
# The pane set, read next to this terminal
# -----------------------------------------
#   # pane 1 - the world
#   ./sim/run.sh
#   # pane 2 - the demo
#   ./sim/demo.sh
#   # pane 3 - ollama traffic: prompt in, sentence out
#   python3 sim/ollama_tee.py                 # prints REQ/RESP bodies, :11435
#   ROBOT_LLM_URL=http://127.0.0.1:11435 ./sim/demo.sh
#   # pane 4 - ollama service log (access lines + timings; no message content)
#   journalctl -u ollama -f
#
# Pane 3 shows the request and response *bodies* (the state summary loop.reply()
# sent, and the one sentence Qwen returned). Pane 4 shows only ollama's own
# service/access lines - `[GIN] 200 | 834us | POST "/api/chat"`, runner
# start-up - and never the prompt or the reply text. A cold large-model load
# can exceed the 30 s ROBOT_LLM_TIMEOUT default: raise it (ROBOT_LLM_TIMEOUT=120)
# or you will see a request in the tee with no reply.
#
# At each stage's prompt, guided mode only:
#   [Enter]  run the stage
#   s        skip the stage body and carry on (prints [SKIP] n/7 - <title>)
#   q        quit the demo now (same as Ctrl-C there, without the signal noise)
#   1-7      jump to that step now; [JUMP] step A -> step B is printed and the
#            target's banner follows. Backwards re-runs the target on purpose.
#   ?  (l)   list the 7 step titles
#   f        run the optional flash pair (flash honesty check + toggle)
# Ctrl-C during a stage that is already running cancels that step only:
#   [CANCELLED] n/7 - <title>, no [PASS], and the demo goes on to the next step.
# Ctrl-C at a prompt (nothing running) stops the demo: exit 130.
# --verify never prompts, never skips and never cancels: every stage runs and
# asserts.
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
    echo "              [q] or Ctrl-C stops the demo, [1-7] jumps to that step,"
    echo "              [?] or [l] lists the 7 step titles, [f] runs the optional"
    echo "              flash pair, and Ctrl-C while a step runs cancels that step"
    echo "              only (prints [CANCELLED] and carries on)."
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
STAGE_NUM=0
# Jump target requested at a prompt ("1".."7"), empty when not jumping. The
# dispatch loop below turns it into a stage index; the banner for the target
# prints on arrival, so a jump is always visible.
GOTO=""
# 1 while a child that owns the terminal (the REPL, the stage-3 tools, the
# guided voice prompt) is running: Ctrl-C then belongs to that child, not to
# this shell. Measured: bash runs this trap when the child is signalled, so the
# handler has to say "carry on" rather than exit, or the demo dies anyway.
CHILD_RUNNING=0
# 1 while a stage's own command is running in the background so Ctrl-C can
# cancel just that step. CHILD_PGID is that command's process group (set -m
# puts it in its own group, so one kill -INT -$CHILD_PGID reaches the whole
# subtree - docker exec, the container-side python - and nothing else).
CANCELLED=0
CHILD_PGID=""

# The seven steps, in order. One list, used by the `?` key, the [SKIP] / [JUMP]
# / [CANCELLED] lines and the dispatch loop, so the numbering cannot drift.
# (Flash is not a step any more: press `f` at any prompt to run the pair.)
STEP_TITLES=(
  "Preflight, Camera Geometry & Fixed 8-Action Vocabulary"
  "Ad-hoc Camera Snapshot, Palette Discovery, Custom Labels & YOLO Gate"
  "Waypoint Navigation & Geometric Scan (Base + 2-View Living Room)"
  "Closed-Loop Natural Language: Clarification, Chat, Inspect & Stop"
  "Multi-Turn REPL: Navigate & Report (Template Fallback)"
  "Speech Out (Piper TTS) & Speech In (Whisper STT + Confirmation Gate)"
  "Optional Live Microphone Speech Input (--voice)"
)
N_STEPS=${#STEP_TITLES[@]}

banner() {
  # $1 is the 1-based step number; the title comes from STEP_TITLES.
  STAGE_NUM="$1"
  STAGE="$1/$N_STEPS — ${STEP_TITLES[$(( $1 - 1 ))]}"
  printf '\n========================================================================\n'
  printf 'STEP %s\n' "$STAGE"
  printf '========================================================================\n'
}

expect_box() {
  printf '  HUMAN INPUT      : %s\n' "$1"
  printf '  EXPECTED OUTCOME : %s\n\n' "$2"
}

list_steps() {
  local i
  printf '  Steps:\n'
  for (( i = 1; i <= N_STEPS; i++ )); do
    printf '    %d  %s\n' "$i" "${STEP_TITLES[$(( i - 1 ))]}"
  done
  printf '  Press a step number to jump there now, or Enter / s / q.\n'
}

# Guided mode only. Keys, all of them valid at every prompt:
#   [Enter]  run the stage        s  skip its body, print [SKIP], move on
#   q        quit the demo        1-7  jump to that step now (GOTO)
#   ? or l   list the 7 titles    f  run the optional flash pair, then re-prompt
# Anything else prints a hint and re-prompts: never an error, never a crash.
# Sets SKIP, which every stage checks before doing any work. --verify (AUTO=1)
# never reaches the prompt, so it always runs every stage.
pause_step() {
  local key
  SKIP=0
  if [ "$AUTO" -eq 0 ]; then
    while true; do
      read -r -p "  -> [Enter] run, [s] skip, [q] quit, [1-7] jump, [?] list, [f] flash: " key || key=""
      key="${key//[[:space:]]/}"
      case "$key" in
        '')  return 0 ;;
        s|S)
          SKIP=1
          SKIPPED+=("$STAGE")
          printf '\n[SKIP] %s — not run; going on to the next step.\n' "$STAGE"
          return 0
          ;;
        q|Q)
          printf '\n[q] quitting the demo — %s was not run.\n' "$STAGE"
          exit 0
          ;;
        '?'|l|L)
          list_steps
          continue
          ;;
        f|F)
          # The flash pair is two short commands; while they run Ctrl-C is
          # the tool's, not a quit (run_child marks that for the trap).
          CHILD_RUNNING=1
          run_flash_pair
          CHILD_RUNNING=0
          continue
          ;;
        [1-7])
          # A bare digit is the ONLY jump spelling: no prefix stripping, so
          # no 'g10' -> '0' surprise from ${a#??}.
          GOTO="$key"
          printf '\n[JUMP] step %s -> step %s (%s)\n' "$STAGE_NUM" "$key" "${STEP_TITLES[$(( key - 1 ))]}"
          return 0
          ;;
        *)
          printf '  not a key I know: %q — try [Enter], s, q, 1-7, ?, f\n' "$key"
          continue
          ;;
      esac
    done
  fi
}

# Ctrl-C handling. Three situations, three answers:
#  * at a prompt (nothing running): stop the demo cleanly, exit 130. `read` is a
#    bash builtin, so there is no child to absorb the signal (the prompt offers
#    q for that reason).
#  * inside a tool that owns the terminal (the REPL, the stage-3 tools, the
#    guided voice prompt): the signal belongs to that child; bash still runs
#    this handler when the child is signalled - measured - so return and carry
#    on (CHILD_RUNNING=1).
#  * inside a stage's own command run through run_step: cancel THAT STEP. The
#    command runs in its own process group (run_step, set -m), so one kill -INT
#    to -$CHILD_PGID interrupts the whole subtree and nothing else. The step
#    prints [CANCELLED] (run_step) and the demo goes on to the next step.
demo_on_sigint() {
  if [ -n "$CHILD_PGID" ]; then
    CANCELLED=1
    printf '\n[demo] Ctrl-C — cancelling this step; the demo carries on.\n'
    kill -INT -- "-$CHILD_PGID" 2>/dev/null || true
    return 0
  fi
  if [ "$CHILD_RUNNING" -eq 1 ]; then
    printf '\n[demo] interrupted inside a tool - the demo is still running at %s.\n' "$STAGE"
    return 0
  fi
  printf '\n[demo] interrupted at %s — stopping the demo.\n' "$STAGE"
  exit 130
}

trap demo_on_sigint INT         # Ctrl-C at a prompt quits cleanly

# Run a child that owns the terminal (the REPL, the stage-3 tools, the guided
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

# Run one stage command in its own process group so Ctrl-C can cancel just
# that command (set -m is the same mechanism the trap above keys on: bash puts
# the background job in a new group whose id is its pid, CHILD_PGID). Output is
# captured so the [PASS] check below runs on the finished text, and it is
# printed first either way - a cancelled step still shows what it got to.
# Sets STEP_CANCELLED=1 and RC when the command was interrupted.
STEP_CANCELLED=0
STEP_RC=0
run_step() {
  local label="$1" needle="$2" out rc=0
  shift 2
  STEP_CANCELLED=0
  STEP_RC=0
  out="$(mktemp)"
  CANCELLED=0
  set -m
  { "$@" > "$out" 2>&1 ; } &
  CHILD_PGID=$!
  wait "$CHILD_PGID" || rc=$?
  set +m
  CHILD_PGID=""
  if [ "$CANCELLED" -eq 1 ] || [ "$rc" -eq 130 ]; then
    STEP_CANCELLED=1
    STEP_RC=130
  else
    STEP_RC=$rc
  fi
  cat "$out"
  local out_text
  out_text="$(cat "$out")"
  rm -f "$out"
  if [ "$STEP_CANCELLED" -eq 1 ]; then
    printf '\n[CANCELLED] %s — interrupted; not run to the end, no [PASS].\n' "$STAGE"
    return 0
  fi
  if [ "$AUTO" -eq 1 ]; then
    check_contains "$out_text" "$needle" "$label"
  fi
  return 0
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
  run_step "$label" "$needle" "$@"
}

# The optional flash lane, reachable from every prompt with [f] (and from
# `./sim/drive.sh nav f` / the room menu's f). NOT a stage of the default run:
# it is off the happy path because the honest answer is that the sim flash does
# not reach pixels (Gazebo Fortress 6.18 ambient clamp - see flash.py). A skip
# key at the prompt while a previous step's command was cancelled is fine; this
# runs as two ordinary commands and never touches a stage's [PASS] count.
run_flash_pair() {
  local flash_out
  printf '\n=== Optional flash pair (not a stage; [f] ran it) ===\n'
  flash_out="$("$PY" "$HERE/nav/flash.py" check 2>&1)" || true
  printf '%s\n' "$flash_out"
  flash_out="$("$HERE/drive.sh" nav f 2>&1)" || true
  printf '%s\n' "$flash_out"
  printf '=== end of optional flash pair - back to the prompt ===\n'
}
# ---------------------------------------------------------------------------
# The pane set, printed once before step 1 so the operator can see what the
# other three terminals are supposed to be running. `sim/ollama_tee.py` ships
# with the repo (stdlib only): it prints the request and response bodies on
# :11435 and forwards to ollama on :11434. Pane 4 is the ollama service log:
# access lines and timings only, never the message content.
print_panes() {
  printf '\n========================================================================\n'
  printf 'THE PANE SET (what the other terminals show)\n'
  printf '========================================================================\n'
  printf '  pane 1  the world            ./sim/run.sh\n'
  printf '  pane 2  the demo             ./sim/demo.sh\n'
  printf '  pane 3  ollama traffic:      python3 sim/ollama_tee.py\n'
  printf '          prompt in, sentence out (prints REQ/RESP bodies, :11435)\n'
  printf '                               ROBOT_LLM_URL=http://127.0.0.1:11435 ./sim/demo.sh\n'
  printf '  pane 4  ollama service log   journalctl -u ollama -f\n'
  printf '          (access lines + timings; no message content)\n'
  printf '\n  Pane 3 shows the state summary loop.reply() sent and the one sentence\n'
  printf '  Qwen returned. Pane 4 shows only [GIN] lines and runner start-up - it\n'
  printf '  never shows prompt or reply text. A cold large-model load can exceed the\n'
  printf '  30 s ROBOT_LLM_TIMEOUT default: raise it (ROBOT_LLM_TIMEOUT=120) or you\n'
  printf '  will see a request in the tee with no reply.\n'
  printf '========================================================================\n'
}

# ---------------------------------------------------------------------------
# The stage registry: one dispatch loop, one `case` per step. A jump (GOTO,
# set by pause_step on a digit) sets the stage index for the next pass, so
# jumping forward skips the steps in between and jumping backwards re-runs the
# target on purpose (the presenter may want to show stage 2's snapshot or
# stage 3's drive again). A jump never prints [PASS] for a step that was not
# run: only the step's own run_checked/check_contains does that, and the
# target's banner prints on arrival.
print_panes

stage=0          # 0-based index into the case below (= STEP_TITLES index)
while true; do
  if [ -n "$GOTO" ]; then
    stage=$(( GOTO - 1 ))
    GOTO=""
    SKIP=0
  fi
  case $stage in

  # ------------------------------------------------------------------ 1/7
  0)
    banner 1
    expect_box \
      "Terminal 1 running './sim/run.sh' (GUI or gui:=false); press Enter here." \
      "'sim running', pinhole geometry OK for all 4 waypoints, and all 8 Laya actions listed."
    pause_step
    if [ -n "$GOTO" ]; then continue; fi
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
    ;;

  # ------------------------------------------------------------------ 2/7
  1)
    banner 2
    expect_box \
      "Press Enter to snap a live camera frame without moving the robot." \
      "Saves PNG + annotated boxes + state JSON (paths are inside the container; the capture is copied back to sim/captures/); custom colour JSON merges cleanly; untrained YOLO backend refuses loudly instead of faking an empty room."
    pause_step
    if [ -n "$GOTO" ]; then continue; fi
    if [ "$SKIP" -eq 0 ]; then
      echo '{"lemon": [240, 240, 60]}' > /tmp/demo_extra_labels.json
      run_checked "live snap + custom palette + state" "captured" \
        "$HERE/drive.sh" snap \
        --labels /tmp/demo_extra_labels.json \
        --draw /tmp/demo_snap_box.png \
        --state /tmp/demo_snap_state.json
      # A cancelled step stops here: the rest of this step's commands would
      # otherwise keep the presenter waiting for a step they just cancelled.
      if [ "$STEP_CANCELLED" -eq 1 ]; then stage=$(( stage + 1 )); continue; fi

      run_checked "honest YOLO gate without trained weights" "unavailable" \
        "$HERE/drive.sh" snap --backend yolo
    fi
    ;;

  # ------------------------------------------------------------------ 3/7
  2)
    banner 3
    expect_box \
      "Press Enter to drive autonomously to Base (stop 1) and Living Room (stop 3)." \
      "Base verifies 2/2 (toolbox, mug); Living Room scans couch (4/4: remote, cushion, dog, blanket) AND TV (tv + stand), writing fresh state_*.json files."
    pause_step
    if [ -n "$GOTO" ]; then continue; fi
    if [ "$SKIP" -eq 0 ]; then
      run_checked "drive + verify Base (stop 1)" "2/2 objects found" \
        "$HERE/drive.sh" nav 1
      if [ "$STEP_CANCELLED" -eq 1 ]; then stage=$(( stage + 1 )); continue; fi
      run_checked "drive + verify Living Room (stop 3, 2 views)" "4/4 objects found" \
        "$HERE/drive.sh" nav 3
      if [ "$STEP_CANCELLED" -eq 1 ]; then stage=$(( stage + 1 )); continue; fi

      if [ "$AUTO" -eq 0 ] && [ -t 0 ] && [ -t 1 ]; then
        while true; do
          printf '\nOptional manual control check (human keyboard input):\n'
          printf '  Type [k] to try raw keyboard teleop (Ctrl-C when done),\n'
          printf '  Type [m] to open interactive room_nav menu (1/2/3/s/f/q),\n'
          read -r -p "  or press [Enter] to continue to the Laya + Qwen closed loop: " choice || choice=""
          case "${choice:-}" in
            k|K) run_child "$HERE/drive.sh" ;;
            m|M) run_child "$HERE/drive.sh" nav ;;
            *) break ;;
          esac
          # Quitting the tool (Ctrl-C for teleop, q/Ctrl-C for the room_nav menu)
          # lands back on step 3 so the presenter can drive or scan again, or press
          # Enter to move on to step 4.
          banner 3
        done
      fi
    fi
    ;;

  # ------------------------------------------------------------------ 4/7
  3)
    banner 4
    expect_box \
      "Press Enter to send 4 single-turn utterances through Laya -> Robot -> CV -> Qwen." \
      "1) Vague 'what is cooking?' (no prior state) asks clarification without moving. 2) 'hello, how are you?' replies conversationally. 3) 'look at the kitchen table' drives to kitchen, scans 4 objects, and words reply via Qwen (plus ROBOT_LLM=0 template check). 4) 'stop right now' triggers immediate emergency stop."
    pause_step
    if [ -n "$GOTO" ]; then continue; fi
    if [ "$SKIP" -eq 0 ]; then
      printf '\n[1] Intent: ask_clarification (vague utterance, no prior state):\n'
      run_checked "ask_clarification gate" "not sure what you meant" \
        "$HERE/ask.sh" "what is cooking?"
      if [ "$STEP_CANCELLED" -eq 1 ]; then stage=$(( stage + 1 )); continue; fi

      printf '\n[2] Intent: chat (terminal conversational turn, no robot motion):\n'
      run_checked "chat intent" "Hello" \
        "$HERE/ask.sh" "hello, how are you?"
      if [ "$STEP_CANCELLED" -eq 1 ]; then stage=$(( stage + 1 )); continue; fi

      printf '\n[3] Intent: inspect (drives to kitchen, scans 4 items, Qwen prose reply):\n'
      run_checked "inspect kitchen + Qwen prose" "apple" \
        "$HERE/ask.sh" "look at the kitchen table"
      if [ "$STEP_CANCELLED" -eq 1 ]; then stage=$(( stage + 1 )); continue; fi

      printf '\n[4] Intent: stop (emergency-word rule bypasses model immediately):\n'
      run_checked "emergency stop" "Stopping." \
        "$HERE/ask.sh" "stop right now"
    fi
    ;;

  # ------------------------------------------------------------------ 5/7
  4)
    banner 5
    if [ "$AUTO" -eq 0 ]; then
      expect_box \
        "Press Enter to run the scripted 3-turn REPL showcase (navigate -> report -> indirect question), then optionally try your own REPL sentences." \
        "Turn 1 'go to the kitchen' drives the robot and scans; Turn 2 'tell me what the camera saw' reports that fresh state without moving; Turn 3 'what's for dinner?' is an indirect question - the demo never says kitchen in it, and nothing in resolve.py maps dinner words to a room: the resolver reads the room off the state text that turn 1 left, so it resolves to inspect/kitchen (command token 2) only because that state says kitchen. Cold, with no prior state, the same sentence asks the user to repeat it. No pickup/drop: grasping is out of the demo on purpose (it teleports the base - see Docs/Demo-Walkthrough.md)."
      pause_step
    fi
    if [ -n "$GOTO" ]; then continue; fi
    if [ "$SKIP" -eq 0 ]; then
      REPL_SCRIPT="$(cat <<'EOF'
go to the kitchen
tell me what the camera saw
what's for dinner?
EOF
)"

      printf 'Running a 3-turn multi-turn session (with ROBOT_LLM=0 to show deterministic template replies too):\n'
      printf '%s\n' "$REPL_SCRIPT" | sed 's/^/  you> /'
      printf '\n--- Robot replies ---\n'
      REPL_OUT="$(printf '%s\n' "$REPL_SCRIPT" | ROBOT_LLM=0 "$HERE/ask.sh" 2>&1)" || true
      printf '%s\n' "$REPL_OUT"

      if [ "$AUTO" -eq 1 ]; then
        check_contains "$REPL_OUT" "kitchen" "REPL navigate to the kitchen"
        check_contains "$REPL_OUT" "apple" "REPL report of the kitchen scan"
        # The indirect question is the LAST turn, so its reply is the last
        # non-empty line of the session. The claim is kept narrow: the reply
        # to "what's for dinner?" looked in the kitchen and asked which object
        # - that is loop._decide_next + reply() over the state turn 1 left.
        # Nothing in resolve.py maps dinner words to a room: the room is read
        # off the state text. Cold, with no prior state, the same sentence
        # asks the user to say it again; the demo does not claim otherwise.
        # The REPL prints its prompt on the same line as each reply and once
        # more at EOF, so strip the prompt text before taking the last line.
        REPL_LAST="$(printf '%s\n' "$REPL_OUT" | sed 's/^you> ([^)]*) //' | grep -v '^[[:space:]]*$' | tail -n 1)"
        check_contains "$REPL_LAST" "in the kitchen" "REPL indirect question looked in the kitchen"
        check_contains "$REPL_LAST" "which one did you mean?" "REPL indirect question asked which object"
      fi

      if [ "$AUTO" -eq 0 ] && [ -t 0 ] && [ -t 1 ]; then
        printf '\n  Leave the REPL with a blank line, Ctrl-D, or Ctrl-C - none of them stop\n'
        printf '  the demo: it picks up again at step 6.\n'
        read -r -p "  -> Want to type your own live sentences in the REPL now? [y/N] " try_repl
        if [[ "${try_repl:-}" =~ ^[Yy]$ ]]; then
          run_repl "$HERE/ask.sh"      # trap-guarded: Ctrl-C stays in the REPL
        fi
      fi
    fi
    ;;

  # ------------------------------------------------------------------ 6/7
  5)
    banner 6
    expect_box \
      "Piper synthesizes a spoken WAV ('hello, how are you?'); Whisper transcribes it; HUMAN INPUT REQUIRED at 'run \"...\"? [y/N]': type 'y' (or type a replacement command!) and press Enter." \
      "Prints 'you (heard): Hello, how are you?', waits for human 'y' confirmation before executing, prints reply, and voices it via Piper TTS (--speak, soft-failing cleanly if no speaker sink is open)."
    pause_step
    if [ -n "$GOTO" ]; then continue; fi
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
    ;;

  # ------------------------------------------------------------------ 7/7
  6)
    banner 7
    # Step 7 has no prompt of its own (its first question IS the mic prompt),
    # so it follows the key pressed at step 6: [s] there skips both.
    if [ "$SKIP" -eq 1 ] && [ "$AUTO" -eq 0 ]; then
      printf '\n[SKIP] %s — live microphone stage not run.\n' "$STAGE"
    elif [ "$AUTO" -eq 1 ]; then
      printf '[SKIP in --verify] Live human microphone capture requires a person speaking.\n'
      printf 'Run interactively with:  ROBOT_STT_DEVICE=plughw:1,0 ./sim/ask.sh --voice --speak\n'
    else
      expect_box \
        "Optional: plug in/select mic, type 'y' below, speak 'go to the kitchen' during the 5s recording, then confirm 'y' at 'run \"...\"? [y/N]'." \
        "Records 5s 16kHz mono WAV, blocks empty/hallucinated noise, prints 'you (heard): ...', waits for 'y', drives to kitchen, and speaks the reply."
      read -r -p "  -> Try live microphone recording now? [y/N] " try_mic || try_mic=""
      if [[ "${try_mic:-}" =~ ^[Yy]$ ]]; then
        "$HERE/ask.sh" --voice --speak || true
      fi
    fi
    ;;

  # ------------------------------------------------------------------ done
  *)
    break
    ;;
  esac

  stage=$(( stage + 1 ))
  if [ "$stage" -ge "$N_STEPS" ]; then
    break
  fi
done

printf '\n========================================================================\n'
if [ "${#SKIPPED[@]}" -eq 0 ]; then
  printf 'ALL DEMO STEPS COMPLETE.\n'
else
  printf 'DEMO COMPLETE — %d of %d stages were SKIPPED:\n' "${#SKIPPED[@]}" "$N_STEPS"
  for _stage in "${SKIPPED[@]}"; do
    printf '  [SKIP] %s\n' "$_stage"
  done
fi
printf '========================================================================\n'
