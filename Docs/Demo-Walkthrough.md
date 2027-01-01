# Demo walkthrough

A presenter's script for showing every capability of the Not-Dumb Robot in one
session, in the simulator. It follows `sim/demo.sh` stage by stage, quotes the
output that run actually produced on 2026-12-24, and keeps the honest limits in
front of the audience rather than in a footnote.

The demo's claim is narrow and deliberate: a sentence goes in, one action comes
out of a fixed list of eight, the robot does it, and its world state is replaced
by a fresh camera scan. Nothing invents an action. When the robot cannot do
something, it says so.

## Two ways to run it

| Mode | Command | For |
|---|---|---|
| Guided | `./sim/demo.sh` | A live audience. Prints the human input and expected outcome for each stage, then waits: **[Enter]** runs it, **[s]** skips it, **[q]** quits the demo, a **digit 1-7** jumps to that step. |
| Self-check | `./sim/demo.sh --verify` | Rehearsal and CI. Same stages, no pauses, asserts each expected output and exits non-zero on the first miss. |

At every `-> [Enter] run, [s] skip, [q] quit, [1-7] jump, [?] list, [f] flash:`
prompt in guided mode:

| Key | Effect |
|---|---|
| `Enter` | run the stage, exactly as before |
| `s` | skip the stage body and go on. Prints `[SKIP] 4/7 — <stage>` (never `[PASS]`) and nothing from that stage runs; the closing summary lists what you skipped |
| `q` | stop the demo here (same as Ctrl-C at the prompt, minus the signal noise) |
| `1`-`7` | **jump** to that step now: prints `[JUMP] step 4 -> step 6 (Multi-Turn REPL...)`, skips the rest of the current step, and prints the target's banner on arrival. Jumping **backwards** re-runs the target (a presenter may want to show stage 2's snapshot or stage 3's drive again) |
| `?` or `l` | list the 7 step titles, so you do not have to memorise the numbers |
| `f` | run the optional flash pair (the honesty check + the in-container toggle) and come back to the same prompt. Flash is no longer a stage — see the appendix |
| anything else (`0`, `8`, `12`, `abc`, blank) | prints a hint and re-prompts; the demo stays alive |
| `Ctrl-C` at the prompt | stops the demo, cleanly: `[demo] interrupted at <stage> — stopping the demo.` (exit 130) |
| `Ctrl-C` **while a step is running** | cancels **that step only**: interrupts the command, prints `[CANCELLED] 3/7 — <stage> — interrupted; not run to the end, no [PASS].`, runs none of that step's remaining commands, and carries on to the next step. This is not the same as `s`, which skips a step *before* it starts |

`--verify` never prompts, so it never skips and never cancels: every stage runs
and asserts.
Stage 7 has no prompt of its own, so an `s` at stage 6 skips both.

With the sim already up, a full `--verify` run took about **10 minutes** on this
host. The guided mode adds your narration, the pauses, and any optional hands-on
stages; budget 20 to 30 minutes for a comfortable session.

## Before the audience arrives

### One-time setup

The demo assumes what `sim/README.md` assumes: a running
`jetrover_humble_dev` container with the JetRover ROS 2 Humble workspace, and
the host venvs built by one script.

```bash
./sim/setup_all.sh      # .venv (laya), .venv-vision, .venv-audio, .venv-tts
```

That downloads the Laya checkpoint (about 1.6 GB into the Hugging Face cache),
the Piper voice (`en_US-lessac-medium`, about 63 MB), and Whisper `base.en`. It
verifies ollama but never pulls a model, so check the prose lane yourself:

```bash
ollama list            # qwen3:1.7b should be listed
ollama serve           # only if the service is not already running
```

Optional for the last two stages: a working audio output sink for `--speak`
(failure is soft, the sentence still prints) and a microphone for `--voice`
(`arecord -l` to find the device).

### Rehearsal, on the day

Run the self-check once before anyone is watching. It proves the sim, the
resolver, the scan path and the audio lane in one pass. (It does not exercise
the grasp executor: grasping is out of the demo on purpose — it teleports the
base — see "Why grasping is not in the demo".)

```bash
./sim/run.sh gui:=false            # terminal 1, or ./sim/run.sh for a window
./sim/demo.sh --verify 2>&1 | tee /tmp/demo_verify.log   # terminal 2
```

A good run ends with `DEMO COMPLETE` / `ALL DEMO STEPS COMPLETE.` and **16
`[PASS]` lines** (down from 18: two flash assertions went with the flash stage,
and two grasp assertions went with the grasp turns the demo no longer runs; then
up from 14 by the two stage-5 checks on the indirect question's reply). Measured
on 2027-01-01: `./sim/demo.sh --verify` printed exactly 16 `[PASS]`, no `[FAIL]`,
and 7 stage banners. Keep the log; if a live stage behaves differently, the log
says whether the host or the demo changed.

### Preflight in ten seconds

If you would rather check the pieces than trust the banner:

| Check | Command | Pass means |
|---|---|---|
| Container up | `docker ps --format '{{.Names}}' \| grep jetrover_humble_dev` | the name prints |
| Sim publishing | `docker exec jetrover_humble_dev bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list' \| grep /depth_cam/depth_cam` | the topic prints |
| Resolver loads | `./sim/ask.sh "hello"` | `Hello - ready for a command.` in under ~15 s |
| Prose lane | `curl -s localhost:11434/api/tags` | JSON listing `qwen3:1.7b` |

If `/depth_cam/depth_cam` is missing, the sim is still starting; give it a
minute, then restart `./sim/run.sh`. The script fails with that instruction
rather than hanging.

## The guided walkthrough

### The pane set

`./sim/demo.sh` prints this block before step 1, so the operator can see what
the other terminals are meant to be running:

```bash
# pane 1 - the world
./sim/run.sh
# pane 2 - the demo
./sim/demo.sh
# pane 3 - ollama traffic: prompt in, sentence out
python3 sim/ollama_tee.py                 # prints REQ/RESP bodies, :11435
ROBOT_LLM_URL=http://127.0.0.1:11435 ./sim/demo.sh
# pane 4 - ollama service log (access lines + timings; no message content)
journalctl -u ollama -f
```

What each pane actually shows, because that is why both are worth listing:

| Pane | Shows | Does not show |
|---|---|---|
| 3 - `sim/ollama_tee.py` | the request and response **bodies**: the state summary `loop.reply()` sent, and the one sentence Qwen returned | nothing else of the demo; it is an HTTP tee on `:11435` forwarding to `:11434` |
| 4 - `journalctl -u ollama -f` | ollama's own service/access lines and timings (`[GIN] 200 \| 834us \| POST "/api/chat"`, runner start-up) | **no prompt or reply text** - it never has the message content |

`sim/ollama_tee.py` ships in the repo (stdlib only, no dependencies). Run the
demo with `ROBOT_LLM_URL=http://127.0.0.1:11435` (or export it in the pane) for
the tee to see the traffic. On this host ollama runs as a systemd service
(`/usr/local/bin/ollama serve`, pid 3447), which is why pane 4 is a
`journalctl -u ollama -f` and not a terminal where you started it.

**Cold loads and the timeout.** `ROBOT_LLM_TIMEOUT` defaults to 30 s
(`sim/nav/llm.py`). A cold large-model load can exceed that, and then you see a
request in the tee with no reply. Raise it for the demo
(`ROBOT_LLM_TIMEOUT=120`) or keep the default `qwen3:1.7b`, which answers in
about 1.1 s cold on this host. `ROBOT_LLM=0` turns the lane off (template
reply); `ROBOT_LLM_MODEL` picks another model. The demo itself adds no new knob.

### Running the tour

```bash
./sim/run.sh        # pane 1: the world, leave it running
./sim/demo.sh       # pane 2: the tour, press Enter at each stage
```

Each stage prints `HUMAN INPUT` and `EXPECTED OUTCOME` first. Read the expected
outcome to yourself, press Enter, then narrate what appeared. If a stage is slow, broken
or not this audience's, press `s` instead: it prints `[SKIP] 4/7 — <stage>`, runs
nothing from that stage, and carries on. `q` or Ctrl-C at the prompt stops the
demo. A digit (`1`-`7`) jumps to that step; `?` lists the titles; `f` runs the
optional flash pair. Ctrl-C while a step is actually **running** cancels that
step only (see "Cancelling a step that is already running" below). The quotes
below are from the verified run, not from the script's intentions.

### Stage 1 of 7 — Preflight, camera geometry, action vocabulary

**Shows:** the sim is live, the camera can see whole surfaces from every
waypoint, and the policy's action list is fixed at eight.

**What appears:**

- `sim running`
- The pinhole model: `camera: 0.450 m high, 0.256 m ahead, 18.5 deg down,
  hfov 60.0 deg`, then four waypoints, each ending
  `=> OK, whole surface in one frame`.
- Eight `ok <action>` lines: inspect, navigate, pickup, drop, report,
  ask_clarification, chat, stop, with `continues` or `terminal` for each.

**Say:** "Every stop is chosen so the whole table fits in one frame. The model
picks one of these eight and cannot return a ninth, so it cannot invent an
action this robot has no executor for."

### Stage 2 of 7 — Live snapshot, palette labels, YOLO gate

**Shows:** vision without moving the robot, an ad-hoc label added to the colour
palette, and a detector that refuses instead of faking an empty room.

**What appears:** `captured .../captures/snap.png (640x400)`, boxes such as
`cup|fork|plate  22266 px`, a state written to the container's
`/tmp/demo_snap_state.json`, and an annotated image at the container's
`/tmp/demo_snap_box.png`. `drive.sh` copies the frame back to
`sim/captures/snap.png` on the host; the drawn boxes and the state JSON stay in
the container, so view them with
`docker cp jetrover_humble_dev:/tmp/demo_snap_box.png /tmp/` if you want to show
one. The custom label file adds `lemon` to the palette; nothing lemon-coloured
is in view, so the boxes do not change — the point is that the merge is
accepted, not that a lemon appears.

The YOLO attempt prints:

```
backend 'yolo' unavailable: ultralytics is not installed; train/download a model or use the palette backend (pip install ultralytics)
```

**Say:** "The colour lane ships. The YOLO lane is installed on the host but was
never trained, so it refuses rather than returning an empty room that would read
as 'nothing is there'." If someone asks about the stock COCO weights: they call
the apple a sports ball, which is why the setup script's honest limit says
installing ultralytics only proves the lane loads.

### Stage 3 of 7 — Waypoint navigation and scans

**Shows:** driving to a named room and verifying what is there, twice in the
living room because the couch and the TV face opposite ways.

**What appears:** base first, ending `2/2 objects found` with
`OK toolbox 100%`, `OK mug 97%`, and a state that names its uncertainty instead
of guessing (`dog or toolbox`, `cushion or mug`). Then the living room:
`4/4 objects found` at the couch (remote, cushion, dog, blanket) and
`4/4 objects found` at the TV (three screen windows plus the stand).

**Say:** "Verification projects the map's known positions into the frame and
scores colour there — it answers 'is the thing where the map says'. Discovery
is unsupervised and can miss one; the state reports that as 'not seen though
expected', which is a prompt to look again, not a claim of absence." You will
see exactly that on the TV scan: verification finds the stand's window, while
discovery lists only the TV. Do not paper over it; it is the same distinction
the proposal draws between verifying a scan and discovering objects.

The stage then offers two optional hands-on checks: `k` for raw keyboard
teleop, `m` for the room menu (`1` base, `2` kitchen, `3` living, `s` scan,
`f` flash, `q` quit). Skip them on a tight schedule: press Enter at that prompt
to go straight on to Stage 4.

The room menu itself can still take `g:<object>`/`d:<object>` (that is
`./sim/drive.sh nav`, the tool, not the demo) — but **do not use them during the
demo**: grasping teleports the robot (see "Why grasping is not in the demo"
below), and the demo prompt no longer advertises those keys.

Skipping the **whole** stage is the `s` key at the Stage 3 prompt, before any of
it runs: `[SKIP] 3/7 — Waypoint Navigation & Geometric Scan (Base + 2-View
Living Room)` appears, neither drive runs, and the teleop / room-menu sub-prompts
are skipped too. On a tight schedule that is the one to press, not the Enter at
the sub-prompt below.

Quitting either tool — Ctrl-C for teleop, `q` or Ctrl-C for the room menu —
returns you to the Stage 3 prompt rather than advancing, so you can drive or
scan again, or press Enter to continue to Stage 4. Those two tools own the
terminal while they run, so Ctrl-C there belongs to the tool, not the demo.
Nothing in Stage 3 is re-run when you come back; only the banner and the prompt
are reprinted.

### Stage 4 of 7 — One-shot natural language

**Shows:** four intents end to end, each in a fresh `ask.sh` invocation with no
prior state.

| You type | What the robot returns |
|---|---|
| `what is cooking?` | `I am not sure what you meant - could you say that again?` |
| `hello, how are you?` | `Hello - ready for a command.` |
| `look at the kitchen table` | drives to the kitchen, scans, words the state (`apple` is in it) |
| `stop right now` | `Stopping.` |

**Say:** "A vague question asks rather than guesses. The conversational turn
never moves the robot. The emergency word bypasses the model entirely. The
inspect turn is the whole pipeline: Laya picks inspect, the executor drives,
CV writes a fresh state, Qwen words it."

If the Qwen sentence is terse — the verified run returned the fragment
`Centre: cup; left: cup; centre: apple; right: cup` — say that too: the prose
lane is a 1.7B model, the state is what is authoritative, and the deterministic
template carries the turn when the model is unavailable. Stage 5 shows that
template.

### Stage 5 of 7 — Multi-turn REPL, navigate, report, and an indirect question

**Shows:** state carried across turns, and the deterministic template reply when
the prose lane is off. The script runs this session with `ROBOT_LLM=0` so the
template prose is visible.

```
you> go to the kitchen
you> tell me what the camera saw
you> what's for dinner?
```

The replies (from the verified run of 2027-01-01 — the wording follows the fresh
state, so the object names and counts move run to run):

```
I found fork, plate and apple in the kitchen - which one did you mean?
In the kitchen: left (cup or fork or plate), centre (cup or fork or plate), centre apple, right (cup or fork or plate).
I found fork, plate and apple in the kitchen, but cup|fork|plate (1 of 3 not seen) was not seen though expected - which one did you mean?
```

The third turn is the point of the stage. `what's for dinner?` never says
*kitchen*: it is an indirect question the robot has to turn into a look on its
own. It does so **because of the state turn 1 left behind**, not because the
sentence implies cooking. The resolver is state-conditioned: the same sentence
with no prior state (`./sim/ask.sh "what's for dinner?"`) gates to
`ask_clarification` at confidence 0.673 and answers
`I am not sure what you meant - could you say that again?`. With a kitchen state
present it resolves to `inspect` with room `kitchen` (command token `2`) at
confidence 0.938, margin 0.909. Nothing in `resolve.py` maps the words *dinner*
or *cooking* to a room — the module docstring states principled slots with no
substring matching — so the room is read off the state text: the same sentence
against a state whose room is `living` resolves to inspect room `living`,
command token `3`, and against a state with no objects and a neutral summary it
resolves to `report` with no room and no drive.

**Say:** "The kitchen has several things in view, so the follow-up rule names
them instead of guessing — that fires more often than the proposal assumed,
because the grey cup, fork and plate are one family to the colour detector. The
second turn is a report: it re-reads the state the first turn's scan produced and
moves nothing. The third turn is the interesting one, and it is worth being
precise about: 'what's for dinner?' is not a command. Nothing in the sentence
names a room. The robot looks in the kitchen because turn 1 left a kitchen state
— the room slot is read off that state's text, not off the sentence. Asked cold,
on its own, the same sentence asks you to repeat it. That is the honest boundary:
a state-conditioned resolver, not a model that understood that dinner implies
cooking."

#### Why grasping is not in the demo

There is no `pick up` / `drop` turn in the scripted session, and no `g:`/`d:` key
on any demo prompt — on purpose. Grasping is the one thing in this project that
moves the robot with Gazebo's `set_pose`, and the presenter saw it: the base
*teleports* to the grasp stance (`grasp.py:236` `robot.teleport(*stance)`), the
attach lock re-poses the held object by `set_pose` on every arm move, and the
drop teleports the base again to a safe pose before opening the gripper
(`grasp.py:300-305`, `_DROP_SAFE_POSE`). None of that is the arm holding
something; it is a sequence of jumps.

The honest reason is in `sim/README.md`: **friction does not hold tabletop
objects on this stack** (closed fingertips sit at z≈0.385, above a cup's centre
0.32 and top 0.36, so the friction lift it tries first fails), and the verified
route is the attach lock — a labelled lock that re-poses the object by
`set_pose`. The executor still exists and its tests still pass (`grasp.py`,
`test_grasp.py`, `test_execute.py`); it is simply not demonstrated. The
`./sim/drive.sh nav` menu can still take `g:<object>`/`d:<object>` if someone
wants to see it and accepts the teleport.

#### Interrupting the REPL (and leaving it)

**Leaving the live REPL (the `[y/N]` prompt after the scripted session) is safe
now.** The `you>` prompt itself says how: `you> (blank line, Ctrl-D or Ctrl-C
leaves)`. All three end the REPL and nothing else — the demo prints
`[repl closed — back to the demo]` and goes on to Stage 6. The reason it used to
kill the demo was a process-group problem, not a `loop.py` bug: the terminal
sends SIGINT to the whole foreground group, so the demo's shell received it too.
`demo.sh` installs a SIGINT trap that treats Ctrl-C as "the child owns the
terminal, carry on" while the REPL, the Stage 3 tools or the guided voice prompt
are running (`CHILD_RUNNING=1` in the script), and as a clean `[demo]
interrupted at <stage> — stopping the demo.` / exit 130 at its own prompts.
Ctrl-C in the middle of a turn is handled too: the turn is dropped with
`Stopped that turn - nothing reported as done. Back at the prompt.` and the
prompt returns; it is never reported as a finished action.

One visible side effect: while a child owns the terminal, Ctrl-C also prints
`[demo] interrupted inside a tool - the demo is still running at <stage>.` That
line is the trap noticing the signal, not a failure — the tool's own output and
the demo carry on.

#### Cancelling a step that is already running

`s` skips a step *before* it starts. Ctrl-C while a step's command is running is
different: it cancels **that step only**. Each stage command runs in its own
process group (`run_step` in `demo.sh`, `set -m`), so one `kill -INT -$PGID`
reaches the command and its children (the `docker exec`, the container-side
python) and nothing else. The step prints
`[CANCELLED] 3/7 — <stage> — interrupted; not run to the end, no [PASS].`, none of
that step's remaining commands run, and the demo goes on to the next step. A
cancelled step is not listed as skipped in the closing summary, because it was
not a skip.

### Stage 6 of 7 — Speech out and speech in

**Shows:** Piper speaks a sentence, Whisper transcribes it, and nothing executes
until a human confirms.

**What appears:** `you (heard): Hello, how are you?`, then
`run "Hello, how are you?"? [y/N]`. Type `y` (or type a corrected command
instead), and the robot answers `Hello - ready for a command.` and voices the
reply when a sink is available.

**Say:** "The transcript is always shown and gated. An empty or garbage
transcript is re-asked, never executed. TTS fails soft: if there is no speaker,
the printed sentence is still the answer."

### Stage 7 of 7 — Optional live microphone

**Shows:** the real `arecord` capture path, if a person and a microphone are
available.

```bash
ROBOT_STT_DEVICE=plughw:1,0 ./sim/ask.sh --voice --speak
```

`plughw:1,0` is the device this host used; take yours from `arecord -l`. Say
"go to the kitchen" during the recording, then confirm with `y`.

**Say before you start:** "Human speech into this microphone has never been
verified — the recording path has, and the file round trip has. In an empty
room one capture in five produced a fixed hallucination, which is why the
confirm prompt exists and why the runbook proposes an energy floor (defect
H-6)." `--verify` skips this stage because it needs a person.

## Free-form Q&A: sentences that work

These were resolved on 2026-12-24 with the shipped action descriptions. Use
them in the REPL (`./sim/ask.sh`, one turn per line; leave with a blank line,
Ctrl-D or Ctrl-C — inside the demo all three only leave the REPL) rather than
improvising under pressure.

| Intent | Sentences verified to resolve to it |
|---|---|
| inspect | `look at the kitchen table`, `check the table`, `inspect the kitchen`, `look at the couch`, `check the living room`, `scan the living room` |
| navigate | `go to the kitchen`, `drive to the living room`, `go to base`, `drive to base` |
| report | `tell me what the camera saw` |
| pickup *(not in the demo)* | `pick up the cup`, `grab the cup`, `pick up the apple` |
| drop *(not in the demo)* | `drop the cup`, `put down the cup` |
| chat | `hello, how are you?` |
| ask_clarification | `what is cooking?` |
| stop | `stop right now` |

One row of that table depends on context, and it is the one Stage 5 now shows:
a question that names no room resolves only when a state is present.
`what's for dinner?` asked cold (`./sim/ask.sh "what's for dinner?"`, no prior
state) gates to `ask_clarification`. The same sentence inside the Stage 5 REPL,
after `go to the kitchen`, resolves to `inspect` with room `kitchen` (command
token `2`) at confidence 0.938, margin 0.909, because the room slot is read off
the state text that turn 1 left. Measured 2027-01-01; nothing in `resolve.py`
keys on the words *dinner* or *cooking*.

Two rules keep a live demo out of trouble:

1. **Pickup and drop are not in the demo, and the keys are not offered.** They
   need a scan first in the same session (the object slot is filled from the
   prior state's labels, and a one-shot `ask.sh` starts with no state) — and
   more importantly a grasp teleports the base (see "Why grasping is not in the
   demo"). The 94-utterance measurement also says one sentence in four is still
   wrong — most of those are abstentions, not wrong actions.
2. **Some near-misses land elsewhere.** `look at the living room` asks for
   clarification, `go back to base` resolves to stop, and
   `go to the base station` asks for clarification. `go to base` works. If a
   sentence lands oddly, that is the measured 73.4% resolver in public: say so
   and rephrase.

## If something goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| `container ... is not running` | Docker or the container is down | start Docker, then the container; the sim cannot run without it |
| `the sim is not publishing /depth_cam/depth_cam yet` | Gazebo still starting, or the launch died | wait a minute; if it persists, Ctrl-C `run.sh` and start it again |
| No Gazebo window | GNOME put it behind everything | `python3 sim/raise_window.py`, `Super`+`Tab`, or run `gui:=false` (everything but the picture still works) |
| `I could not get a fresh look...` | an executed turn produced no state | read the container log; often the sim died or the scan timed out (`execute.run` prints the reason) |
| Qwen reply is a fragment or echoes the state | 1.7B prose lane | expected; the template fallback is load-bearing. `ROBOT_LLM=0` shows the deterministic sentence |
| No voice, only text | no audio sink or venv | `--speak` fails soft by design; the printed reply is the answer |
| Whisper hears the wrong thing | mic device/level | `arecord -l`, set `ROBOT_STT_DEVICE`, re-run; the transcript is shown and gated, so nothing wrong executes |
| Verification says 4/4 but the state says a thing is not seen | discovery is unsupervised and missed it | do not claim discovery found it; the state is prompting a closer look, and the report explains the split |
| Grasp asked for in the demo | not offered: no `pick up`/`drop` turn, no `g:`/`d:` key on any demo prompt | the executor exists (`grasp.py`) but teleports the base; use `./sim/drive.sh nav` and `g:<obj>` only if you accept that, off-demo |

## Reset between rehearsals

- **Fresh world:** Ctrl-C `run.sh` and start it again. Dynamic objects return to
  their spawn poses and the robot returns to spawn.
- **Pose after a grasp:** nothing in the demo teleports any more — the resync
  block is gone along with the grasp turns. A hand-driven `g:`/`d:` in the room
  menu still teleports the base; restart the sim to be clean.
- **State files:** each scan overwrites `captures/state_<stop>.json` in the
  container. There is no history by design.
- **Emergency stop of the sim** (from `Docs/Hardware-Runbook.md`):
  `docker exec jetrover_humble_dev pkill -f 'ign gazebo'`.

## What not to claim

Say these plainly if asked; they are measured, not hedged.

- The resolver is **73.4%** on the frozen set and on the holdout. inspect vs
  navigate is **70.8%** frozen, 87.5% holdout, with zero direct swaps.
- **YOLO is not trained.** No weights exist for this scene. Stock COCO weights
  call the apple a sports ball. Colour matching ships in its place and merges
  the grey cup, fork and plate into one family.
- **Nothing has run on a physical robot.** Three defects block it: H-1 (the
  liveness check greps for the sim's camera topic), H-4 (`/odom` is ground
  truth here, wheel integration on a robot), H-5 (`execute.run()` only knows
  `docker exec`). See `Docs/Hardware-Runbook.md` Section 7.
- **Human speech is unverified.** The record and file paths are; a person
  talking into the mic is not.
- Pose in the sim is ground truth from `/odom`; there is no SLAM and no map
  beyond the four waypoints.

## Cheat sheet

| Command | Purpose |
|---|---|
| `./sim/run.sh` / `./sim/run.sh gui:=false` | start the world, with or without a window |
| `./sim/demo.sh` / `./sim/demo.sh --verify` | guided tour / asserted self-check |
| `python3 sim/ollama_tee.py` + `ROBOT_LLM_URL=http://127.0.0.1:11435 ./sim/demo.sh` | pane 3: the prompt (state summary) and the one sentence Qwen returned |
| `journalctl -u ollama -f` | pane 4: ollama access lines + timings only, no message content |
| guided prompt: `Enter` / `s` / `q` | run the stage / skip it (`[SKIP] n/7 — ...`) / quit the demo |
| guided prompt: `1`-`7` / `?` / `f` | jump to that step (`[JUMP]`) / list the 7 titles / run the optional flash pair |
| guided prompt: `Ctrl-C` while a step runs | cancel that step only (`[CANCELLED] n/7 — ...`, no `[PASS]`), demo carries on |
| `./sim/ask.sh "sentence"` | one turn, no REPL |
| `./sim/ask.sh` | REPL; keeps state across turns. Leave with a blank line, Ctrl-D or Ctrl-C |
| `./sim/ask.sh --wav clip.wav --speak` | transcribe a file, confirm, answer aloud |
| `./sim/drive.sh` / `./sim/drive.sh nav` | keyboard teleop / room menu |
| `./sim/drive.sh snap --draw /tmp/x.png` | one frame and its labels (paths are inside the container; the raw frame is copied back to `sim/captures/`) |
| `./sim/drive.sh nav 1` / `2` / `3` | drive and scan base / kitchen / living |
| `python3 sim/nav/geometry.py` | re-check the camera can see each surface |
| `./sim/install.sh` | re-copy the scene and nav code into the container |

## Appendix: Flash (optional, not a stage)

Flash is no longer a stage of the default run. Press `f` at any prompt (or run
`./sim/drive.sh nav f`, or `python3 sim/nav/flash.py check`) to see it on
request. It is off the happy path because the honest answer is a limitation, not
a feature.

**Shows:** the service path works; the light itself does not change pixels in
this sim.

**What appears:**

```
sim flash reaches pixels: no (Gazebo Fortress 6.18 - see flash.py docstring)
flash on: ok
```

**Say:** "The call succeeds and is wired to the world's light service. Gazebo
Fortress clamps ambient light here, so the pixels do not move; the script
reports that rather than claiming a flash photo. The robot's actual hardware
light is a chassis indicator LED on a different path (`flash.py --led`,
publishing on `/ros_robot_controller/set_led`), and that is a status light, not
an illuminator."

That limitation was moved out of the stage list, not fixed: `sim flash reaches
pixels: no` still holds on Gazebo Fortress 6.18 (ambient `<ambient>` is 1.0 1.1
1.0, and a runtime `light_config` light is accepted but does not change the
rendered frame). `sim/nav/flash.py`, `drive.sh nav f` and the room menu's `f`
all still work; `--verify` no longer asserts either flash line, which is why its
`[PASS]` count is 16 and not 18 (the two flash lines plus the two stage-5
indirect-question checks account for the difference).

For the measurement behind any claim above, `sim/README.md` carries the limits
per layer, `Docs/Technical-Report.md` carries the evidence, and
`Docs/ELI12-Recap.md` is the two-minute version.