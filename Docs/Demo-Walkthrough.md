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
| Guided | `./sim/demo.sh` | A live audience. Prints the human input and expected outcome for each stage, then waits: **[Enter]** runs it, **[s]** skips it, **[q]** quits the demo. |
| Self-check | `./sim/demo.sh --verify` | Rehearsal and CI. Same stages, no pauses, asserts each expected output and exits non-zero on the first miss. |

At every `-> Press [Enter] to run this step...` prompt in guided mode:

| Key | Effect |
|---|---|
| `Enter` | run the stage, exactly as before |
| `s` | skip the stage body and go on. Prints `[SKIP] 4/8 — <stage>` (never `[PASS]`) and nothing from that stage runs; the closing summary lists what you skipped |
| `q` | stop the demo here (same as Ctrl-C at the prompt, minus the signal noise) |
| `Ctrl-C` | also stops the demo, cleanly: `[demo] interrupted at <stage> — stopping the demo.` |

`--verify` never prompts, so it never skips: every stage runs and asserts.
Stage 8 has no prompt of its own, so an `s` at stage 7 skips both.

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
resolver, the scan path, the gripper and the audio lane in one pass.

```bash
./sim/run.sh gui:=false            # terminal 1, or ./sim/run.sh for a window
./sim/demo.sh --verify 2>&1 | tee /tmp/demo_verify.log   # terminal 2
```

A good run ends with `ALL DEMO STEPS COMPLETE.` and **18 `[PASS]` lines**. Keep
the log; if a live stage behaves differently, the log says whether the host or
the demo changed.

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

Two terminals:

```bash
./sim/run.sh        # terminal 1: the world, leave it running
./sim/demo.sh       # terminal 2: the tour, press Enter at each stage
```

Each stage prints `HUMAN INPUT` and `EXPECTED OUTCOME` first. Read the expected
outcome to yourself, press Enter, then narrate what appeared. If a stage is slow, broken
or not this audience's, press `s` instead: it prints `[SKIP] 4/8 — <stage>`, runs
nothing from that stage, and carries on. `q` or Ctrl-C stops the demo. The quotes below
are from the verified run, not from the script's intentions.

### Stage 1 of 8 — Preflight, camera geometry, action vocabulary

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

### Stage 2 of 8 — Live snapshot, palette labels, YOLO gate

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

**Say:** "The colour lane ships. The YOLO lane is installed on the host but not
in this container, so here it refuses rather than returning an empty room that
would read as 'nothing is there'." A trained model now exists on the host
(measured 2026-12-31; see `sim/README.md`), but it is opt-in and needs to run
where ultralytics is installed. If someone asks about the stock COCO weights:
they call the apple a sports ball, which is why the setup script's honest limit
says installing ultralytics only proves the lane loads.

### Stage 3 of 8 — Flash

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

### Stage 4 of 8 — Waypoint navigation and scans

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

If someone asks **which detector this is: neither lane is YOLO.** The `OK`/`MISS`
lines are colour at a projected position (`detect.verify_frame`), and the
`- apple, left, upper, 75% confident` list is palette segmentation
(`classify.py`, via `ROBOT_DETECTOR_BACKEND`, default `palette`). Both are
colour. `cup or fork or plate` is honesty about palette colours 25 LAB apart,
not a guess, and "75% confident" is colour agreement, not a model probability.
A trained YOLO model exists now but is opt-in and host-only; the full
explanation is `sim/README.md` § "How a stage-4 scan actually detects objects
(it is not YOLO)".

The stage then offers two optional hands-on checks: `k` for raw keyboard
teleop, `m` for the room menu (`1` base, `2` kitchen, `3` living, `s` scan,
`f` flash, `g:cup` / `d:cup`, `q` quit). Skip them on a tight schedule: press
Enter at that prompt to go straight on to Stage 5.

Skipping the **whole** stage is the `s` key at the Stage 4 prompt, before any of
it runs: `[SKIP] 4/8 — Waypoint Navigation & Geometric Scan (Base + 2-View
Living Room)` appears, neither drive runs, and the teleop / room-menu sub-prompts
are skipped too. On a tight schedule that is the one to press, not the Enter at
the sub-prompt below.

Quitting either tool — Ctrl-C for teleop, `q` or Ctrl-C for the room menu —
returns you to the Stage 4 prompt rather than advancing, so you can drive or
scan again, or press Enter to continue to Stage 5. Those two tools own the
terminal while they run, so Ctrl-C there belongs to the tool, not the demo.
Nothing in Stage 4 is re-run when you come back; only the banner and the prompt
are reprinted.

### Stage 5 of 8 — One-shot natural language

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
template carries the turn when the model is unavailable. Stage 6 shows that
template.

### Stage 6 of 8 — Multi-turn REPL, pickup and drop

**Shows:** state carried across turns and two honest refusals. The script runs
this session with `ROBOT_LLM=0` so the template prose is visible.

> **Honesty note (chair exclusion).** The grasp stance solver is now
> furniture-aware: `required_stance` asks `scene.furniture_blockers` whether
> the base footprint would overlap any static furniture (table, both chairs,
> couch, TV stand, console, wall ring). The cup at `(-4.62, 0.42)` can only be
> reached from a stance inside `chair_a` (the old `(-4.62, 0.9, -90.0)` was a
> complete footprint overlap with the seat), so the pickup is **refused**, not
> performed. Before this fix the pendant picked the cup up while the base was
> teleported inside the chair. The verified-pick turn is the console mug at
> the base stop (clear stance `(0.85, 1.3, 90.0)`), not the kitchen cup.
> `sim/demo.sh` and the section below say so plainly rather than claiming a
> pass the executor cannot honestly give.

```
you> go to the kitchen
you> tell me what the camera saw
you> pick up the apple
you> go to the kitchen
you> pick up the cup
you> drop the cup
```

The replies this script now produces (re-derived from the stance solver and
`loop.reply()`; the positions carry the live float noise of the pose topic, so
the exact decimals vary run to run):

```
I found plate, fork and apple in the kitchen - which one did you mean?
In the kitchen: centre (cup or fork or plate), left (cup or fork or plate), centre apple, right (cup or fork or plate).
I tried to pick up the apple but the grasp failed (grasp failed: no furniture-clear stance reaches apple at (-4.62, -0.14, 0.3249999991180088) (blocked by dining_table, chair_b)).
I found fork, plate and apple in the kitchen - which one did you mean?
I tried to pick up the cup but the grasp failed (grasp failed: no furniture-clear stance reaches cup at (-4.62, 0.42, 0.3199999991180088) (blocked by chair_a, dining_table)).
I dropped the cup.
```

**Say:** "The kitchen has several things in view, so the follow-up rule names
them instead of guessing — that fires more often than the proposal assumed,
because the grey cup, fork and plate are one family to the colour detector. Two
of the four kitchen items are refused, and the refusal names the blocker. The
apple is mid-table: `chair_b` and the table slab leave no clear stance. The cup
is no longer reachable either: the only stances that reach it sit inside
`chair_a`, and the executor will not teleport the base into a chair — the old
behaviour put the robot inside the seat while claiming a verified pick. The
grasp that does verify is the console mug at the base stop, held by an attach
lock and reported as 'attach lock', not 'friction'. The drop turn still runs
after the refused pickup: nothing was held, the gripper opens in free space,
and the reply reports the cup stayed put."

After the REPL, `demo.sh` re-syncs the Gazebo pose to `/odom`. Grasping
teleports the base without turning the wheels, so without the resync a following
drive would be offset. If you skip the script and drive by hand afterwards,
expect that offset; the clean fix is a sim restart.

**Leaving the live REPL (the `[y/N]` prompt after the scripted session) is safe
now.** The `you>` prompt itself says how: `you> (blank line, Ctrl-D or Ctrl-C
leaves)`. All three end the REPL and nothing else — the demo prints
`[repl closed — back to the demo]` and goes on to Stage 7. The reason it used to
kill the demo was a process-group problem, not a `loop.py` bug: the terminal
sends SIGINT to the whole foreground group, so the demo's shell received it too.
`demo.sh` now installs a SIGINT trap that treats Ctrl-C as "the child owns the
terminal, carry on" while the REPL, the Stage 4 tools or the guided voice prompt
are running (`CHILD_RUNNING=1` in the script), and as a clean `[demo]
interrupted at <stage> — stopping the demo.` / exit 130 at its own prompts.
Ctrl-C in the middle of a turn is handled too: the turn is dropped with
`Stopped that turn - nothing reported as done. Back at the prompt.` and the
prompt returns; it is never reported as a finished action.

One visible side effect: while a child owns the terminal, Ctrl-C also prints
`[demo] interrupted inside a tool - the demo is still running at <stage>.` That
line is the trap noticing the signal, not a failure — the tool's own output and
the demo carry on.

### Stage 7 of 8 — Speech out and speech in

**Shows:** Piper speaks a sentence, Whisper transcribes it, and nothing executes
until a human confirms.

**What appears:** `you (heard): Hello, how are you?`, then
`run "Hello, how are you?"? [y/N]`. Type `y` (or type a corrected command
instead), and the robot answers `Hello - ready for a command.` and voices the
reply when a sink is available.

**Say:** "The transcript is always shown and gated. An empty or garbage
transcript is re-asked, never executed. TTS fails soft: if there is no speaker,
the printed sentence is still the answer."

### Stage 8 of 8 — Optional live microphone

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
| pickup | `pick up the cup`, `grab the cup`, `pick up the apple` |
| drop | `drop the cup`, `put down the cup` |
| chat | `hello, how are you?` |
| ask_clarification | `what is cooking?` |
| stop | `stop right now` |
| self-location (`report`, terminal) | `where are you?`, `where are you right now?` - says the robot has no pose and names the last scanned room, if any; no drive, no scan |

Three rules keep a live demo out of trouble:

1. **Pickup and drop need a scan first in the same session.** The object slot is
   filled from the prior state's labels, and a one-shot `ask.sh` starts with no
   state. In the REPL: scan, then grasp. The 94-utterance measurement also says
   one sentence in four is still wrong — most of those are abstentions, not
   wrong actions.
2. **Some near-misses land elsewhere.** `look at the living room` asks for
   clarification, `go back to base` resolves to stop, and
   `go to the base station` asks for clarification. `go to base` works. If a
   sentence lands oddly, that is the measured 73.4% resolver in public: say so
   and rephrase.
3. **"Where are you?" has no honest answer beyond what was scanned.** The
   robot's state has no pose (see "What not to claim"), so the question is
   short-circuited to a plain statement of that limit - naming the room of the
   last scan when there is one - instead of a drive. It used to resolve to
   `inspect`, living room, and die into `I could not get a fresh look` when
   the sim was down; do not demo it as a robot that knows where it is.

## If something goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| `container ... is not running` | Docker or the container is down | start Docker, then the container; the sim cannot run without it |
| `the sim is not publishing /depth_cam/depth_cam yet` | Gazebo still starting, or the launch died | wait a minute; if it persists, Ctrl-C `run.sh` and start it again |
| No Gazebo window | GNOME put it behind everything | `python3 sim/raise_window.py`, `Super`+`Tab`, or run `gui:=false` (everything but the picture still works) |
| `I could not get a fresh look from the robot (...)` | an executed turn produced no state | the bracketed text is the executor's own reason (`sim not running ...`, a scan timeout, a failed `room_nav.py`); a dead sim used to read like a vision failure, so fix what it names first |
| Qwen reply is a fragment or echoes the state | 1.7B prose lane | expected; the template fallback is load-bearing. `ROBOT_LLM=0` shows the deterministic sentence |
| No voice, only text | no audio sink or venv | `--speak` fails soft by design; the printed reply is the answer |
| Whisper hears the wrong thing | mic device/level | `arecord -l`, set `ROBOT_STT_DEVICE`, re-run; the transcript is shown and gated, so nothing wrong executes |
| Verification says 4/4 but the state says a thing is not seen | discovery is unsupervised and missed it | do not claim discovery found it; the state is prompting a closer look, and the report explains the split |
| Apple or cup grasp refused | by design: no furniture-clear stance (the chairs and the table leave no free footprint) | the refusal names the blocker (`(blocked by chair_a, dining_table)`), never a teleport into furniture; the verified pick is the console mug at the base stop |

## Reset between rehearsals

- **Fresh world:** Ctrl-C `run.sh` and start it again. Dynamic objects return to
  their spawn poses and the robot returns to spawn.
- **Pose after a grasp:** `demo.sh` re-syncs Gazebo to `/odom` after the REPL.
  A hand-driven grasp in the room menu does not; restart the sim to be clean.
- **State files:** each scan overwrites `captures/state_<stop>.json` in the
  container. There is no history by design.
- **Emergency stop of the sim** (from `Docs/Hardware-Runbook.md`):
  `docker exec jetrover_humble_dev pkill -f 'ign gazebo'`.

## What not to claim

Say these plainly if asked; they are measured, not hedged.

- The resolver is **73.4%** on the frozen set and on the holdout. inspect vs
  navigate is **70.8%** frozen, 87.5% holdout, with zero direct swaps.
- **The demo's scans are not YOLO.** Stage 4 uses palette segmentation for
  discovery and projected-position colour for `OK`/`MISS` verification. A YOLO
  model was trained on 2026-12-31 (60 epochs, mAP50 1.00 on 16 val frames) and
  names the grey kitchen objects individually (46/47 vs 0/47 for colour), but
  its weights are gitignored and it runs only on the host, not in the container.
  It also mislabelled the couch dog as `cushion` and reported the TV stand
  twice. Colour matching ships and stays the default. Stock COCO weights still
  call the apple a sports ball.
- **Nothing has run on a physical robot.** Three defects block it: H-1 (the
  liveness check greps for the sim's camera topic), H-4 (`/odom` is ground
  truth here, wheel integration on a robot), H-5 (`execute.run()` only knows
  `docker exec`). See `Docs/Hardware-Runbook.md` Section 7.
- **Human speech is unverified.** The record and file paths are; a person
  talking into the mic is not.
- Pose in the sim is ground truth from `/odom`; there is no SLAM and no map
  beyond the four waypoints.
- **The robot has no self-location in its state.** No pose, no x/y, no yaw,
  no SLAM; `state.py` builds only `room`, objects and a summary, and `room` is
  just the waypoint the last scan was taken at (`None` on a turn that did not
  scan). So "where are you" cannot be answered from what the robot knows. Ask
  it and it says so plainly - naming the last scanned room when it has one -
  and it does not drive anywhere to look; it will not invent a position.
- The drive path is guarded by the lidar on `/scan`, which is one horizontal
  plane 0.157 m above the floor: it stops for what crosses that plane (walls,
  chair legs, table legs, the couch base) and cannot see a chair seat at
  0.16-0.20 m or the table top at 0.24-0.28 m. It is a leg-level stop, not
  collision avoidance; see `Docs/Hardware-Runbook.md` 1.7.

## Cheat sheet

| Command | Purpose |
|---|---|
| `./sim/run.sh` / `./sim/run.sh gui:=false` | start the world, with or without a window |
| `./sim/demo.sh` / `./sim/demo.sh --verify` | guided tour / asserted self-check |
| guided prompt: `Enter` / `s` / `q` | run the stage / skip it (`[SKIP] n/8 — ...`) / quit the demo |
| `./sim/ask.sh "sentence"` | one turn, no REPL |
| `./sim/ask.sh` | REPL; keeps state across turns. Leave with a blank line, Ctrl-D or Ctrl-C |
| `./sim/ask.sh --wav clip.wav --speak` | transcribe a file, confirm, answer aloud |
| `./sim/drive.sh` / `./sim/drive.sh nav` | keyboard teleop / room menu |
| `./sim/drive.sh snap --draw /tmp/x.png` | one frame and its labels (paths are inside the container; the raw frame is copied back to `sim/captures/`) |
| `./sim/drive.sh nav 1` / `2` / `3` | drive and scan base / kitchen / living |
| `python3 sim/nav/geometry.py` | re-check the camera can see each surface |
| `./sim/install.sh` | re-copy the scene and nav code into the container |

For the measurement behind any claim above, `sim/README.md` carries the limits
per layer, `Docs/Technical-Report.md` carries the evidence, and
`Docs/ELI12-Recap.md` is the two-minute version.