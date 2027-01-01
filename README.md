# Not-Dumb Robot

A JetRover that takes a sentence, picks one action from a fixed list of eight, does it, and replaces its world state with a fresh camera scan. No planner, no memory between scans.

Everything runs in Gazebo. No run on a physical robot is recorded here.

## Start here

```bash
./sim/run.sh                        # terminal 1: opens Gazebo, about a minute
./sim/ask.sh "what's on the table"  # terminal 2: the whole loop
```

For a guided tour of every lane (or a non-interactive self-check), with the sim already up:

```bash
./sim/demo.sh            # pauses at each of the 7 stages for human input
./sim/demo.sh --verify   # asserts every stage, no pauses
```

`Docs/Demo-Walkthrough.md` is the presenter script: prerequisites, what each
stage proves, the expected output, and what to say when something refuses.

`sim/setup_all.sh` builds the venvs. The first run downloads the Laya checkpoint (about 1.6 GB) into the Hugging Face cache.

## The proposal, and what happened to it

`Docs/Proposal.md` names five components. Laya survived as drawn. Whisper and VoiceStudio were substituted for lighter alternatives. Qwen survived with a defect still open. YOLO has not shipped.

| Proposal | Now | Measured |
|---|---|---|
| Laya picks the action from a fixed set | Laya 0.6.0, English encoder, 8 actions | 73.4% intent accuracy on 94 utterances |
| WhisperRT-Streaming for speech in | faster-whisper, CPU int8 | A real mic captures a 5 s WAV. No human speech transcribed yet. |
| Qwen 1.7B writes replies | qwen3:1.7b through ollama | One live reply truncated; the template carried that turn |
| YOLO26n for object detection | Colour matching ships. A YOLO model was trained on sim data and measured; it is opt-in and runs on the host | Trained: mAP50 1.00 / mAP50-95 0.904 on 16 val frames; names the grey kitchen objects individually (46/47) where colour reports `cup|fork|plate` (0/47). Stock COCO weights still call the apple a sports ball |
| VoiceStudio for speech out | Piper, lessac medium voice | WAV round trip matches the source exactly |

The eight actions are inspect, navigate, pickup, drop, report, ask_clarification, chat and stop. A generative model cannot return anything outside that list, so an action the robot cannot perform cannot be invented. Its failure mode is refusal.

## The three worked examples

The proposal walks through three scenarios. Here is where each one actually lands.

**"What's cooking?"** resolves to inspect on the kitchen when a kitchen state is present. Verified with a live drive: 91.2 seconds, four objects found. Works as drawn.

**"Grab what's on the table."** resolves to pickup with apple as the object when a kitchen state is present, and reaches the executor, which refuses it on stance. The clarification the proposal draws is reachable through the loop's follow-up rule after an inspect or navigate returns more than one object, and it fires more often than the proposal assumed, because the colour detector reports the grey cup, fork and plate as one family it cannot separate.

**"Grab the apple."** resolves to pickup correctly and reaches the executor. The executor refuses it: no gripper stance keeps the base clear of the table slab. A cup grasp does verify, through a labelled attach lock. This example does not complete.

## What is tested

```bash
.venv/bin/python -m pytest sim/nav -q --ignore=sim/nav/test_room_nav_stdin.py
# 361 passed, 7 skipped, 117 subtests passed
```

The ignored file needs `rclpy` inside the container.

| Capability | Measured |
|---|---|
| Drive to a named room, then scan | Live kitchen run, 91.2 s, 4 objects |
| Verify a scan against expected contents | 14 of 14 objects over four committed proof frames |
| Resolve a sentence to an action | 73.4% (69/94) frozen set, 73.4% (69/94) holdout |
| inspect vs navigate | 70.8% (17/24) frozen, 87.5% (21/24) holdout, zero direct swaps |
| Fill the room slot | 14 of 20 |
| Grasp a cup | Verified attach |
| Write state beside each frame | One JSON per scan, overwritten, no history |
| Text to speech | WAV round trip exact |
| Full demo, `./sim/demo.sh --verify` | 7 stages, 16 live assertions passed (2027-01-01) |

Three things about the accuracy figure. A third retune of the action descriptions was attempted on 2026-12-17, measured, and rejected, because random English words scored as well as the rewrite did. The remaining misses split into 22 vocabulary gaps where the model abstains, 12 genuine ambiguities, 13 where another description stole the utterance, and 3 where the margin gate overrode a correct top answer. Descriptions cannot fix abstentions, so the ceiling for this encoder sits at 73.4%. A better encoder, a state-conditioned call, or a second disagreeing signal is where the next gain has to come from.

## What does not work

**Object detection is trained, but not what ships.** A first YOLO model was trained on 2026-12-31 (`gen_dataset.py` → `train_yolo.py`, 60 epochs; `train_run.json` in `sim/datasets/runs/home_yolo/`). Its weights are gitignored, so `sim/datasets/` is absent on a fresh clone. Measured on 16 val frames: mAP50 1.00, mAP50-95 0.904; on the committed proof frames it names `apple, plate, cup, fork` where colour reports `cup|fork|plate` — but it mislabels the couch dog as `cushion 0.56` and reports the TV stand twice. It is **opt-in and host-only**: the container has no ultralytics/torch, so `ROBOT_DETECTOR_BACKEND=yolo` refuses there. Colour matching is the default, and 14/14 objects still verify by colour. See `sim/README.md` § "Real object detection (YOLO)".

**It has never run on a robot.** Three defects block a physical run:

1. `sim/nav/execute.py:265` greps for the sim camera topic, so on hardware every drive request answers "sim not running" and nothing moves. Defect H-1.
2. Pose comes only from `/odom`. In Gazebo that is ground truth. On a robot it is wheel integration. Defect H-4.
3. `execute.run()` only knows `docker exec` into a container, and a Jetson has no container. Defect H-5.

The full list, with evidence, is in `Docs/Hardware-Runbook.md` Section 7.

## Where things live

| Path | What it is |
|---|---|
| `sim/README.md` | Scene, waypoints, vision, grasp, every measured limit |
| `Docs/Demo-Walkthrough.md` | Presenter script: setup, the 7 demo stages, expected output, troubleshooting |
| `Docs/Proposal.md` | The original plan |
| `Docs/Technical-Report.md` | Every measurement, defect and rejected idea |
| `Docs/Hardware-Runbook.md` | Sim-only assumptions, stop procedure, hardware procedure |
| `Docs/ELI12-Recap.md` | The same status in plain language |
| `sim/nav/actions.py` | The eight actions and the descriptions Laya chooses between |
| `sim/nav/resolve.py` | Sentence to action |
| `sim/nav/room_nav.py` | Waypoint driving and the one-frame scan |
| `sim/nav/grasp.py` | Gripper executor |

## Next action

`Docs/ELI12-Recap.md` is the two-minute version. Heading to hardware, fix defect H-1 first: it is a rename plus a predicate swap, and no drive request succeeds until it is done.
