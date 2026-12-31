# Not-Dumb Robot: proposal decisions, measured outcomes, and defects found by running the system

IEEE structure in Markdown. This document uses IEEE report structure (abstract, index terms, numbered sections, numbered references) in Markdown syntax. It is not IEEEtran typeset output.

## Abstract

This report compares the Not-Dumb Robot proposal [1] against the implemented system in simulation and records what survived measurement. The implemented system drives a JetRover model in Gazebo Fortress through waypoint stops, verifies one camera frame per stop against expected contents, resolves user sentences with the Laya typed-decision encoder over a fixed eight-action vocabulary, and words replies with a small local language model or a deterministic template. Three worked examples from the proposal were replayed against the implementation. Example 1 resolves as proposed when a kitchen state is present and was verified by a live drive to the kitchen. Example 2 reaches clarification, but fires more often than the proposal assumed because the colour detector reports grey objects as an indistinguishable family. Example 3 now reaches execution and still does not complete: the resolver selects pickup correctly, the tracked loop runs the grasp executor, and the executor fails honestly - a cup grasp verifies through a labelled attach lock, and the apple is refused because no gripper stance keeps the base clear of the table slab. Measurements in this report were re-run on the host used for development (RTX 4090, 24 GB) on 2026-12-16. Where a re-run differs from an earlier recorded figure, the measured figure is used and the difference is stated. The tracked test suite passed 221 tests with 4 skips (Section VI-G states the excluded file); 229 passed with the same 4 skips once the holdout's 8 shape guards were added. The resolver scored 69 of 94 (73.4%) on a frozen phrasing-only intent set, and 69 of 94 (73.4%) on a disjoint holdout written afterwards (Section VI-C-2); a third attempt at retuning the action descriptions was measured against both and rejected, because its gains fell inside the noise of random-word controls. The headline number is therefore unchanged from the previous revision.

## Revision note (R2)

This revision reconciles the report with commit `82b2495` ("Add grasp/drop executor and flip pickup/drop capability"), which landed after the first draft was written against `35ba50c`. Four things changed, and each is stated where it applies:

1. The grasp executor `sim/nav/grasp.py` is tracked, and `pickup`/`drop` execute through `actions.py`, `execute.py`, `loop.py`, and `room_nav.py` instead of being refused. Sections III-C, V-B, V-C, X, and XI record the transition and keep the earlier unwired state as recorded history, because the transition is itself one of the report's findings.
2. The frozen-set recall figures in Table I and Section IX were re-run and are unchanged (91.7% pickup, 75.0% drop); `82b2495` did not touch `sim/nav/resolve.py`'s gating.
3. The scene counts in Sections III-B and VI-F were re-parsed and are unchanged (25 models, 15 static, 10 dynamic); `sim/worlds/home_3areas.sdf` is byte-identical between the two commits.
4. The tracked test suite was re-run: 221 passed with 4 skips on the host, plus 11 in-container tests (Section VI-G). This replaces the first draft's 219 figure, which was 208 host passes plus 4 skips plus 11 container passes.

The prose-lane documentation lag flagged in Section III-D was still present at `82b2495`; it has been cleared in `sim/setup_all.sh` and `sim/README.md` as part of this revision, and Section III-D says so rather than continuing to flag it. Section numbering is unchanged, so citations from the first version still resolve. Every other measurement stands as recorded and is not restated here.

## Index Terms

Decision model, Gazebo Fortress, JetRover, Laya, ROS 2, typed classification, waypoint navigation, YOLO

## I. Introduction

Docs/Proposal.md [1] proposes a robot that accepts spoken commands, chooses a next action with a decision model, drives to a named place, checks what its camera sees, and reports back in words. The proposal names five components: Whisper for speech input, Laya for decisions, Qwen for prose, YOLO for object detection, and a text-to-speech engine for spoken replies. It also names a stretch goal, a pickup system built on the JetRover arm and gripper.

This report answers one question for the next engineer: which of the proposal's decisions still hold, and which parts of the running system differ from the proposal's drawing. It is written as a technical report. Negative results are included with the same weight as positive ones, because several of them change what a successor should build next.

Scope is simulation only. No run on physical JetRover hardware is reported here. Microphone capture of a human speaker is also unverified; the speech-in path was verified with a generated WAV file (Section VI). Section V replays the proposal's three worked examples verbatim and then against the implemented system. Section VI collects the measurements. Section VII collects defects that only appeared when the full pipeline ran. Section X is the one-table status summary.

Method note on numbers. Every figure in Section VI was measured again during the writing of this report unless it is explicitly labelled as recorded earlier at a stated date. Two supplied figures did not reproduce and were replaced: the Laya decision latency and the stock YOLO confidence on the kitchen frame. A third supplied figure, a 17.8 GB installed size for VoiceStudio, does not reproduce against the project's published installers (Section III-E) and the report records the measured installer sizes there. The prose-model reversal numbers come from the commit that reversed the decision and were re-measured in part (Section VI). The report names the measurement conditions next to each number, because several figures depend on whether a model was resident, whether page cache was warm, and whether a camera state was supplied.

## II. The proposal's five load-bearing decisions

This section states the reasoning behind the proposal's decisions. Section III then states which of them survived verification. The proposal text is cited by section name where the file carries no headings for the passages in question.

### A. Waypoint navigation over visual servoing or learned steering

The proposal lists three navigation options under "Key decision - navigation type": waypoint navigation, visual servoing (see object, steer to object), and pure vision (camera to steering network). It chooses waypoints for grounded reasons. A discrete indoor layout makes the navigation problem finite: the robot only has to reach a small set of named places. One standoff pose per surface means detection runs once per arrival, so continuous perception while driving is unnecessary. Expected contents are known in advance for each place, so the camera's job becomes verification of a short list. Open-ended discovery is unnecessary complexity here. Visual servoing would require the object to be continuously visible and would couple steering to detection confidence at every frame. Learned steering would require training data and a recovery behaviour for poses outside the training distribution. The proposal also records a known limit of the waypoint assumption: if two environments share an undivided floor with no physical border, a camera scan cannot tell which labelled region an object belongs to [1]. That limit was accepted and left open.

### B. A restricted classifier over enumerated labels

The proposal describes Laya as a "stripped down llm that outputs choice of candidate labels rather than text" [1]. The reasoning is that the robot's next action comes from a finite list, so the model should return one list member with calibrated probabilities in a single forward pass. A generative model asked for an action can produce a plausible sentence that names no executable action. A classifier over enumerated options cannot return anything outside the list. Its failure mode is refusal: ask, or report that no executor exists. An invented action the robot cannot perform cannot be returned. Section IV gives the gating mechanism that turns model uncertainty into refusal.

### C. An explicit eight-action vocabulary split by whether the task continues

The proposal defines eight actions in two groups [1]. Non-terminal actions (inspect, navigate, pickup, drop) assume a follow-up decision after they complete. Terminal actions (report, ask_clarification, chat, stop) end the turn or hand control to the user. The split is load-bearing because the loop needs to know whether to call the decision model again. Inspect and navigate take a room slot. Pickup and drop take an object slot. The split also keeps conversational replies inside the same typed choice, so "tell me what you see" and "hello" are classified by the same mechanism that classifies robot actions, through their respective descriptions.

### D. Separation of decision from prose

The proposal assigns Qwen only the chat and report lanes: "For `chat` or `report`, LLM replies to user" [1]. The reasoning is division of labour. Laya selects the action and the slots. House code renders the state as text. Qwen converts that text into one sentence. The language model never selects an action and never sees anything the state did not contain. This separation bounds the damage a prose model can do: the worst outcome is a bad sentence, not a wrong drive. Section VII shows that the sentence can still be wrong when handed the state's raw fragment, and that the deterministic caveat described there exists because of that measurement.

### E. Statelessness: state overwritten each inspection

The proposal states the rule in one line: "State is overwritten after every inspection. No memory. No history. No long-term storage." [1]. The reasoning is that a false belief cannot accumulate if each scan replaces the previous state wholesale. The robot repeats the lookup instead of remembering, which also keeps the inspected state small enough for a templated prompt. Section III records one qualification found during implementation: the loop carries the prior state when no scan runs, so "no state" and "stale state" are different values and the code distinguishes them.

## III. What changed and why

The proposal's architecture survives in outline. Its components, transport, and several defaults changed under measurement. Six changes matter most.

### A. The vision lane that shipped is colour verification, not YOLO

YOLO is installed (`ultralytics` 8.4.239, stock `yolo26n.pt`, 5.3 MB, at `sim/nav/yolo26n.pt` in this tree) and wired behind a backend flag in `sim/nav/detector.py`. It is not the lane that produces state. State comes from palette segmentation over flat-shaded sim colours (`sim/nav/classify.py`), and the navigation path verifies each frame against the waypoint's expected list (`sim/nav/detect.py`), projecting known world positions into the image and scoring colour agreement in a local window. The reason is measured in Section VI: stock COCO weights return one wrong detection on the kitchen frame. A trained model remains the plan for real textures. `sim/nav/gen_dataset.py` teleports the robot to exact poses, confirms the pose from Gazebo (never from wheel odometry, which does not register teleports), and projects labels from the world file, producing Ultralytics-format data. No trained weights existed at the time of writing, so YOLO is classified as installed but not delivered in Section X.

### B. The scene physics changed after the snapshot the brief describes

At the snapshot that preceded commit `401b639`, all 25 scene models were `<static>true</static>` with zero `<inertial>` blocks (verified in git history for this report). A static body has infinite mass in Gazebo, so no gripper controller can lift one. Commit `401b639` made the ten loose detection targets dynamic with explicit masses and inertias (fork 0.04 kg to toolbox 1.2 kg) and friction coefficients of 0.8, leaving walls, floors, and furniture static. This count was re-checked for revision R2 and is unchanged at `82b2495`: model-aware parsing of `sim/worlds/home_3areas.sdf` yields 25 models, 15 static, 10 dynamic, and 10 `<inertial>` blocks; earlier `grep -c` counts of 16 and 11 include two `<static>` strings inside the file's header comment. The file itself is byte-identical between `35ba50c` and `82b2495` (md5 `6339f240ee5ff169e88c1c16da90a766`), so the grasp work changed the executor, not the physics. Physics is now a precondition for grasping, not a blocker.

### C. The grasp executor shipped into the tracked tree and is wired into the loop

`sim/nav/grasp.py` (636 lines) is tracked at `82b2495` and is the executor for `pickup` and `drop`. It drives `/gripper_controller/joint_trajectory` over `r_joint` (`l_joint` follows by `<mimic>`), mirrors `room_nav.set_arm()`'s wait-until-reached contract on the arm controller, interpolates arm goals in three steps because single large jumps stalled in probes, tries a friction lift first, and falls back to a labelled attach lock that re-poses the object at its grasp-time gripper offset on every arm move. Every result names its route (`friction`, `attach`, or `none`) and a failed grasp is `ok=False` with a reason. The four claims that the first draft of this report recorded at `35ba50c` are all false at `82b2495`:

- `sim/nav/actions.py` no longer marks both actions `capability='none'`. `pickup` and `drop` carry `capability='sim'` (lines 64 and 70), and `to_command` returns the tokens `g:<object>` / `d:<object>` (lines 235-239). The module docstring now reserves `'none'` for "this stack cannot do it at all - never for not implemented yet".
- `sim/nav/execute.py` no longer refuses them before a token is built. `_parse_grasp` (line 414) reads room_nav's `grasp pickup: {...}` line with `ast.literal_eval`, and `run()` (lines 525-538) stamps a verified grasp onto the returned state or returns `None` with `last_error` naming the failure.
- `sim/nav/loop.py` no longer excludes them. `_EXECUTABLE = frozenset({'inspect', 'navigate', 'pickup', 'drop'})` (line 67), and `reply()` has dedicated branches for a verified hold (lines 281-290) and a failed grasp (lines 291-300) that cannot render a failure as "I picked up the apple".
- `sim/nav/room_nav.py` gained the `g:`/`d:` dispatch (lines 355-371), which delegates to `grasp.py` and prints the verdict line `execute.py` parses.

The tests pin both directions. `test_grasp.py` (7 tests, fake robot, no sim) covers the friction path, the attach-lock path, and three loud failure paths. `test_execute.py` adds `test_grasp_success_returns_stamped_state` and `test_grasp_failure_returns_none_with_reason`. `test_loop.py` adds `test_grab_the_apple_executes_and_reports_verified_grasp` (asserts `command == 'g:apple'`, `unsupported is False`, and `'picked up the apple'` in the reply), `test_failed_grasp_is_reported_as_failure_never_success`, and `test_drop_executes_and_reports_release`. `test_actions.py` adds `test_grasp_actions_map_onto_grasp_tokens`; `test_resolve.py` was changed only to assert the new capability truth, with a comment recording that gating itself is unchanged.

This subsection previously recorded the opposite state, and that record is kept because the change is one of the report's findings. At `35ba50c` the container checkout carried a 509-line `grasp.py` that the host tree did not have, host `actions.py` marked both actions `capability='none'`, `execute.py` refused them, and `loop.py`'s `_EXECUTABLE` was `frozenset({'inspect', 'navigate'})`. That copy was in-progress work beyond the repository's reach; it has since been reviewed in, extended, tested, and documented in `sim/README.md` ("Grasp and drop (grasp executor)", "The action vocabulary"). The transition is what this revision reports.

What the executor does not do is worth stating with the same weight, because the report's whole value is reporting what was measured. Three limits are recorded in the code and the README rather than worked around:

- **Friction does not hold tabletop objects on this stack.** At every arm pose that reaches reliably (`LOOK_DOWN`), the closed fingertips sit at z ≈ 0.385, above a cup's centre (0.32) and top (0.36); closing at the table stance stalls at r ≈ 1.57 on contact (teleporting away let the pending close complete instantly, which is how the stall was diagnosed). The verified route is therefore the attach lock, and `grasp.py` reports `method='attach'`, never dressed up as friction. `sim/README.md` states this as "friction does not hold tabletop objects on this stack".
- **The apple has no achievable stance.** `required_stance` (grasp.py line 118) keeps the base footprint off the dining-table slab. The apple sits 0.46 m from either long edge, beyond this arm's reach from any slab-clear stance, so `required_stance` returns `None` and the grasp fails loudly with "no slab-clear stance reaches apple" rather than teleporting through furniture. A mock test pins that failure (`test_grasp_no_stance_fails_loudly`), and the pre-commit live run against the apple produced exactly that reason (Section VI-H).
- **Attach is a labelled lock, not a physics joint.** Fortress 6.18's `DetachableJoint` plugin must be declared in SDF, and that file belongs to a different card, so the lock re-poses the object each arm move plus a 0.15 s hold thread. It is a simulation affordance and the report does not present it as a physical grasp.

So the executor exists, is wired, is tested, and has been demonstrated for a cup; it is not a general picker. The honest status is verified-with-limits (Section X).

### D. The prose model was enlarged, measured, and reversed

The proposal names a small Qwen model (1.7B class) [1]. The implementation first defaulted to `qwen3.6:27b` because it was already resident on the host, then reversed that default in commit `35f5cdb` after measurement. Section VI gives the re-measured figures. The tracked default in `sim/nav/llm.py` is `qwen3:1.7b` (`MODEL = 'qwen3:1.7b'`, line 61), overridable by `ROBOT_LLM_MODEL`. A documentation lag followed that reversal: `sim/setup_all.sh` and parts of `sim/README.md` still named the 27B model as the lane default, and the first draft of this report flagged it here as a known lag. The lag outlived `82b2495`, so revision R2 fixed the two files rather than continuing to flag them: `sim/setup_all.sh` now defaults `OLLAMA_MODEL` to `qwen3:1.7b`, and `sim/README.md`'s prose-lane table, env-var table, venv table, and GPU-contention note all name `qwen3:1.7b` with `ROBOT_LLM_MODEL=qwen3.6:27b` recorded as the opt-in for a larger voice. The code default and the documentation now agree; the 27B measurements below are kept as the measurement that justified the reversal, not as a description of the current default.

### E. Speech substitutions, with two properties recorded for each

The proposal names WhisperRT-Streaming for speech input and VoiceStudio for speech output [1]. Both were substituted. Speech input uses `faster-whisper` 1.2.1 on CTranslate2 4.9.3 (`sim/nav/stt.py`, model `base.en`, CPU/int8). WhisperRT-Streaming, as published, requires conda, Python 3.9.16, and PyTorch 2.6.0, hosts its weights behind a Hugging Face access token, and carries a split licence in which the original code is CC BY-NC 4.0 (the OpenAI Whisper portions are MIT) [5]. None of those properties is fatal on a research laptop; together they mean an older pinned stack, an account dependency for weights, and a non-commercial licence on the code. The substitution avoids those three costs and is isolated in its own venv, because faster-whisper with `av` 19.1.0 fails at runtime while `av` 16.1.0 works (Section VI). Speech output uses Piper (`piper-tts` 1.9.1) with the `en_US-lessac-medium` voice (63 MB on disk; pip metadata reports the package licence as GPL-3.0-or-later). VoiceStudio is a full voice studio application (voice cloning, dubbing, transcription, audiobook tooling) licensed under AGPL-3.0, with Electron desktop builds among its installers [6]. The latest published installers (v0.6.1, 2026-12-12) measure 0.16 GB (.deb), 0.19 GB (macOS .dmg), and 0.20 GB (AppImage and Windows) by release asset size; an installed footprint including downloaded model packs would be larger and varies by configuration, so the report records asset sizes and treats any single installed-size figure as configuration-dependent. Replacing a one-sentence reply voice with a studio application would import its dependency weight and its copyleft terms for no functional gain on this lane. The substitution is a library call in a dedicated venv (`sim/nav/tts.py`). The round trip that validates both substitutions is measured in Section VI.

### F. Transport between host and container is files, not a message stream

The host loop and the container communicate through `docker exec` plus files. `sim/nav/execute.py` runs one bounded `room_nav.py <token>` process inside the container, waits for the `state_<stop>.json` files that process writes, and reads them back over stdout. Only a resolved token crosses in one direction and a state JSON (or a multi-scan set) crosses in the other. The topics `/room_nav/request` and the camera topic remain available for publish-based drivers, and `execute.py` ships a subscriber-count preflight for them, but `run()` deliberately does not consult that preflight because it launches its own `room_nav.py` process. Section IV draws this boundary.

## IV. Implemented architecture

Fig. 1 transcribes the proposal's ASCII architecture [1] as a flowchart. Fig. 2 draws the implemented system at the same level of abstraction. The difference that matters is the boundary: in the implementation, a resolved token and a state JSON are the only values that cross between the host process and the ROS 2 container for a navigation turn. Chat, report, clarification, and stop turns cross nothing, because no drive is requested.

```mermaid
flowchart TD
    U["User (Whisper)"] --> L["Laya"]
    L --> C{"chat?"}
    C -->|"yes"| Q["Qwen"]
    C -->|"no"| RA["robot_action"]
    RA --> R["Robot"]
    R --> CV["CV"]
    CV --> S["Updated State"]
    S --> L
    S --> Q
```

Fig. 1. Proposed architecture, transcribed from the proposal's ASCII diagram [1]. Chevrons denote the proposal's branch between the chat lane and the robot_action lane.

```mermaid
flowchart TD
    subgraph HOST["Host process"]
        U["User typed input or confirmed transcript"]
        STT["stt.py - faster-whisper in .venv-audio (base.en, CPU/int8)"]
        LAYA["loop.py + resolve.py - Laya English encoder, 421M parameters"]
        QWEN["llm.py - Qwen via ollama (qwen3:1.7b default)"]
        TTS["tts.py - Piper in .venv-tts (optional, off by default)"]
        EXEC(["execute.py bridge"])
        U --> STT --> LAYA
        LAYA -->|"resolved token"| EXEC
        LAYA -->|"state text for prose"| QWEN
        QWEN -->|"one sentence or None"| LAYA
        LAYA -->|"printed sentence"| TTS
    end
    subgraph CONT["ROS 2 container (jetrover_humble_dev)"]
        GZ["Gazebo Fortress - home_3areas world"]
        RN["room_nav.py - waypoint drive + one-frame scan"]
        GRIP["/gripper_controller/joint_trajectory (r_joint) - grasp.py, tracked"]
        EXEC2(["execute.py reads state JSON back"])
        RN --> GZ
        GZ -->|"camera frame"| RN
        RN -->|"state_*.json"| EXEC2
        EXEC -. "token 1/2/3/g:x/d:x via docker exec" .-> RN
        GRIP -. "g:<obj> / d:<obj> dispatch" .-> RN
    end
    EXEC2 -->|"fresh state JSON"| LAYA
```

Fig. 2. Implemented architecture at `82b2495`. Solid arrows are live calls in the tracked path. The dotted arrows are all tracked too: a `g:<object>`/`d:<object>` token crosses to `room_nav.py`, whose dispatch delegates to the tracked `grasp.py`, which drives the gripper controller. (Before `82b2495` these two arrows were the container-only path with no host caller; the first draft drew them that way.) Audio lanes run as subprocesses into per-lane venvs; they produce text and voice only.

Two properties of Fig. 2 deserve emphasis because later sections rely on them. First, the executor boundary is narrow by construction: `loop.step()` calls `execute.run(resolved)`, which returns a state dict or `None`. A `None` result means "no fresh state", and the loop reports an error instead of reusing the prior state as if it were new. For `pickup`/`drop`, `execute.run` returns `None` on a failed grasp with the reason on `run.last_error`, so the same contract covers the grasp lane: a refused stance and a dead camera reach `loop` as the same kind of event, and `reply()` words a grasp failure differently from a look failure (Section III-C). Second, the prose lane sits off the decision path. `loop.reply()` asks `llm.py` to word the state's summary; if the lane returns `None` for any reason (disabled, unreachable, timeout, malformed reply), a deterministic template over the state's own fields produces the sentence instead. The template is load-bearing, as Section VII shows.

### A. Action vocabulary

Fig. 3 shows the eight labels from `sim/nav/actions.py` [1]. The split is by whether the task continues. Non-terminal actions assume the loop decides again. Terminal actions end the turn; the prior state's summary is what `reply()` describes.

```mermaid
stateDiagram-v2
    [*] --> Ready
    Ready --> NonTerminal : inspect / navigate (room slot)
    Ready --> NonTerminal : pickup / drop (object slot)
    Ready --> Terminal : report / ask_clarification / chat / stop
    state "Non-terminal: task continues" as NonTerminal {
        [*] --> inspect
        inspect --> [*]
        navigate --> [*]
        pickup --> [*]
        drop --> [*]
    }
    state "Terminal: turn ends" as Terminal {
        [*] --> report
        report --> [*]
        ask_clarification --> [*]
        chat --> [*]
        stop --> [*]
    }
    NonTerminal --> Ready : fresh state, decide again
    Terminal --> [*]
```

Fig. 3. Action vocabulary (`sim/nav/actions.py`). All eight actions carry `capability='sim'` at `82b2495`: `inspect`/`navigate` execute as room tokens `1`/`2`/`3`, and `pickup`/`drop` execute as `g:<object>`/`d:<object>` tokens through `grasp.py`. Before `82b2495` the same figure showed `pickup` and `drop` as `capability='none'`, refused after selection.

### B. Gating

Fig. 4 draws the gate in `sim/nav/resolve.py`. The vocabulary check comes first. An out-of-vocabulary choice becomes `ask_clarification` with the raw answer preserved. The primary gate is route: a review route or an abstention becomes `ask_clarification`. The secondary gate is the runner-up margin against `MIN_MARGIN = 0.10`. Confidence is reported and never gated on; the module docstring records the reason, which is that calibrating on `answer_confidence` alone let confident wrong answers through in earlier measurements (Section VII). Slots are trusted only when the decided intent needs them, the slot answer did not abstain, and the choice belongs to the slot's vocabulary. Candidates and the verbatim raw answer survive a gated refusal so the caller can word a real question.

On the English encoder used here, the answer carries no `route` field; `resolve._route_of` derives `review` from abstention flags and `auto` otherwise. In the frozen-set measurement (Section VI), route was `auto` for all 94 utterances, so every gated refusal came from the margin rule or from the model's own `ask_clarification` pick. That is why Fig. 4 keeps both gates visible: either one can produce the refusal, and the measurements show which one fired.

```mermaid
flowchart TD
    A["Laya action answer"] --> B{"choice in vocabulary?"}
    B -->|"no"| AC["ask_clarification<br/>candidates + raw preserved"]
    B -->|"yes"| C{"route == review<br/>or abstained?"}
    C -->|"yes"| AC
    C -->|"no"| D{"margin under 0.10?"}
    D -->|"yes"| AC
    D -->|"no"| E{"actions.available()?"}
    E -->|"no: capability='none'<br/>no action at HEAD"| REF["refused: unsupported=True<br/>intent + object kept"]
    E -->|"yes"| OK["execute via token<br/>1/2/3 or g:x/d:x"]
    E -->|"terminal intent"| OK
```

Fig. 4. Gating decision in `resolve.py` (`MIN_MARGIN = 0.10`). The margin gate and the route gate both lead to `ask_clarification` with candidates preserved. Section VII reports the run where this gate produced the measured failures. Note the last branch is generic, not the pickup/drop case the first draft drew it as: `resolve.py` consults `actions.available(choice)` (line 292), and at `82b2495` every label in the vocabulary returns `True`, so the `unsupported` branch is unreachable from the shipped vocabulary. It remains as the vocabulary's own safety catch for any future action added with `capability='none'`. Gating itself was deliberately untouched by `82b2495` - the diff to `sim/nav/resolve.py` between `35ba50c` and `82b2495` is empty.

## V. The proposal's three worked examples, replayed

Each example below is quoted verbatim from `Docs/Proposal.md` under "## Example Scenarios" [1], including its punctuation. The proposal's JSX fences are reproduced with the fence language changed to plain text so the quotation stays readable on GitHub; the words inside are unchanged. A replay follows each quotation. Replays use the simulated kitchen's real contents (cup, plate, apple, fork on the dining table), not the proposal's invented contents. The proposal's Example 1 imagines `[pot, stove, bowl]`; no such objects exist in the scene.

### A. Example 1: "What's cooking?"

> ### 1: "What's cooking?”
>
> Ambiguity: Environment and Action not explicit by user
>
> User
>  ↓
> "What's cooking?"
>
>  ↓
> Laya
>  ↓
> inspect(kitchen)
>
>  ↓
> Robot
>  ↓
> moves to kitchen
>
>  ↓
> CV
>  ↓
> state = {
>   location: kitchen,
>   objects: [pot, stove, bowl]
> }
>
>  ↓
> Laya
>  ↓
> report()
>
>  ↓
> Qwen
>  ↓
> "I can see a pot on a stove and a bowl."

Replay. With the committed kitchen state supplied, the resolver returns `inspect` with `room=kitchen` and command token `2` at confidence 0.9231 (lowercase phrasing: 0.9111), margin 0.8803 (lowercase: 0.8617), route `auto`. Drive time is excluded from those figures; resolver latency on GPU is 0.012-0.032 s per decision once loaded (Section VI). A live run during this report drove the robot to the kitchen in 91.2 s, returned a fresh state with four objects and `missing=[]`, and produced the template reply "I found fork, plate and apple in the kitchen - which one did you mean?" The next-decision is `ask_clarification` because the fresh state holds more than one object and the intent was a drive. That next step matches the proposal's shape (inspect, then report) with one substitution: `loop.py` decides the follow-up from the returned state in the same turn; Laya is called once per turn, and the reply lane that answered in the live run was the template, because the live Qwen reply truncated the summary (Section VII). With `ROBOT_LLM=0` the template is the reply by design.

Two conditions govern this result and both are stated plainly. First, the resolution requires a state to condition on. With `state=None`, the capitalized phrasing gates to `ask_clarification` at confidence 0.4239 with margin 0.0066, and the lowercase phrasing classifies as `chat` at 0.5095 with margin 0.178. The environment-plus-action pairing the proposal claims therefore holds when the robot already holds a kitchen state, and does not hold on a cold first turn from phrasing alone. Second, the proposal's claimed report step is realized in this stack as `loop._decide_next` plus `reply()`, not as a second Laya call inside the same turn. The loop's structure is one resolution, one execution, one follow-up decision.

Verdict: HOLDS, with the state-present condition stated. The proposal's claim that an ambiguous question resolves into an environment plus an action is correct when a state is present.

```mermaid
sequenceDiagram
    participant U as User
    participant L as loop.py and resolve.py, Laya
    participant E as execute.py
    participant R as room_nav.py (container)
    participant S as state_*.json
    participant Q as llm.py (Qwen) / template
    U->>L: What's cooking?
    Note over L: typed sentence includes kitchen state summary
    L-->>E: inspect room=kitchen token 2, conf 0.9231, margin 0.8803
    E->>R: docker exec room_nav.py 2
    R->>S: write state_kitchen.json, 4 objects, missing empty
    S-->>E: fresh state JSON
    E-->>L: fresh state
    Note over L: next = ask_clarification, more than one object
    L->>Q: state summary text
    Q-->>U: one sentence, template reply verbatim above
```

Fig. 5. Example 1 against the implemented components. Confidence and margin are the resolver's `answer_confidence` and runner-up margin for the capitalized phrasing with the kitchen state supplied.

Where it matches: ambiguous phrasing resolves to inspect plus a room; the robot moves; CV returns a state; a reply is produced.

Where it diverges: the state contains `cup, plate, apple, fork` (with grey-family ambiguity carried in `possible` lists), not `[pot, stove, bowl]`; the follow-up decision is made by `loop.py` from the fresh state, not by a second in-turn Laya call; and the cold-start (no state) case does not resolve, as measured above.

### B. Example 2: "Grab what's on the table"

> ### 2: "Grab what's on the table”
>
> Multiple objects detected
>
> User
>  ↓
> "Grab what's on the table"
>
>  ↓
> Laya
>  ↓
> inspect(table)
>
>  ↓
> CV
>  ↓
> state = {
>   location: table,
>   objects: [apple, cup]
> }
>
>  ↓
> Laya
>  ↓
> ask_clarification()
>
>  ↓
> Qwen
>  ↓
> "I found an apple and a cup.Which one would you like?"

Replay. With the kitchen state supplied, the resolver selects `pickup` directly at confidence 0.9567 with margin 0.9218, and the object slot resolves to `apple`. Since `82b2495` the decision is executable: `pickup` carries `capability='sim'`, `actions.to_command` yields `g:apple`, `execute.run` launches `room_nav.py g:apple` in the container, and `room_nav.dispatch` delegates to `grasp.grasp('apple')`. What comes back is not a grasp. `required_stance` refuses it - "no slab-clear stance reaches apple" - because the apple sits mid-table, out of this arm's reach from any base pose that keeps the footprint off the slab. `execute.run` therefore returns `None` with `run.last_error` naming the refusal, `loop.step` sets `next='error'`, and `reply()` answers "I tried to pick up the apple but the grasp failed (no slab-clear stance reaches apple at (-4.62, -0.14, 0.325))." That sentence is a measured behaviour of `loop.reply()` lines 263-269 and 291-300, and the same refusal was produced by a live container run (Section VI-H). The proposal's inspect-then-clarify shape is reachable in this stack through the loop's next-decision rule: after an inspect or navigate execution that returns more than one object, `loop._decide_next` returns `ask_clarification`, and the template reply asks which candidate was meant. In the live Example 1 run, that rule fired and produced the clarification question. The caveat is detector ambiguity. The colour classifier reports the three grey table items as the family `cup|fork|plate` because their rendered greys sit within 25 LAB of one another (measured pairwise LAB distances: cup-plate 22.0, cup-fork 23.2; the family joins all three). Three of the four kitchen objects therefore arrive with a three-member `possible` list, and only the apple is individually labelled. Clarification in this stack thus fires more often than the proposal imagined, and the honest reason is detector ambiguity, not user ambiguity. The user said something clear enough ("grab what's on the table"); the detector cannot say which grey thing is which.

Where it matches: multiple candidates lead to a clarification question naming the candidates; the loop does not guess among them; and the grasp request now reaches an executor that reports a real outcome instead of a blanket refusal.

Where it diverges: the first resolution is `pickup`, not `inspect`, and it executes rather than being refused; the clarification, when it fires, is driven by loop policy after a scan and by grey-family ambiguity in the state; the object list is ambiguous at the detector level; and the proposal's two-object state `[apple, cup]` understates the real four-object scene. Note also that "grab what's on the table" fails for a second, independent reason if the resolution is taken literally as the apple: the apple has no stance. A `g:cup` request from the same scene does succeed (Section III-C).

```mermaid
sequenceDiagram
    participant U as User
    participant L as loop.py and resolve.py, Laya
    participant E as execute.py
    participant R as room_nav.py (container)
    participant S as state_*.json
    U->>L: Grab what's on the table
    L-->>E: pickup object=apple, conf 0.9567, margin 0.9218, token g:apple
    E->>R: docker exec room_nav.py g:apple
    R-->>E: grasp pickup: {ok: False, reason: no slab-clear stance}
    Note over L: next = error, the grasp failed
    L-->>U: I tried to pick up the apple but the grasp failed (...)
    Note over R,S: inspect path on a later turn returns 4 objects, 3 grey-family
    R->>S: state with possible=[cup,fork,plate] x3, apple x1
    S-->>L: fresh state
    Note over L: next = ask_clarification, loop policy, more than one object
    L-->>U: I found the candidates, which one did you mean, template
```

Fig. 6. Example 2 against the implemented components. The first resolution shown is the measured one with the kitchen state supplied. The lower half shows the clarification path that the loop reaches after an inspection returns several candidates.

### C. Example 3: "Grab the apple"

> ### 3: “Grab the apple”
>
> Environment not given
>
> User
>  ↓
> "Grab the apple"
>
>  ↓
> Laya
>  ↓
> inspect(table)
>
>  ↓
> CV
>  ↓
> state = {
>   objects: [apple]
> }
>
>  ↓
> Laya
>  ↓
> pickup(apple)
>
>  ↓
> Robot
>  ↓
> grasp complete
>
>  ↓
> Laya
>  ↓
> report()
>
>  ↓
> Qwen
>  ↓
> "I picked up the apple."

Replay. The resolver selects `pickup` with `object=apple` at confidence 0.9722 (measured range across phrasing and state conditions: 0.8883 to 0.9804), margin 0.9529, route `auto`. At `35ba50c` the decision was refused: `unsupported=True` with reason "pickup is in the vocabulary, but no executor in this stack; the robot must say so, not try", and `loop.reply()` returned "I cannot pick up the apple yet - there is no executor for pickup in this stack." At `82b2495` the path past resolution changed. `resolve()` now returns `unsupported=False` and `command='g:apple'` (pinned by `test_pickup_drop_keep_intent_and_object_now_executable`), `loop._EXECUTABLE` admits `pickup`, `execute.run` launches `room_nav.py g:apple`, `room_nav.dispatch` calls `grasp.grasp('apple')`, and the verdict comes back as the state's `grasp` key. For this object the verdict is a failure: the executor opens the gripper (measured `r_joint` 1.57), then `required_stance` finds no base pose that both reaches the mid-table apple and keeps the footprint off the slab, so it returns `ok=False`, reason "no slab-clear stance reaches apple at (-4.62, -0.14, 0.325)". `execute.run` returns `None`, `loop.step` sets `next='error'`, and `reply()` says "I tried to pick up the apple but the grasp failed (no slab-clear stance reaches apple at ...)". The proposal draws "Robot -> grasp complete" and a report of success. The executor now runs and reports, but for the apple it reports failure, and the report does not draw it as if it succeeded.

The history is worth stating plainly, because the transition is the finding. At the snapshot preceding commit `401b639` all 25 scene models were static with no inertial properties, so no grasp was physically possible regardless of software. The objects were made dynamic (Section III-B). A grasp executor then existed only in the container checkout, and the first draft of this report recorded it as in-progress work with no host caller (Section III-C). `82b2495` reviewed it into the tracked tree, extended it to 636 lines, flipped the capability, wired the token through `execute.py` and `loop.py`, and added the tests that pin both the success and failure paths. The measured outcomes did not change with the wiring: a cup grasp verifies through the attach lock (`method='attach'`, `r_joint` 0.03, offset held after an arm move - the live log is quoted in `sim/README.md`), and the apple still refuses on stance. What changed is that the refusal now reaches the user through the tracked loop instead of dying in a container log.

Where it matches: the environment is correctly not required; the object is correctly identified; the pipeline now contains a real grasp step, a real lift attempt, and a verified outcome; and a failure is spoken as a failure with its reason.

Where it diverges: for the apple specifically there is still no grasp and no lift, so the proposal's final three steps (grasp complete, report, "I picked up the apple.") do not happen for this object. The divergence is now a measured physical limit (arm reach against a slab, and friction that does not hold at the reachable pose) rather than a missing component.

Verdict: PARTIALLY HOLDS. The executor exists, is wired, and verifies; the proposal's example object is one the executor honestly refuses. A `g:cup` request from the same scene completes, so the pipeline is demonstrated and the example's object choice is the limit.

```mermaid
sequenceDiagram
    participant U as User
    participant L as loop.py and resolve.py, Laya
    participant E as execute.py, tracked
    participant G as grasp.py, tracked
    U->>L: Grab the apple
    L-->>E: pickup object=apple, conf 0.9722, margin 0.9529, token g:apple
    E->>G: docker exec room_nav.py g:apple
    G-->>E: opens r_joint 1.57, stance check refuses apple
    E-->>L: None, last_error = grasp failed: no slab-clear stance
    Note over L: next = error
    L-->>U: I tried to pick up the apple but the grasp failed (...)
```

Fig. 7. Example 3 against the implemented components at `82b2495`. The executor is tracked and reachable from the loop, so its verdict reaches the user. At `35ba50c` the same figure showed the two bottom arrows as container-only and no host caller, which is why the first draft's verdict was "does not hold yet". For a cup the same path returns a verified attach and `reply()` says "I picked up the cup (held by attach lock).".

## VI. Measured evidence

All measurements below were taken on 2026-12-16 on the development host (RTX 4090, 24564 MiB) unless a recorded date is stated. Temperatures and clocks were not controlled; figures are single-host observations, not benchmarks.

### A. Laya decision latency and intent results

The English encoder checkpoint contains 421,293,827 parameters (421M), counted from the loaded model during this report. Per-decision latency in a loaded process: GPU warm median 0.012 s by direct `predict` timing (15 calls) and 0.014 s through `resolve()` (15 calls); the first GPU call in a process measured 0.260 s including warm-up. CPU median 0.508 s over 7 calls (range 0.495-0.756 s). These figures replace an earlier recorded range of 0.224-0.239 s per GPU decision; the difference is conditions (loaded-process warm timing here, against recorded per-decision timings that included different overhead). The checkpoint also emits a runtime warning that one temperature entry is outside its valid range and is clamped, with advice to treat affected confidences as uncalibrated. Confidence values in this report are therefore reported as measured probabilities, not as calibrated probabilities.

Intent spot checks (state supplied unless noted): "what's cooking?" -> `inspect`, room `kitchen`, token `2`, confidence 0.9111, margin 0.8617. "what do you see" -> `report`, confidence 0.8234. "grab the apple" -> `pickup`, object `apple`, confidence 0.8883, token `g:apple`. The confidence figures are unchanged from the first draft; only the outcome changed (it was "refused as unsupported", it is now executable and the executor's stance check refuses the apple - Section V-C). Full frozen-set accuracy is in Table I.

### B. Prose lane model comparison: enlarged, measured, reversed

Commit `35f5cdb` records the reversal measurements: `qwen3.6:27b` warm 0.44 s, cold 15.3 s, 23.5 GB resident of 24 GB; `qwen3:1.7b` warm 0.07 s, cold 1.12 s, 2.0 GB resident. Re-measurement during this report reproduced the shape with different absolute values, because page cache and co-residency change cold-load time:

| Model | Warm per sentence | Cold load (first call) | Resident VRAM |
|---|---|---|---|
| `qwen3.6:27b` (17 GB on disk) | 0.80-0.81 s alone; 2.13-2.19 s while the 1.7B model was also resident | 2.67 s load alone (3.42 s total); 3.45-8.98 s load with co-residency (4.20-11.06 s total) | 22 GB (`ollama ps`); 23,602 MiB used of 24,564 MiB |
| `qwen3:1.7b` (1.4 GB on disk) | 0.12-0.15 s wall clock; 0.065-0.071 s eval time | 1.03 s load (1.15 s total) | 2.0 GB (`ollama ps`) |

The 27B model starved other CUDA work. With `qwen3.6:27b` resident (23,602 MiB used, 84 MiB free reported by PyTorch), a YOLO CUDA inference failed with `torch.OutOfMemoryError: CUDA out of memory. Tried to allocate 32.00 MiB`, where PyTorch reported process 960621 holding 21.89 GiB. Earlier records name the failure `CUDA error: CUBLAS_STATUS_ALLOC_FAILED` (Section VI-D). The exact error string varies by allocation path; the cause measured here is the same: the 27B resident set leaves under 1 GB free on a 24 GB card. The proposal's original small-model choice was right. The tracked default is `qwen3:1.7b`; `ROBOT_LLM_MODEL=qwen3.6:27b` restores the larger model without a code change.

### C. Frozen-set resolver accuracy

`sim/nav/eval_intents.py` scores `resolve.classify_batch` with `state=None` (phrasing only, no camera state) over 94 frozen utterances written before the first measurement run and not tuned against afterwards. Re-run during this report at HEAD:

| Intent | Gold | Correct | Recall | Precision |
|---|---|---|---|---|
| inspect | 12 | 9 | 75.0% | 81.8% (9/11) |
| navigate | 12 | 8 | 66.7% | 80.0% (8/10) |
| pickup | 12 | 11 | 91.7% | 84.6% (11/13) |
| drop | 12 | 9 | 75.0% | 100.0% (9/9) |
| report | 12 | 8 | 66.7% | 88.9% (8/9) |
| ask_clarification | 10 | 4 | 40.0% | 30.8% (4/13) |
| chat | 12 | 10 | 83.3% | 71.4% (10/14) |
| stop | 12 | 10 | 83.3% | 66.7% (10/15) |

Overall accuracy: 73.4% (69/94). Route was `auto` for 94 of 94; predicted `ask_clarification` was 13.8% (13/94), none of them via the route gate. Room slot on utterances naming a room: 70.0% (14/20), wrong room 0/20, no room returned 6/20. Inspect-vs-navigate pair: 70.8% (17/24), with zero direct swaps in either direction. Emergency stop words (model not consulted) account for 75.0% (9/12) of gold stops. Two readings matter. First, `pickup` and `drop` accuracy measures recognition only, and this is a property of the harness rather than a limit of the executor: `eval_intents.py` scores `resolve.classify_batch`, which stops at the intent. At `82b2495` a correct `pickup` no longer dead-ends - it proceeds to `g:apple`/`g:cup` and the executor's own verdict - but this number does not measure that leg and the report does not claim it does. Second, the trend across retunes is three measured points, and only two of them are changes to the code: the frozen set scored 54.3% (51/94) before commit `a5f93d7` retuned the action descriptions, 73.4% (69/94) after it, and 73.4% (69/94) again after a third attempt that was measured and rejected (Section VI-C-2) - so the set itself was never edited, and the last attempt moved nothing. Section VII uses the 54.3%-to-73.4% pair. The whole frozen set was re-run for revision R2 and the figures above are unchanged, as expected: `git diff 35ba50c 82b2495 -- sim/nav/resolve.py` is empty, and `eval_intents.py` was not touched, so the classification surface did not move. The only change in the test suite's resolve coverage is `test_resolve.py`'s parametrised test now asserting `available()` is `True` and `command == 'g:apple'`/`'d:apple'` instead of `unsupported is True` and `command is None` - the same assertions on intent and object, with the capability expectation flipped to match the code.

TABLE I. FROZEN-SET INTENT ACCURACY AT HEAD (STATE=NONE, N=94)

### C-2. Third retune attempt, a fresh holdout, and a negative result

Two retunes have been applied to the descriptions before this one: the pre-`a5f93d7` baseline (54.3%) and `a5f93d7` (73.4%). A third was attempted on 2026-12-17 and **not applied**, because the measurement said it was description churn. The attempt is recorded here with its numbers rather than dropped, because the point of this section is that tuning is measured, not assumed.

Method, and why a holdout came first. The frozen 94-utterance set is the surface every retune is judged against, which makes it a training set in practice even when no line is edited. Before touching any description, `sim/nav/eval_holdout.py` was added: a second set of 94 utterances (same per-intent counts, 12/12/12/12/12/10/12/12), written as a user would phrase the same eight intents, with no line copied from the frozen set (a test pins the two sets disjoint). It was **committed first**, in commit `29753b2`, and its untuned score recorded, so a frozen-set gain that did not reproduce on fresh phrasing would be visible as overfitting. The brief for this task names the section "VI-G"; the material sits here under VI-C because C is the subsection that owns the frozen-set measurement, and the numbering of this report is otherwise unchanged.

Confirmed baseline. Both sets were run against the unmodified tree and the frozen figure reproduced exactly, to the sub-metric: 69/94 (73.4%), route `auto` 94/94, predicted `ask_clarification` 13.8% (13/94), room slot 14/20, inspect-vs-navigate 17/24, emergency stop words 9/12. The holdout's untuned baseline is separately 69/94 (73.4%) - the same total by coincidence of a different per-intent shape (inspect 12/12 there against 9/12 here). No tuning was attempted against a number that had not first been reproduced.

Failure list and buckets. All 25 frozen misses were dumped with gold, predicted intent, confidence, runner-up margin and the model's full ranked list (`--json` writes the same). Classifying each miss by cause, and doing the same for the holdout, gives 50 misses across both sets:

| Bucket | Frozen | Holdout | Combined | What it means |
|---|---|---|---|---|
| vocabulary-gap abstention (gold known, model's own `ask_clarification`) | 8 | 14 | 22 | the model abstains instead of picking; `chat` is 8 of the 22 |
| stole-by-description (a competing description won) | 10 | 3 | 13 | `navigate->stop` 3, `drop->stop` 2, `stop->chat` 2, then singletons |
| genuine ambiguity (gold `ask_clarification`, model guessed) | 6 | 6 | 12 | an abstention the model failed to make |
| gate-too-strict (top-1 was already gold, margin rule overrode it) | 1 | 2 | 3 | the only bucket a `resolve.py` constant could fix |

The gate is at fault in 3 of 50 misses, so changing `MIN_MARGIN` is ruled out by the evidence, not by taste. Sweeping it confirms the direction: at `MIN_MARGIN` 0.00/0.05/0.10/0.15 the frozen set scores 67/68/69/68 and the holdout 70/69/69/68, so 0.10 is at or near the optimum on both sets and is left untouched. The room slot was checked for a vocabulary gap and there is none: re-reading Laya's room answer in isolation, all 20 frozen and all 19 holdout room-naming utterances answer the correct room. Every "no room returned" case is downstream of an intent miss, so adding a room option (intervention c) would fix nothing. `resolve.py` was not modified in this attempt.

What was tried, and the control that killed it. The two mechanism-clear leads were `stop` and `chat`. The `stop` description ("quit, nothing more to do") pulls completion-sense navigation ("go back to base", "return to the base") and completion-sense drops ("put the remote down now") into `stop`; the `chat` description abstained on 8 plain conversational questions. Eight halt-flavoured `stop` rewrites each beat the baseline on **both** sets (frozen 70-72, holdout 71-76), and the best, "halt; do not continue", fixed 10 utterances and broke 4 across both sets. That is where the control matters. Replacing a single description with random English words reaches +6 on the holdout and up to 143/188 combined over 24 draws; swapping in an *unrelated real* action description at the `stop` slot moves the count just as far. So +6 is inside the noise envelope, and the decomposition says why: 7 of the 10 "fixes" were `ask_clarification`->correct, i.e. the clarify bucket reshuffling, and that bucket is a wash - every description that reduces `ask` gains false-ask accuracy only by losing genuine ambiguity, because penalising the `ask` option moves combined accuracy from 137 to at most 141 while genuine-ambiguity capture falls from 4/20 to 2/20. Three of the four breaks were real ambiguous phrases ("Get it", "You know the one I mean") lost to `chat`, and exactly **one** gold-stop utterance actually improved. The mechanism is also relocation, not repair: the same completion-sense utterances that stopped going to `stop` moved to `chat` and `ask_clarification` instead of to `navigate`. `navigate`, `inspect` and `chat` rewrites were tried the same way and either scored flat or introduced direct inspect/navigate swaps, which the current descriptions do not have.

Outcome. No description was changed. The measured after-state is identical to the before-state on both sets: frozen 69/94 (73.4%), holdout 69/94 (73.4%). The honest finding is that `a5f93d7` already sits on a plateau for this encoder at this vocabulary: the remaining misses are 22 vocabulary-gap abstentions and 12 genuine ambiguities against 13 stole-by-description, and the abstention/ambiguity pair trades off one-for-one, so a one-clause rewrite moves utterances between buckets without moving the ceiling. The recommendation is to **not** ship a third retune. The next real gain has to come from outside the description surface - more encoder capability, a state-conditioned call (this harness is `state=None` by design), or a disagreeing second signal - and any future attempt should be judged on the holdout as well as the frozen set, because on the frozen set alone several of the rejected candidates looked like wins. The worst pair, inspect-vs-navigate, is unchanged at 70.8% (17/24) frozen and 87.5% (21/24) holdout, still with zero direct swaps in either direction; its loss is to abstention and to `chat`/`report`, exactly as `a5f93d7`'s analysis recorded.

### D. Stock YOLO on the committed kitchen frame

`ultralytics` 8.4.239 with stock `yolo26n.pt` (80 COCO classes, 5.3 MB) on `sim/captures/nav_scan_kitchen.png` (cup, plate, apple, fork) at the default confidence threshold 0.25 returns exactly one detection: "sports ball" at 0.70 on both CPU and CUDA. At threshold 0.10 a second detection appears ("cup" at 0.156); at 0.05 the output is unchanged. An earlier recorded figure of "sports ball 0.51" does not reproduce; the class and the count reproduce, the confidence moved from 0.51 to 0.70. Detection is installed but not delivered. It needs training on sim-generated data: `gen_dataset.py` teleports the robot to exact poses and projects labels from the world file (`scene.py`, cross-checked against the SDF by `test_state.py`). No trained weights existed at the time of writing.

**Addendum, 2026-12-31 — a first model is now trained.** `gen_dataset.py /tmp/dataset --per-object 20 --seed 0` produced 76 frames (12 classes, 60 train / 16 val); `train_yolo.py` trained `yolo26n.pt` for 60 epochs at `imgsz=640` on the RTX 4090 in 33 s (`train_run.json` alongside the gitignored weights). Validation on the 16-frame val split: precision 0.907, recall 0.991, mAP50 1.00, mAP50-95 0.904 (same-generator split, not a held-out set). On the four committed proof frames the model names `apple 0.94, plate 0.93, cup 0.93, fork 0.69` where the colour lane reports `cup|fork|plate`, and `mug 0.90, toolbox 0.68` for base — but it labels the couch dog `cushion 0.56` (no dog reported) and reports the TV stand twice (`0.71`, `0.46`). `eval_yolo.py` over the 76 dataset frames scores grey identity at 46/47 for YOLO against 0/47 for palette discovery. The lane is opt-in and host-only: the container has no pip, torch or ultralytics, so `ROBOT_DETECTOR_BACKEND=yolo` refuses there and `drive.sh` forwards only `CAPTURE_DIR`; `palette` stays the shipped default and the `OK`/`MISS` verification stays colour by design.

### E. Speech round trip

Piper (`piper-tts` 1.9.1, voice `en_US-lessac-medium`, 63,201,294 bytes on disk in `/tmp/piper_voices/`) synthesized "I can see a cup, a plate, an apple and a fork in the kitchen." to a 156 KB WAV. `faster-whisper` 1.2.1 (`base.en`, CPU/int8, CTranslate2 4.9.3, `av` 16.1.0) transcribed it back exactly (string equality verified). One pin is load-bearing: `faster-whisper` 1.2.1 with `av` 19.1.0 installs cleanly and fails at runtime with `TypeError: open() got an unexpected keyword argument 'metadata_errors'`; `av<17` is pinned in `sim/setup_all.sh` for that reason. The microphone recording path (`--voice`) is unverified on human speech (Section VI-H).

### F. Gripper hardware presence and scene physics counts

In the running container: `/gripper_controller/joint_trajectory` is a live topic (`trajectory_msgs/msg/JointTrajectory`, subscription count 1). The `gripper_controller` is a `joint_trajectory_controller/JointTrajectoryController` over the single joint `r_joint` (position command; position and velocity state), per `ros2_controllers.yaml` in the container workspace. The URDF (`gripper.urdf.xacro`) defines `r_joint` and `l_joint` as revolute joints with limits +/-1.57 rad, and `l_joint` carries a `<mimic joint="r_joint" multiplier="-1">`. A `/joint_states` sample during this report read `r_joint` at 6.2e-07 (closed). The hardware was always present; the blocker was physics, and the physics blocker was removed in Section III-B.

Scene counts at HEAD, parsed from `sim/worlds/home_3areas.sdf`: 25 models, 15 static, 10 dynamic, 10 `<inertial>` blocks (one per dynamic model). Before commit `401b639`: 25 static, 0 dynamic, 0 inertial blocks (git history). Two caveats on raw `grep -c` figures: the header comment contains the strings `<static>true</static>` and `<static>false</static>`, which inflate naive counts to 16 and 11; and the file is not well-formed XML for a strict parser (`--` inside a comment at line 364), which is why the counts here come from model-aware parsing, verified against the named model list. The container workspace copy of the world file is byte-identical to the host file (md5 `6339f240ee5ff169e88c1c16da90a766` for both).

### G. Test suite

Host run at HEAD `82b2495` (`.venv` python, pytest 9.2.0, re-run for revision R2): 221 passed, 4 skipped, 108 subtests passed, excluding `test_room_nav_stdin.py`, which fails collection on the host with `ModuleNotFoundError: No module named 'rclpy'`; that exclusion is the reason the command carries `--ignore=sim/nav/test_room_nav_stdin.py`. That file still has 11 tests and was copied into the container and run there with ROS sourced: 11 passed. Combined total: 232 passed, 4 skipped. The four skips are unchanged and were confirmed by `-rs` in the same run: two opt-in live tests (`ROBOT_AUDIO_LIVE` at `test_audio.py:316`, `ROBOT_LLM_LIVE` at `test_llm.py:194`), one cv2-present fallback test that cannot exercise its path when OpenCV is installed (`test_resolve.py:413`; Section VII-A), and one test requiring `rclpy` (`test_state.py:216`).

The first draft of this report recorded 219 passed (208 host + 11 container), written against `35ba50c`. The host pass count moved by 13 at `82b2495`, and the per-file collection delta accounts for all of it, measured by running `--collect-only` in a `35ba50c` worktree and at HEAD: `test_grasp.py` is new with 7 tests, `test_execute.py` goes 22 to 25 (three added: `test_grasp_success_returns_stamped_state`, `test_grasp_failure_returns_none_with_reason`, `test_parse_grasp_tolerates_noise_and_garbage`), `test_loop.py` goes 13 to 15 net (three added - `test_grab_the_apple_executes_and_reports_verified_grasp`, `test_failed_grasp_is_reported_as_failure_never_success`, `test_drop_executes_and_reports_release` - with the old `test_grab_the_apple_resolves_pickup_and_executor_says_unsupported` replaced rather than kept), `test_actions.py` goes 35 to 36 net (`test_grasp_actions_map_onto_grasp_tokens` and `test_pickup_is_accepted_now_that_grasp_has_an_executor` added, `test_unavailable_action_is_declared_not_attempted` renamed and rewritten), and `test_resolve.py` stays at 34 with one parametrised test renamed to `test_pickup_drop_keep_intent_and_object_now_executable`. Collection totals are 212 at `35ba50c` and 225 at `82b2495`, a difference of 13, which is exactly the host pass delta. The skip count agrees across both revisions; only the pass count moved. An earlier recorded figure of 203 passed and 4 skipped predates the commits that added the current tests.

### H. Live loop verification

One live turn was run during this report through the tracked path (`loop.step` with the real `execute.py` bridge, kitchen state supplied): resolution `inspect`/`kitchen`/token `2` at confidence 0.9231, margin 0.8803; drive and scan completed in 91.2 s total turn time; fresh state returned 4 objects with `missing=[]`; `next` was `ask_clarification`. The template reply was correct and complete. The Qwen-lane reply in the same run truncated the state's summary after the third item and dropped the location phrase (full defect in Section VII). Separately, the grasp executor was run once against the apple, before `82b2495` wired it into the tracked loop: the gripper reached `r_joint` 1.57 (open), then returned `ok=False` with reason "no slab-clear stance reaches apple at (-4.62, -0.14, 0.325)". That refusal is a property of the executor's stance solver rather than of its wiring, and the mock test `test_grasp_no_stance_fails_loudly` pins the same reason for the same pose, so the result still stands at `82b2495`. The verified counterpart is the cup grasp logged in `sim/README.md` (`method='attach'`, `r_joint` 0.03). No live host-loop run carrying a `g:` token was recorded for either revision; see the limit noted in Table II. The pose topic `/world/robot_world/dynamic_pose/info` was also sampled independently: all ten dynamic models read back at their `scene.py` poses in that sample. The camera topic measured approximately 60 Hz in the container during this report (two headless Gazebo instances were running concurrently, which Section VII returns to).

## VII. Defects exposed only by running the pipeline

Five defects are recorded here. The first four were found by running the system; the fifth was found during the writing of this report and is included because it changes a status claim. Two further apparent defects during verification are recorded at the end as operator error, so that the defect count is not overstated.

### A. State rendering depended on whether OpenCV was installed

`decide._render` preferred `state.prompt()` whenever the `state` module imported successfully, and fell back to the state's `summary` field only when the import raised. The `state` module sits on the OpenCV stack, so the text Laya read depended on whether `cv2` happened to be installed on the host. Neither module had changed in months. The suite was green because the environment was incomplete: without `cv2`, the fallback path executed and the test passed; with `cv2` installed, the prompt path executed, produced different prose, and the test failed. Commit `91f6de9` fixed the ordering by preferring `summary` unconditionally, then `prompt()` for build-shaped dicts without one, then JSON for minimal dicts, and tolerating only the import failure. Two tests pin the fix: one asserts identical rendering with and without the `state` import (by blocking it in `sys.modules`), and one asserts that a genuine render error propagates instead of degrading behind a bare `except Exception`. The host suite still skips the fallback test when `cv2` is present (Section VI-G), which is the correct behaviour for a test whose precondition is an absent package; the import-blocked test above is the one that runs everywhere.

### B. Doubled prompt prefix in the prose lane

`loop.reply()` pre-wrapped the state summary in its own "Say, in one sentence..." directive, and `llm.generate_sentence()` added the same directive again. With a doubled prefix, `qwen3:1.7b` echoed the raw summary fragment ("In the kitchen, the centre has a cup or fork or plate, left has a cup or fork or plate...") instead of writing prose ("The robot sees a cup, a fork, an apple, and a plate in the kitchen."). The summary is a fragment that already begins with its own location phrase ("in the kitchen: ..."), which is why doubling the directive breaks: the model receives the fragment twice-framed and copies it. Commit `35ba50c` made `llm.py` own the single instruction prefix and made `reply()` pass bare state text. The same measurement exposed a second, quieter failure in the same lane. Given the full summary including its `missing` tail, the 1.7B model either parroted the fragment or collapsed every "cup or fork or plate" ambiguity to a definite and presented the missing fork as seen. The `missing` list (expected but not seen) is the mechanism by which the robot avoids implying it saw something absent. Delegating it to the model loses it. `reply()` now words only the seen fragment and appends the caveat ("...but fork was not seen though expected.") deterministically, stripping any caveat the model worded itself first. A residual defect remains and is recorded here: in the live run of Section VI-H, the Qwen-lane reply for the kitchen state truncated the summary after the third item and dropped the location phrase ("left (cup or fork or plate), centre (cup or fork or plate), centre apple"), while the template reply for the same state was complete. Reproduction with the same state shape returned the truncated form three times consecutively, so the behaviour is systematic for this input, not sampling variance. The template fallback is therefore still load-bearing in practice.

### C. Shared simulation is a single-writer resource

A dataset-generation process teleported the robot mid-scan during an earlier verification run, so a scan labelled "kitchen" captured the living-room couch while the robot was at x=4.47 (the kitchen standoff is x=-3.37). The vision stack was correct; the label was wrong. This is recorded as a methodological finding: one Gazebo world admits one writer at a time, and any bystander process that teleports the robot (dataset generation, grasp stance placement) invalidates frames captured by another process in the same wall-clock window. Two aggravating conditions were observed during this report's own verification: two headless Gazebo instances were running concurrently in the same container (separate launches at 02:08 and 02:35), sharing one ROS graph, so node and topic observations cannot be attributed to a single instance; and `room_nav.py`'s stop tolerance means the robot does not stop exactly on the waypoint, so a frame's label is only as good as the pose passed to the verifier. Successors should treat world ownership as a lock, and should record the measured robot pose alongside every labelled frame, as `gen_dataset.py` already does by reading the pose back from Gazebo.

### D. The real-model intent test failed where every mock-based test passed

The intent test that uses the real Laya model (`test_real_agent_three_utterances`) failed on its first run against the real agent while every mock-based test passed. Two utterances were gated to `ask_clarification`: "what is on the table" at confidence 0.649 with margin 0.51, and "go to the kitchen" at confidence 0.339 with margin 0.090 against the 0.10 threshold. Both failures were reproduced during this report by loading the pre-tune action descriptions from git history (`a5f93d7^`): the same two utterances gate at 0.649/0.51 and 0.339/0.090, and "hello, how are you?" classifies as `chat` at 0.853. The cause was wording. The old `ask_clarification` description ("ask the user which object or room they meant") matched any wh-question, which pulled table-inspection questions away from `inspect`. The old `inspect` and `navigate` descriptions ("move to a room and scan its surface" / "drive to a location without scanning it") left the pair near-synonymous for short commands, and `stop` competed as runner-up. Commit `a5f93d7` retuned only the one-clause descriptions in `actions.py` (inspect owns look-and-find phrasing; navigate owns plain travel; ask_clarification now reads "the request is too vague"), with no change to `resolve.py`'s gating, margin, route, or vocabulary. The test then passed, and the frozen set moved from 51/94 (54.3%) to the 69/94 (73.4%) recorded in Table I, with the dataset unedited. The process finding is the point: mocks test the gate logic faithfully and test the model not at all. A suite that is green on fakes can still ship descriptions the real encoder cannot use. The real-agent test exists and is skip-if-unavailable only because it must never trigger a checkpoint download; on any host where `sim/setup_laya.sh` has run, it executes.

### E. Clarification-reply defect found while writing this report

`loop.reply()` has a defect that surfaced while replaying the examples. When the next-decision is `ask_clarification` and the state is empty (no objects, no labels), the reply falls back to listing the resolver's candidate intent labels as if they were objects in view: "I found chat, ask_clarification, inspect, report, drop, stop, navigate and pickup in view - which one did you mean?" The candidates are action labels, not scene objects. The branch is reachable whenever a gated refusal occurs with no prior state, which is the cold-start case of Section V-A. The fix belongs in `reply()`: when no state labels exist, the fallback should ask the user to rephrase without naming candidates as found objects. Recorded here as an open defect; no fix was applied as part of this report.

### F. Apparent defects that were operator error

Two apparent defects during verification were operator error and are excluded from the count above: an argument passed as a string where a callable was expected, and a boolean passed where a sentinel was required. Both produced misleading output that initially looked like product defects. They are recorded so the defect count in this section (five) is not overstated by verification mistakes.

## VIII. Operational notes for whoever continues this work

Three limits bind every follow-up task and are worth carrying forward explicitly.

First, one GPU serves five lanes. Laya, Qwen, YOLO training or inference, the simulator renderer, and dataset generation all contend for the RTX 4090's 24 GB. The tracked prose default is the 1.7B model, but the 27B model remains one environment variable away and it alone leaves under 1 GB free (Section VI-B), so the hazard is live for anyone who sets `ROBOT_LLM_MODEL=qwen3.6:27b`. Sequence GPU work explicitly: stop the prose model before CUDA detection or training, or keep detection on CPU while Qwen is resident. `sim/setup_all.sh` encodes this rule by never running CUDA inference in its checks.

Second, the world permits one writer (Section VII-C). Dataset generation teleports the robot; grasp stance placement teleports the robot; a live loop turn drives it. Running any two concurrently produces correctly-labelled-looking frames of the wrong place. Hold a lock around a single sim session, and record the measured pose with every frame.

Third, descriptions are code. The action descriptions in `actions.py` are the classifier's decision surface (Section VII-D). Retuning them moved frozen-set accuracy by 18 points with the dataset untouched. Any future edit to a description should be followed by a frozen-set run and the real-agent test, and the numbers recorded next to the change, as commit `a5f93d7` did.

Known lags to clear first. Two of the three lags the first draft listed are now closed, so they are recorded here as closed rather than dropped. The 27B prose default named by `sim/setup_all.sh` and parts of `sim/README.md` was fixed in revision R2: both files now default to `qwen3:1.7b` to match `llm.py`, with `ROBOT_LLM_MODEL=qwen3.6:27b` as the opt-in. The disagreement about whether pickup exists was closed by `82b2495`: `grasp.py`, the `g:`/`d:` tokens, `execute.py`'s verdict parsing, and `loop.py`'s executable set are all in the tracked tree, so the host and the container no longer carry divergent copies of that capability (Section III-C). Still open: the clarification-reply defect in Section VII-E awaits a fix in `reply()`, when a gated refusal with no prior state lists candidate *action* labels as if they were objects in view.

## IX. Discussion

The proposal's five decisions, assessed against the measurements:

Decision A (waypoints) survived. Standoff poses chosen by the camera model put whole surfaces in one frame, detection runs once per arrival, and the live kitchen turn completed through the tracked bridge. The recorded limit (indistinguishable regions on an undivided floor) was not triggered by this scene, which has physical room dividers.

Decision B (restricted classifier) survived with a qualification. No out-of-vocabulary action was ever returned in 94 frozen-set utterances or in spot checks; every refusal took the form of `ask_clarification` with candidates preserved. (At `35ba50c` some refusals were instead explicit `unsupported` flags on pickup/drop; that route is now unreachable from the shipped vocabulary, since `actions.available` is true for all eight labels - Section III-C.) The qualification concerns accuracy: 73.4% phrasing-only accuracy (Table I) means roughly one utterance in four is misrouted, mostly into `ask_clarification`; a wrong drive is comparatively rare. The inspect/navigate pair scored 70.8% with zero direct swaps; the loss is to abstention and to `chat`/`report`; the pair is rarely confused with itself.

Decision C (eight-action split) survived. The terminal/non-terminal split drives `loop._decide_next` correctly in traced runs, and slots are only trusted for intents that declare them. `pickup`/`drop` recognition is the strongest in the set (91.7% and 75.0% recall; re-run and unchanged for revision R2), and since `82b2495` it is no longer the least useful: both actions execute through `grasp.py`, and a correct `pickup` reaches a verified grasp for a reachable object. The qualification moved from "refused at execution" to "execution-limited": the executor refuses mid-table objects (the apple has no slab-clear stance) and its verified route is a labelled attach lock rather than friction (Section III-C). Recognition accuracy and execution reach are now separate limits, measured separately, and the first is no longer wasted by the second. The first draft of this report said the actions were "the least useful, because both actions are refused at execution in the tracked build"; that clause described `35ba50c` and is superseded.

Decision D (decision/prose separation) survived in structure and partially failed in execution. The separation held: Qwen never selected an action in any traced run, and every prose failure degraded to a template sentence. The failure concerns quality: the live 1.7B reply truncated the summary (Section VII-B), so on present evidence the template, not the model, carried the live turn. An earlier record shows the model can produce the correct sentence for this state shape under a single prefix. The difference between that record and the live truncation is unresolved. Treat it as a defect to reproduce. Prose-model variance is an insufficient explanation for a truncated deterministic template input.

Decision E (statelessness) survived with the qualification recorded in Section II-E. Each scan overwrites the state file for its stop; the loop carries a prior state only when nothing executed, and labels the no-execution case distinctly (`next` values `done` versus `error`). Two simplifications from the proposal did not survive contact with the hardware model and were replaced without changing the decision: the static-only scene (Section III-B) and the single-resident-model assumption (Section VI-B).

What the proposal got wrong, in order of consequence: it assumed stock YOLO-class detection would work on the scene (it returns one wrong box); it drew a grasp step whose physics precondition did not exist; and it drew a second in-turn Laya call where the implementation uses a deterministic follow-up rule. What it got right: the small prose model, the typed-decision restriction, the waypoint reduction, and the state-overwrite rule all survived measurement.

## X. Status at time of writing

TABLE II. COMPONENT STATUS (TRACKED TREE AT HEAD 82B2495; CONTAINER STATE AS NOTED)

| Component | Status | Evidence |
|---|---|---|
| Waypoint navigation + one-frame scan (`room_nav.py`) | Verified | Live kitchen turn in 91.2 s; fresh state with 4 objects (Section VI-H) |
| Colour verification and palette state (`detect.py`, `classify.py`, `state.py`) | Verified | Committed frames verify; grey family reported honestly (Section V-B) |
| Laya resolver and gate (`resolve.py`, `actions.py`, `decide.py`) | Verified, accuracy-limited | 73.4% frozen-set (Table I); gate refusals traced (Fig. 4) |
| Host-container bridge (`execute.py`) | Verified | Live turn end to end; token-only crossing (Fig. 2) |
| Prose lane default (`llm.py`, `qwen3:1.7b`) | Verified with defect | Reversal measured (Section VI-B); live reply truncated (Section VII-B) |
| Template reply fallback (`loop.reply()`) | Verified | Carried the live turn (Section VI-H) |
| Speech in (`stt.py`, faster-whisper) | Verified by file round trip | Exact transcript match (Section VI-E); human mic unverified |
| Speech out (`tts.py`, Piper) | Verified to WAV | Exact round-trip source (Section VI-E); playback path unverified here |
| Gripper controller and URDF | Verified present | Live topic, `r_joint` controller, mimic joint (Section VI-F) |
| Scene physics (10 dynamic models) | Verified | Counts and pose sampling (Section VI-F) |
| YOLO backend (`detector.py`, ultralytics) | Installed; trained model measured 2026-12-31, opt-in and host-only | Stock weights fail on scene (Section VI-D). A trained model: mAP50 1.00 / mAP50-95 0.904 on 16 val frames; grey identity 46/47 vs 0/47 for palette; misses the couch dog (`cushion 0.56`) and doubles the TV stand. Weights gitignored; container has no ultralytics, so the backend refuses there |
| Dataset generator (`gen_dataset.py`) | Ran 2026-12-31 | 76 frames, 12 classes, 60 train / 16 val (per-object 20, seed 0); labels projected from `scene.py` at Gazebo-confirmed poses |
| Grasp executor (`grasp.py`, tracked, 636 lines) | Verified with limits | Live: cup grasp `ok=True, method='attach'`, `r_joint` 0.03, offset held after an arm move (README log quoted in Section III-C). Limits, both measured in code: friction does not hold tabletop objects at the reachable pose, so attach lock is the verified route, and `required_stance` refuses the apple (mid-table, "no slab-clear stance", Section VI-H). Tests: `test_grasp.py` 7/7 (friction, attach lock, no-stance, gripper-never-opens, unknown object, drop) |
| `pickup`/`drop` execution in tracked loop | Verified with limits | `_EXECUTABLE` includes both (loop.py line 67); `to_command` yields `g:x`/`d:x` (actions.py lines 235-239); `_parse_grasp` + stamping (execute.py lines 414, 525-538); `room_nav.dispatch` `g:`/`d:` (lines 355-371). Tests: `test_loop.py::test_grab_the_apple_executes_and_reports_verified_grasp` (asserts `command == 'g:apple'` and `'picked up the apple'` in the reply), `::test_drop_executes_and_reports_release`, `::test_failed_grasp_is_reported_as_failure_never_success`; `test_execute.py` grasp-token tests. Limit: the grasp leg itself is mock-tested on the host and was demonstrated live for a cup only; no host run of the full loop calling `execute.run` with a `g:` token is recorded, so the loop-level claim rests on mocks while the executor-level claim rests on the live cup log |
| Clarification reply with empty state | Outstanding defect | Section VII-E |
| Physical JetRover hardware run | Outstanding | No hardware evidence in this report |

## XI. Conclusion

The proposal's architecture is recognizable in the running system, and its two most consequential modeling choices (waypoint reduction of navigation, typed classification over an enumerated vocabulary) survived measurement. Three findings should direct the next work.

Detection needs trained weights, because stock models return one wrong box on the scene's frames and the colour lane merges three of four kitchen objects into one family.

Grasping is closed as a question of wiring and open as a question of reach. The first draft's second finding - that the executor had to be reviewed into the tracked tree or removed, because the loop and the container disagreed about whether pickup existed - no longer applies: `82b2495` landed the executor, the tokens, the verdict parsing, and the executable set, and `test_loop.py`/`test_execute.py`/`test_grasp.py` pin the behaviour. The live remaining problem is narrower and harder: the arm cannot reach a mid-table object from any base pose that keeps the robot off the slab, and friction does not hold an object at the only pose that reaches reliably, so the verified route is a labelled attach lock. That means the solver, not the plumbing, is what limits pickup now - a reach or slab-clearance change in `required_stance`'s inputs, or a physics-side `DetachableJoint` in SDF (Section III-C), would move the capability, and until one of them does, "grab the apple" is a measured refusal rather than a missing feature. A successor should also run the one measurement this report lacks: the full loop calling `execute.run` with a `g:` token on live hardware, since the loop-level grasp tests are mock-level and the executor-level evidence is the live cup log.

Prose needs the template treated as the primary reply path until the truncation defect in Section VII-B is reproduced and closed, because the live turn was carried by the fallback.

The numbers in Section VI are the baseline against which each of those fixes should be judged.

## References

[1] Project plan/proposal for Not-Dumb Robot, Docs/Proposal.md, this repository, 2026.

[2] N. Kishor, "laya," GitHub repository. [Online]. Available: https://github.com/NandhaKishorM/laya

[3] Convai Innovations, "laya-demo" space (action schema reference). [Online]. Available: https://huggingface.co/spaces/convaiinnovations/laya-demo

[4] Ultralytics, "YOLO26 documentation." [Online]. Available: https://docs.ultralytics.com/models/yolo26

[5] T.9080 et al., "WhisperRT-Streaming: causal streaming adaptation of OpenAI Whisper." [Online]. Available: https://github.com/tomer9080/WhisperRT-Streaming

[6] D. Palash, "VoiceStudio." [Online]. Available: https://github.com/debpalash/VoiceStudio

[7] SYSTRAN, "faster-whisper" (CTranslate2-based Whisper inference). [Online]. Available: https://github.com/SYSTRAN/faster-whisper

[8] R. Rhasspy, "Piper voices (en_US-lessac-medium)." [Online]. Available: https://huggingface.co/rhasspy/piper-voices

[9] Ollama, "qwen3 model library." [Online]. Available: https://ollama.com/library/qwen3

[10] OpenAI, "Whisper: robust speech recognition via large-scale weak supervision." [Online]. Available: https://github.com/openai/whisper
