# Not-Dumb Robot: proposal decisions, measured outcomes, and defects found by running the system

IEEE structure in Markdown. This document uses IEEE report structure (abstract, index terms, numbered sections, numbered references) in Markdown syntax. It is not IEEEtran typeset output.

## Abstract

This report compares the Not-Dumb Robot proposal [1] against the implemented system in simulation and records what survived measurement. The implemented system drives a JetRover model in Gazebo Fortress through waypoint stops, verifies one camera frame per stop against expected contents, resolves user sentences with the Laya typed-decision encoder over a fixed eight-action vocabulary, and words replies with a small local language model or a deterministic template. Three worked examples from the proposal were replayed against the implementation. Example 1 resolves as proposed when a kitchen state is present and was verified by a live drive to the kitchen. Example 2 reaches clarification, but fires more often than the proposal assumed because the colour detector reports grey objects as an indistinguishable family. Example 3 does not hold yet: the resolver selects pickup correctly and the host loop refuses it because no grasp executor is wired into the tracked path. Measurements in this report were re-run on the host used for development (RTX 4090, 24 GB) on 2026-12-16. Where a re-run differs from an earlier recorded figure, the measured figure is used and the difference is stated. The tracked test suite passed 219 tests with 4 skips. The resolver scored 69 of 94 (73.4%) on a frozen phrasing-only intent set.

## Index Terms

Decision model, Gazebo Fortress, JetRover, Laya, ROS 2, typed classification, waypoint navigation, YOLO

## I. Introduction

Docs/Proposal.md [1] proposes a robot that accepts spoken commands, chooses a next action with a decision model, drives to a named place, checks what its camera sees, and reports back in words. The proposal names five components: Whisper for speech input, Laya for decisions, Qwen for prose, YOLO for object detection, and a text-to-speech engine for spoken replies. It also names a stretch goal, a pickup system built on the JetRover arm and gripper.

This report answers one question for the next engineer: which of the proposal's decisions still hold, and which parts of the running system differ from the proposal's drawing. It is written as a technical report. Negative results are included with the same weight as positive ones, because several of them change what a successor should build next.

Scope is simulation only. No run on physical JetRover hardware is reported here. Microphone capture of a human speaker is also unverified; the speech-in path was verified with a generated WAV file (Section VI). Section V replays the proposal's three worked examples verbatim and then against the implemented system. Section VI collects the measurements. Section VII collects defects that only appeared when the full pipeline ran. Section IX is a one-table status summary.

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

YOLO is installed (`ultralytics` 8.4.239, stock `yolo26n.pt`, 5.3 MB, at `sim/nav/yolo26n.pt` in this tree) and wired behind a backend flag in `sim/nav/detector.py`. It is not the lane that produces state. State comes from palette segmentation over flat-shaded sim colours (`sim/nav/classify.py`), and the navigation path verifies each frame against the waypoint's expected list (`sim/nav/detect.py`), projecting known world positions into the image and scoring colour agreement in a local window. The reason is measured in Section VI: stock COCO weights return one wrong detection on the kitchen frame. A trained model remains the plan for real textures. `sim/nav/gen_dataset.py` teleports the robot to exact poses, confirms the pose from Gazebo (never from wheel odometry, which does not register teleports), and projects labels from the world file, producing Ultralytics-format data. No trained weights existed at the time of writing, so YOLO is classified as installed but not delivered in Section IX.

### B. The scene physics changed after the snapshot the brief describes

At the snapshot that preceded commit `401b639`, all 25 scene models were `<static>true</static>` with zero `<inertial>` blocks (verified in git history for this report). A static body has infinite mass in Gazebo, so no gripper controller can lift one. Commit `401b639` made the ten loose detection targets dynamic with explicit masses and inertias (fork 0.04 kg to toolbox 1.2 kg) and friction coefficients of 0.8, leaving walls, floors, and furniture static. The world file at HEAD contains 15 static and 10 dynamic models; earlier `grep -c` counts of 16 and 11 include two `<static>` strings inside the file's header comment. Physics is now a precondition for grasping, not a blocker. No executor was wired into the tracked path by that change.

### C. A container-only grasp executor exists and is not wired into the loop

The running container's checkout (`/root/ros2_ws/src/robot_gazebo/nav/`) contains `grasp.py` (509 lines) and a `room_nav.py` that accepts `g:<object>` and `d:<object>` tokens, plus an `actions.py` that marks `pickup` and `drop` executable and maps them to those tokens. None of this is in the tracked host tree at HEAD (`35ba50c`): the host `sim/nav/actions.py` still marks both actions `capability='none'`, `execute.py` refuses them before any token is built, and `loop.py` excludes them from its executable set. This report treats the container copy as in-progress work that has not been reviewed into the repository. Evidence for that status is in Section VI: the executor opens the gripper and verifies what it did, one recorded run reported a verified attach for a cup, and a fresh run against the apple refused on stance. Wiring it into `execute.py` and `loop.py` and re-testing is outstanding work, not a completed feature.

### D. The prose model was enlarged, measured, and reversed

The proposal names a small Qwen model (1.7B class) [1]. The implementation first defaulted to `qwen3.6:27b` because it was already resident on the host, then reversed that default in commit `35f5cdb` after measurement. Section VI gives the re-measured figures. The tracked default in `sim/nav/llm.py` is `qwen3:1.7b`, overridable by `ROBOT_LLM_MODEL`. One documentation lag follows from the reversal: `sim/setup_all.sh` and parts of `sim/README.md` still name the 27B model as the lane default. The code default is the 1.7B model.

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
        GRIP["/gripper_controller/joint_trajectory (r_joint) - container grasp.py only, unwired"]
        EXEC2(["execute.py reads state JSON back"])
        RN --> GZ
        GZ -->|"camera frame"| RN
        RN -->|"state_*.json"| EXEC2
        EXEC -. "token 1/2/3 via docker exec" .-> RN
        GRIP -. "no host caller at HEAD" .-> RN
    end
    EXEC2 -->|"fresh state JSON"| LAYA
```

Fig. 2. Implemented architecture. Solid arrows are live calls in the tracked path. Dotted arrows mark the container-only grasp path, which has no host caller at HEAD. Audio lanes run as subprocesses into per-lane venvs; they produce text and voice only.

Two properties of Fig. 2 deserve emphasis because later sections rely on them. First, the executor boundary is narrow by construction: `loop.step()` calls `execute.run(resolved)`, which returns a state dict or `None`. A `None` result means "no fresh state", and the loop reports an error instead of reusing the prior state as if it were new. Second, the prose lane sits off the decision path. `loop.reply()` asks `llm.py` to word the state's summary; if the lane returns `None` for any reason (disabled, unreachable, timeout, malformed reply), a deterministic template over the state's own fields produces the sentence instead. The template is load-bearing, as Section VII shows.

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

Fig. 3. Action vocabulary (`sim/nav/actions.py`). In the tracked host build, `pickup` and `drop` carry `capability='none'` and are refused after selection; inspect and navigate execute through `execute.py`.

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
    D -->|"no"| E{"executor exists?"}
    E -->|"no: pickup/drop at HEAD"| REF["refused: unsupported=True<br/>intent + object kept"]
    E -->|"yes"| OK["execute via token<br/>1/2/3"]
    E -->|"terminal intent"| OK
```

Fig. 4. Gating decision in `resolve.py` (`MIN_MARGIN = 0.10`). The margin gate and the route gate both lead to `ask_clarification` with candidates preserved. Section VII reports the run where this gate produced the measured failures.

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

Replay. With the kitchen state supplied, the resolver selects `pickup` directly at confidence 0.9567 with margin 0.9218, and the object slot resolves to `apple`. The decision is then refused as unsupported (no executor in the tracked stack), and `reply()` states the refusal. The proposal's inspect-then-clarify shape is reachable in this stack through the loop's next-decision rule: after an inspect or navigate execution that returns more than one object, `loop._decide_next` returns `ask_clarification`, and the template reply asks which candidate was meant. In the live Example 1 run, that rule fired and produced the clarification question. The caveat is detector ambiguity. The colour classifier reports the three grey table items as the family `cup|fork|plate` because their rendered greys sit within 25 LAB of one another (measured pairwise LAB distances: cup-plate 22.0, cup-fork 23.2; the family joins all three). Three of the four kitchen objects therefore arrive with a three-member `possible` list, and only the apple is individually labelled. Clarification in this stack thus fires more often than the proposal imagined, and the honest reason is detector ambiguity, not user ambiguity. The user said something clear enough ("grab what's on the table"); the detector cannot say which grey thing is which.

Where it matches: multiple candidates lead to a clarification question naming the candidates; the loop does not guess among them.

Where it diverges: the first resolution is `pickup` (refused), not `inspect`; the clarification, when it fires, is driven by loop policy after a scan and by grey-family ambiguity in the state; the object list is ambiguous at the detector level; and the proposal's two-object state `[apple, cup]` understates the real four-object scene.

```mermaid
sequenceDiagram
    participant U as User
    participant L as loop.py and resolve.py, Laya
    participant E as execute.py
    participant R as room_nav.py (container)
    participant S as state_*.json
    U->>L: Grab what's on the table
    L-->>E: pickup object=apple, conf 0.9567, margin 0.9218
    Note over L: refused at HEAD: unsupported=True, no executor
    L-->>U: refusal sentence, template reply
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

Replay. The resolver selects `pickup` with `object=apple` at confidence 0.9722 (measured range across phrasing and state conditions: 0.8883 to 0.9804), margin 0.9529, route `auto`. The decision is then refused: `unsupported=True` with reason "pickup is in the vocabulary, but no executor in this stack; the robot must say so, not try". Nothing is executed. `loop.reply()` returns "I cannot pick up the apple yet - there is no executor for pickup in this stack." The proposal draws "Robot -> grasp complete" and a report of success. That pipeline does not exist in the tracked path, and this report does not draw it as if it did.

History matters here, stated plainly. At the snapshot preceding commit `401b639`, all 25 scene models were static with no inertial properties, so no grasp was physically possible regardless of software. The objects have since been made dynamic (Section III). A grasp executor now exists in the container checkout only (`grasp.py`, Section III-C): it drives `/gripper_controller/joint_trajectory` over `r_joint`, waits until reached, tries a friction lift first, falls back to a labelled attach lock, and verifies from the object's live pose. In a fresh run against the apple during this report, it opened the gripper fully (r_joint 1.57) and then refused: "no slab-clear stance reaches apple". One earlier recorded run in the container logs reported a verified attach for a cup. Neither result is wired into `execute.py` or `loop.py` at HEAD, and the host `actions.py` still refuses the action before any token is built. The executor was still in progress at the time of writing.

Where it matches: the environment is correctly not required; the object is correctly identified; the refusal is explicit and worded for the user.

Where it diverges: there is no grasp, no lift, and no success report. The proposal's final three steps (grasp complete, report, "I picked up the apple.") have no counterpart in the tracked implementation.

Verdict: DOES NOT HOLD YET.

```mermaid
sequenceDiagram
    participant U as User
    participant L as loop.py and resolve.py, Laya
    participant E as execute.py, tracked
    participant G as grasp.py, container only, unwired
    U->>L: Grab the apple
    L-->>E: pickup object=apple, conf 0.9722, margin 0.9529
    Note over E: refused at HEAD: unsupported=True, nothing executed
    E-->>L: None, no executor in this stack
    L-->>U: I cannot pick up the apple yet...
    Note over G: container-only: gripper opens, stance check refuses apple
    G-->>U: no host caller, result never reaches loop.py
```

Fig. 7. Example 3 against the implemented components. The container executor exists, but no tracked host code calls it, so its verdict cannot reach the user.

## VI. Measured evidence

All measurements below were taken on 2026-12-16 on the development host (RTX 4090, 24564 MiB) unless a recorded date is stated. Temperatures and clocks were not controlled; figures are single-host observations, not benchmarks.

### A. Laya decision latency and intent results

The English encoder checkpoint contains 421,293,827 parameters (421M), counted from the loaded model during this report. Per-decision latency in a loaded process: GPU warm median 0.012 s by direct `predict` timing (15 calls) and 0.014 s through `resolve()` (15 calls); the first GPU call in a process measured 0.260 s including warm-up. CPU median 0.508 s over 7 calls (range 0.495-0.756 s). These figures replace an earlier recorded range of 0.224-0.239 s per GPU decision; the difference is conditions (loaded-process warm timing here, against recorded per-decision timings that included different overhead). The checkpoint also emits a runtime warning that one temperature entry is outside its valid range and is clamped, with advice to treat affected confidences as uncalibrated. Confidence values in this report are therefore reported as measured probabilities, not as calibrated probabilities.

Intent spot checks (state supplied unless noted): "what's cooking?" -> `inspect`, room `kitchen`, token `2`, confidence 0.9111, margin 0.8617. "what do you see" -> `report`, confidence 0.8234. "grab the apple" -> `pickup`, object `apple`, confidence 0.8883, refused as unsupported. Full frozen-set accuracy is in Table I.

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

Overall accuracy: 73.4% (69/94). Route was `auto` for 94 of 94; predicted `ask_clarification` was 13.8% (13/94), none of them via the route gate. Room slot on utterances naming a room: 70.0% (14/20), wrong room 0/20, no room returned 6/20. Inspect-vs-navigate pair: 70.8% (17/24), with zero direct swaps in either direction. Emergency stop words (model not consulted) account for 75.0% (9/12) of gold stops. Two readings matter. First, `pickup` and `drop` accuracy is recognition only: both are refused at execution, so a correct `pickup` classification still moves nothing. Second, the earlier run of this same frozen set scored 54.3% (51/94) before commit `a5f93d7` retuned the action descriptions; the set itself was not edited. Section VII uses that pair of numbers.

TABLE I. FROZEN-SET INTENT ACCURACY AT HEAD (STATE=NONE, N=94)

### D. Stock YOLO on the committed kitchen frame

`ultralytics` 8.4.239 with stock `yolo26n.pt` (80 COCO classes, 5.3 MB) on `sim/captures/nav_scan_kitchen.png` (cup, plate, apple, fork) at the default confidence threshold 0.25 returns exactly one detection: "sports ball" at 0.70 on both CPU and CUDA. At threshold 0.10 a second detection appears ("cup" at 0.156); at 0.05 the output is unchanged. An earlier recorded figure of "sports ball 0.51" does not reproduce; the class and the count reproduce, the confidence moved from 0.51 to 0.70. Detection is installed but not delivered. It needs training on sim-generated data: `gen_dataset.py` teleports the robot to exact poses and projects labels from the world file (`scene.py`, cross-checked against the SDF by `test_state.py`). No trained weights existed at the time of writing.

### E. Speech round trip

Piper (`piper-tts` 1.9.1, voice `en_US-lessac-medium`, 63,201,294 bytes on disk in `/tmp/piper_voices/`) synthesized "I can see a cup, a plate, an apple and a fork in the kitchen." to a 156 KB WAV. `faster-whisper` 1.2.1 (`base.en`, CPU/int8, CTranslate2 4.9.3, `av` 16.1.0) transcribed it back exactly (string equality verified). One pin is load-bearing: `faster-whisper` 1.2.1 with `av` 19.1.0 installs cleanly and fails at runtime with `TypeError: open() got an unexpected keyword argument 'metadata_errors'`; `av<17` is pinned in `sim/setup_all.sh` for that reason. The microphone recording path (`--voice`) is unverified on human speech (Section VI-H).

### F. Gripper hardware presence and scene physics counts

In the running container: `/gripper_controller/joint_trajectory` is a live topic (`trajectory_msgs/msg/JointTrajectory`, subscription count 1). The `gripper_controller` is a `joint_trajectory_controller/JointTrajectoryController` over the single joint `r_joint` (position command; position and velocity state), per `ros2_controllers.yaml` in the container workspace. The URDF (`gripper.urdf.xacro`) defines `r_joint` and `l_joint` as revolute joints with limits +/-1.57 rad, and `l_joint` carries a `<mimic joint="r_joint" multiplier="-1">`. A `/joint_states` sample during this report read `r_joint` at 6.2e-07 (closed). The hardware was always present; the blocker was physics, and the physics blocker was removed in Section III-B.

Scene counts at HEAD, parsed from `sim/worlds/home_3areas.sdf`: 25 models, 15 static, 10 dynamic, 10 `<inertial>` blocks (one per dynamic model). Before commit `401b639`: 25 static, 0 dynamic, 0 inertial blocks (git history). Two caveats on raw `grep -c` figures: the header comment contains the strings `<static>true</static>` and `<static>false</static>`, which inflate naive counts to 16 and 11; and the file is not well-formed XML for a strict parser (`--` inside a comment at line 364), which is why the counts here come from model-aware parsing, verified against the named model list. The container workspace copy of the world file is byte-identical to the host file (md5 `6339f240ee5ff169e88c1c16da90a766` for both).

### G. Test suite

Host run at HEAD (`.venv` python, pytest 9.2.0): 208 passed, 4 skipped, 108 subtests passed, excluding `test_room_nav_stdin.py`, which fails collection on the host with `ModuleNotFoundError: No module named 'rclpy'`. That file was copied into the container and run there with ROS sourced: 11 passed. Combined total: 219 passed, 4 skipped. The four skips are: two opt-in live tests (`ROBOT_AUDIO_LIVE`, `ROBOT_LLM_LIVE`), one cv2-present fallback test that cannot exercise its path when OpenCV is installed (Section VII), and one test requiring `rclpy`. An earlier recorded figure of 203 passed and 4 skipped predates the commits that added the current tests; the skip count agrees, the pass count moved.

### H. Live loop verification

One live turn was run during this report through the tracked path (`loop.step` with the real `execute.py` bridge, kitchen state supplied): resolution `inspect`/`kitchen`/token `2` at confidence 0.9231, margin 0.8803; drive and scan completed in 91.2 s total turn time; fresh state returned 4 objects with `missing=[]`; `next` was `ask_clarification`. The template reply was correct and complete. The Qwen-lane reply in the same run truncated the state's summary after the third item and dropped the location phrase (full defect in Section VII). Separately, the container-only grasp executor was run once against the apple: gripper reached `r_joint` 1.57 (open), then returned `ok=False` with reason "no slab-clear stance reaches apple at (-4.62, -0.14, 0.325)". The pose topic `/world/robot_world/dynamic_pose/info` was also sampled independently: all ten dynamic models read back at their `scene.py` poses in that sample. The camera topic measured approximately 60 Hz in the container during this report (two headless Gazebo instances were running concurrently, which Section VII returns to).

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

First, one GPU serves five lanes. Laya, Qwen, YOLO training or inference, the simulator renderer, and dataset generation all contend for the RTX 4090's 24 GB. The 27B prose model alone leaves under 1 GB free (Section VI-B). Sequence GPU work explicitly: stop the prose model before CUDA detection or training, or keep detection on CPU while Qwen is resident. `sim/setup_all.sh` encodes this rule by never running CUDA inference in its checks.

Second, the world permits one writer (Section VII-C). Dataset generation teleports the robot; grasp stance placement teleports the robot; a live loop turn drives it. Running any two concurrently produces correctly-labelled-looking frames of the wrong place. Hold a lock around a single sim session, and record the measured pose with every frame.

Third, descriptions are code. The action descriptions in `actions.py` are the classifier's decision surface (Section VII-D). Retuning them moved frozen-set accuracy by 18 points with the dataset untouched. Any future edit to a description should be followed by a frozen-set run and the real-agent test, and the numbers recorded next to the change, as commit `a5f93d7` did.

Known lags to clear first: `sim/setup_all.sh` and parts of `sim/README.md` still describe the 27B prose default that `llm.py` reversed; the container checkout carries an unwired `grasp.py` branch of `actions.py` and `room_nav.py` that must either be reviewed into the tracked tree (with `execute.py` parsing its verdict line) or removed, because the two copies now disagree on whether pickup is executable; and the clarification-reply defect in Section VII-E awaits a fix in `reply()`.

## IX. Discussion

The proposal's five decisions, assessed against the measurements:

Decision A (waypoints) survived. Standoff poses chosen by the camera model put whole surfaces in one frame, detection runs once per arrival, and the live kitchen turn completed through the tracked bridge. The recorded limit (indistinguishable regions on an undivided floor) was not triggered by this scene, which has physical room dividers.

Decision B (restricted classifier) survived with a qualification. No out-of-vocabulary action was ever returned in 94 frozen-set utterances or in spot checks; refusals took the form of clarification or explicit unsupported flags. The qualification concerns accuracy: 73.4% phrasing-only accuracy (Table I) means roughly one utterance in four is misrouted, mostly into `ask_clarification`; a wrong drive is comparatively rare. The inspect/navigate pair scored 70.8% with zero direct swaps; the loss is to abstention and to `chat`/`report`; the pair is rarely confused with itself.

Decision C (eight-action split) survived. The terminal/non-terminal split drives `loop._decide_next` correctly in traced runs, and slots are only trusted for intents that declare them. `pickup`/`drop` recognition is the strongest in the set (91.7% and 75.0% recall) and the least useful, because both actions are refused at execution in the tracked build.

Decision D (decision/prose separation) survived in structure and partially failed in execution. The separation held: Qwen never selected an action in any traced run, and every prose failure degraded to a template sentence. The failure concerns quality: the live 1.7B reply truncated the summary (Section VII-B), so on present evidence the template, not the model, carried the live turn. An earlier record shows the model can produce the correct sentence for this state shape under a single prefix. The difference between that record and the live truncation is unresolved. Treat it as a defect to reproduce. Prose-model variance is an insufficient explanation for a truncated deterministic template input.

Decision E (statelessness) survived with the qualification recorded in Section II-E. Each scan overwrites the state file for its stop; the loop carries a prior state only when nothing executed, and labels the no-execution case distinctly (`next` values `done` versus `error`). Two simplifications from the proposal did not survive contact with the hardware model and were replaced without changing the decision: the static-only scene (Section III-B) and the single-resident-model assumption (Section VI-B).

What the proposal got wrong, in order of consequence: it assumed stock YOLO-class detection would work on the scene (it returns one wrong box); it drew a grasp step whose physics precondition did not exist; and it drew a second in-turn Laya call where the implementation uses a deterministic follow-up rule. What it got right: the small prose model, the typed-decision restriction, the waypoint reduction, and the state-overwrite rule all survived measurement.

## X. Status at time of writing

TABLE II. COMPONENT STATUS (TRACKED TREE AT HEAD 35BA50C, PLUS CONTAINER STATE AS NOTED)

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
| YOLO backend (`detector.py`, ultralytics) | Installed but not delivered | Stock weights fail on scene (Section VI-D); no trained weights |
| Dataset generator (`gen_dataset.py`) | Implemented, training outstanding | Teleport-and-project code exists; no trained model produced |
| Grasp executor (`grasp.py`, container only) | Outstanding (unwired) | Opens gripper, refuses apple stance; no host caller (Sections III-C, VI-H) |
| `pickup`/`drop` execution in tracked loop | Outstanding | Refused as unsupported (Section V-C) |
| Clarification reply with empty state | Outstanding defect | Section VII-E |
| Physical JetRover hardware run | Outstanding | No hardware evidence in this report |

## XI. Conclusion

The proposal's architecture is recognizable in the running system, and its two most consequential modeling choices (waypoint reduction of navigation, typed classification over an enumerated vocabulary) survived measurement. Three findings should direct the next work. Detection needs trained weights, because stock models return one wrong box on the scene's frames and the colour lane merges three of four kitchen objects into one family. Grasping needs the container executor reviewed into the tracked tree and wired through `execute.py`, or removed, because the tracked loop and the container now disagree about whether pickup exists. And prose needs the template treated as the primary reply path until the truncation defect in Section VII-B is reproduced and closed, because the live turn was carried by the fallback. The numbers in Section VI are the baseline against which each of those fixes should be judged.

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
