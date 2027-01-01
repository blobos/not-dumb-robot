# Three-area home scene for JetRover

A Gazebo Fortress world for the JetRover mecanum base, with three connected
rooms and placeholder objects the robot camera can see.

```
+-----------+  +-----------+  +-------------+
|  KITCHEN  |  | HOME/BASE |  | LIVING ROOM |
|  x -6..-2 |  |  x -2..2  |  |   x 2..6    |
+-----------+  +-----------+  +-------------+
  [2] dining table      [1] console      [3] couch: remote cushion dog
      cup plate apple                       blanket
      fork                              [3] tv on stand
```

`[1] [2] [3]` are the navigation stops. See
[Navigation](#navigation-drive-to-a-room-and-scan-it).

The kitchen area is the one with the dining table in it: `dining_table` at
x = -4.6, with the four objects (cup, plate, apple, fork) on top. The table is
furniture *inside* the kitchen, not a room of its own, so the navigable stop is
called **`kitchen`** (token `2`). There is no `dining room` stop, and
`actions.ROOM_SLOTS` is `('base', 'kitchen', 'living')`, so a request that
says "dining room" does not fill the room slot.

## Quick start

```bash
./sim/run.sh            # terminal 1: opens Gazebo, takes ~1 minute
./sim/drive.sh          # terminal 2: keyboard control, then Ctrl-C to stop
./sim/drive.sh snap     # terminal 3: photograph what the camera sees, label it
```

That is all you need. `run.sh` installs the scene into the container, launches
it, raises the Gazebo window and points the GUI camera at the robot, so the
robot is in frame as soon as the world loads.

### One-command demo

With the sim already up, `./sim/demo.sh` walks every lane in seven stages and
pauses for human input at each one: **[Enter]** runs the stage, **[s]** skips it
and carries on (printing `[SKIP] 4/7 — <stage>` instead of running anything from
it; the closing summary lists what was skipped), **[q]** quits the demo, a
**digit 1-7** jumps to that step now (`[JUMP] step A -> step B`, then the
target's banner; jumping backwards re-runs the target on purpose), **[?]** or
**[l]** lists the seven titles, and **[f]** runs the optional flash pair.
Ctrl-C while a step is already running cancels **that step only** —
`[CANCELLED] n/7 — <stage>`, no `[PASS]`, and the demo goes on to the next step
(each stage command runs in its own process group, `run_step`/`set -m` in
`demo.sh`). Ctrl-C at a prompt stops the demo (exit 130).
`./sim/demo.sh --verify` runs the same stages without pauses and asserts each
expected output, exiting non-zero on the first miss; it never prompts, never
skips and never cancels. The stages cover preflight and camera geometry, an
ad-hoc snapshot with custom palette labels (plus the honest YOLO "unavailable"
gate), waypoint navigation and scans, the closed loop's clarification/chat/
inspect/stop turns, a two-turn REPL that navigates and reports, and a Piper →
Whisper round trip. The live-microphone stage only runs interactively; it is
skipped under `--verify`, since it needs a person speaking.

**No grasping, no teleport.** The old pickup/drop turns are gone: grasping is
the one thing here that moves the robot with `set_pose` (the base is teleported
to the grasp stance, `grasp.py:236`, and the attach lock re-poses the object on
every arm move) and friction does not hold objects on this stack (see the Grasp
section below). `grasp.py` and its tests are untouched; it is just not
demonstrated. **Flash is not a stage any more** either — it moved to the `f`
prompt key (still `sim/nav/flash.py`, `drive.sh nav f`), because the honest
result is that the sim flash does not reach pixels (see the Flash section).
A run is now **14 `[PASS]` lines** under `--verify` (was 18).

`Docs/Demo-Walkthrough.md` is the presenter's script for that demo: what to say
at each stage, the output to expect, verified example sentences for free-form
questions, and the failures worth knowing about.

**If you see no window**, the launch probably worked. GNOME opens windows from
background processes behind everything else. `run.sh` raises it for you. If it
is still hidden, run `python3 sim/raise_window.py`, or pick "Gazebo" from the
window switcher (`Super`+`Tab`).

See [Running it](#running-it) for the details.

## Host setup: every proposal component, reproducibly

The sim above is only one piece. `Docs/Proposal.md` also wants Laya (decision),
Qwen via ollama (prose), YOLO (vision), Whisper (speech-to-text) and Piper
(text-to-speech) on the PC beside the robot. All of it is installed and
verified by one script, in the same pattern as `setup_laya.sh` (idempotent
`uv` venvs, a real check per lane, a "done. Try:" epilogue):

```bash
./sim/setup_all.sh              # every lane, with downloads
./sim/setup_all.sh --cpu        # CPU-only torch builds (laya, vision)
./sim/setup_all.sh --no-model   # skip checkpoint/weight/voice downloads
./sim/setup_all.sh --skip vision,tts   # skip named lane(s)
```

Each lane is separate on purpose, so dependency churn in one (ultralytics'
torch, cTranslate2, piper's onnxruntime) cannot destabilise the working Laya
environment:

| venv | holds | why separate |
|---|---|---|
| `.venv` | laya 0.6.0 + torch + cv2 (owned by `setup_laya.sh`; `setup_all.sh` delegates to it) | the decision lane must not break when vision/audio churn |
| `.venv-vision` | ultralytics 8.4.239 + torch cu129 | its torch/nvidia-* stack is the heaviest churn risk |
| `.venv-audio` | faster-whisper 1.2.1 + ctranslate2 4.9.3, `av<17` pinned | cTranslate2 is self-contained; keeps PyTorch out of the audio lane |
| `.venv-tts` | piper-tts 1.9.1 | onnxruntime-only; nothing else needs it |
| *(no venv)* | ollama serving `qwen3:1.7b` (system service) | verified only — the script never pulls models; run `ollama pull qwen3:1.7b` yourself if absent |

Downloads land in gitignored repo paths, not `/tmp` or the CWD: stock YOLO
weights (~5 MB) in `sim/weights/yolo26n.pt` (the script `chdir`s there before
`YOLO(...)`, because ultralytics downloads into the CWD), and the piper voice
`en_US-lessac-medium` (~63 MB, `.onnx` + `.onnx.json`) in `sim/voices/piper/`.
Verified by hand and now by the script: piper synthesises a sentence, whisper
transcribes it back, non-empty (`base.en`, CPU/int8). piper-tts 1.9.1 warns
`DeprecationWarning: The 'piper' package was renamed to 'piper_tts'` (seen on
`import piper`); the script uses `from piper_tts import PiperVoice`.

**Two honest limits the install does not fix:**

* **Stock weights do not detect this scene.** Installing ultralytics only
  proves the lane loads (`yolo26n.pt` constructs, 80 COCO classes). On
  `sim/captures/nav_scan_kitchen.png` stock `yolo26n.pt` at `conf=0.25`
  reports exactly one detection, "sports ball 0.70" (re-measured 2026-12-31;
  an earlier "0.51" no longer reproduces), and nothing else — flat-shaded
  primitives are not COCO. A model *trained* on sim data fixes this; one now
  exists and was measured (see [Real object
  detection](#real-object-detection-yolo)).
* **The lanes compete for the one GPU.** The lane default is `qwen3:1.7b`
  (`llm.MODEL`, reversed from the 27b in commit `35f5cdb`), small enough to
  co-exist. The opt-in `qwen3.6:27b` is not: with it resident it holds
  ~22 GB of the RTX 4090's 24 GB, and a YOLO CUDA run then fails with
  `CUDA error: CUBLAS_STATUS_ALLOC_FAILED` (`device='cpu'` succeeds). So
  `setup_all.sh` never runs CUDA inference (vision only constructs the
  model; whisper is CPU/int8). Sequence GPU work: `ollama stop
  qwen3.6:27b` before CUDA detection/training, or keep detection on CPU
  while Qwen is resident.

One pin worth knowing before you "upgrade" anything: faster-whisper 1.2.1
with `av` 19.1.0 installs cleanly but fails at runtime with
`TypeError: open() got an unexpected keyword argument 'metadata_errors'`;
`av` 16.1.0 works, hence `av<17` in the audio lane (commented in
`setup_all.sh`).

## The height constraint

The camera sits on the end of the arm. Fully extended and pitched up it reaches
**0.569 m** above the floor, and 0.534 m when it is not pitched up. The scene is
built inside a **0.45 m** envelope:

* walls are 0.45 m tall, so the robot sees over them into the next room;
* every piece of furniture tops out at or below 0.45 m;
* every loose object sits on a surface below that.

The furniture looks low and flat because of this. Anything taller would put
objects outside the camera's view or hide them behind their own furniture. Keep
new models under 0.45 m.

0.45 m is the upper bound, not the whole rule. There is a lower bound too. See
[Taking this to the real robot](#taking-this-to-the-real-robot) for the usable
range and why.

## Rooms and objects

Kitchen (x `-6..-2`), base (x `-2..2`), living room (x `2..6`); all rooms span
y `-2..2`. Dividers at x = -2 and x = 2 have 1.8 m doorways on y = 0, wide
enough for the robot to drive through without clipping.

### Kitchen

| Model | Pose (x y z) | Physics | Notes |
|---|---|---|---|
| `dining_table` | -4.6 0 0 | static | top 0.9 x 1.2 m, surface z = 0.28 |
| `chair_a` / `chair_b` | -4.6 ±0.9 0 | static | on the table's long sides, facing in |
| `table_cup` | -4.62 0.42 0.32 | **dynamic · 0.15 kg** | white cylinder |
| `table_plate` | -4.62 0.14 0.29 | **dynamic · 0.25 kg** | white disc |
| `table_apple` | -4.62 -0.14 0.325 | **dynamic · 0.12 kg** | red sphere |
| `table_fork` | -4.62 -0.42 0.2875 | **dynamic · 0.04 kg** | grey bar |

### Living room

| Model | Pose | Physics | Notes |
|---|---|---|---|
| `couch` | 4.5 -1.5 0 | static | seat top z = 0.22, backrest z = 0.34 |
| `couch_remote` | 4.0 -1.45 | **dynamic · 0.08 kg** | black block |
| `couch_cushion` | 4.35 -1.5 | **dynamic · 0.35 kg** | yellow block |
| `couch_dog` | 4.705 -1.45 | **dynamic · 0.30 kg** | brown block (see the dog note below) |
| `couch_blanket` | 5.0 -1.5 | **dynamic · 0.40 kg** | teal flat slab |
| `tv_stand` | 4.5 1.6 0.10 | static | top z = 0.20 |
| `tv` | 4.5 1.6 0.32 | static | dark panel |

The four couch items are the interchangeable set. Swap their poses or colours
freely; they are all plain boxes.

### Dynamic vs static, and the gripper precondition

Ten of the 25 scene models are **dynamic** (`<static>false</static>` with an
explicit `<inertial>` and collision friction): the four kitchen table items,
`console_toolbox`/`console_mug`, and the four couch items — exactly the
detection targets named in `waypoints.py`'s `expect` lists. The other 15
(`ground_plane`, the three floor tiles, `walls`, `dining_table`, both chairs,
`base_station`, `storage_crate`, `base_console`, `base_stool`, `couch`,
`tv_stand`, `tv`) stay static: a dynamic wall or table is a physics disaster
and would break navigation, and none of them is something a gripper should
lift. A static body has infinite mass in Gazebo, so no gripper controller can
ever pick one up no matter what it commands — this split is the physical
precondition for the grasp executor. Attach/detach logic now lives in
`sim/nav/grasp.py` (see [Grasp and drop](#grasp-and-drop-grasp-executor));
`pickup`/`drop` execute through it.

Masses are plausible-for-the-thing values, chosen so the (future) gripper
meets realistic loads but nothing silly: fork 0.04 kg (a steel fork is 20–50 g),
apple 0.12 kg, remote 0.08 kg, cup 0.15 kg, mug 0.20 kg, plate 0.25 kg, dog
0.30 kg, cushion 0.35 kg, blanket 0.40 kg, and the toolbox the heavy one at
1.2 kg. Each diagonal inertia is the analytic solid box/cylinder/sphere value
for its collision geometry at that mass, and each collision carries
`mu = mu2 = 0.8` so a gripper can hold rather than skate. Every dynamic item
spawns *exactly tangent* to its support surface, so on a fresh spawn it
settles in place: verified live, all ten read back at their `scene.py` poses
to 1e-6 m after spawn. (After a drop test they re-seat ~1 mm low from contact
resolution; that is inside detection tolerance and nobody re-spawns over it.)

Two things to know before touching placements:

* **`couch_dog` moved: x 4.72 → 4.705.** Its yawed (0.3 rad) footprint
  overlapped `couch_blanket`'s by 1.4 cm — invisible while both were static,
  a 1.4 cm pop-apart the instant both became dynamic. The 1.5 cm west shift
  clears it with margin and does not reach the cushion; `scene.py` tracks it
  (`test_state.py` cross-checks SDF ↔ `scene.py`). **If you rearrange couch
  items, check footprints pairwise first** — `scene.corners()` plus a
  separation check is all it takes, and interpenetrating free bodies *will*
  jump on spawn.
* **`set_pose` cannot prove "dynamic".** Gazebo's pose service teleports even
  static bodies (`dining_table` accepted a +0.10 m lift). The proof that a
  body is dynamic is gravity acting unaided after the teleport: stream
  `/world/robot_world/dynamic_pose/info` (which by construction only ever
  lists dynamic bodies — the statics above never appear in it) while you
  lift, and the z trace shows free fall back to the surface. Measured on all
  four kitchen items, e.g. the cup from a 0.30 m lift:
  `0.6199, 0.6169, 0.6108, 0.6016, 0.5891, …` settling back at rest height.

Object tops stay within the 0.45 m envelope as before — the tallest dynamic
items are `console_toolbox` (top 0.40 m) and `console_mug` (0.39 m); nothing
was raised, only un-staticed.

### Home / base

| Model | Pose | Physics | Notes |
|---|---|---|---|
| `base_station` | -1.3 1.3 0.12 | static | green charging dock |
| `storage_crate` | -1.3 -1.3 0.14 | static | tan crate |
| `base_console` | 0.6 1.78 0.15 | static | low shelf, top z = 0.30 |
| `console_toolbox` | 0.38 1.78 0.35 | **dynamic · 1.2 kg** | red block on the console |
| `console_mug` | 0.85 1.78 0.345 | **dynamic · 0.20 kg** | yellow cylinder on the console |
| `base_stool` | -0.5 1.1 0.20 | static | blue cylinder |

## Running it

Two scripts, two terminals. `run.sh` installs the scene into the container
first (`install.sh`) and then launches it.

```bash
# terminal 1 - starts Gazebo in a window, leave it running
./sim/run.sh

# terminal 2 - drive with the keyboard (i forward, , back, j/l turn, k stop)
./sim/drive.sh
```

Wait for the robot to appear (about a minute). `run.sh` raises the Gazebo
window when it appears and aims the GUI camera at the robot, so the robot stays
in frame while you drive. `./sim/drive.sh` is stock `teleop_twist_keyboard`,
remapped to `/controller/cmd_vel`. Hold Shift for `I J K L` to strafe; this base
is mecanum, so it slides sideways without turning. Run `./sim/drive.sh nav`
instead for the room menu (`1` base, `2` kitchen, `3` living room, `s` scan,
`q` quit).

`drive.sh` needs an interactive terminal for the keyboard mode, because the
teleop node reads raw keystrokes. Run it directly in a terminal window rather
than from a script or pipe. `./sim/drive.sh nav` has no such restriction.

If the Gazebo window does not open, pass `gui:=false` to `run.sh`. Everything
else (topics, camera, navigation) still works without a window.

Under the hood `run.sh` is `install.sh` plus:

```bash
docker exec -it jetrover_humble_dev bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
export MACHINE_TYPE=JetRover_Mecanum LIDAR_TYPE=A1 DEPTH_CAMERA_TYPE=Dabai
export DISPLAY=:1 QT_X11_NO_MITSHM=1
ros2 launch robot_gazebo home_3areas.launch.py
```

`run.sh` also runs `xhost +si:localuser:root` first. The container runs as root
but talks to your desktop X server, which otherwise refuses it with
`qt.qpa.xcb: could not connect to display`, and the GUI dies while the server
keeps running.

GNOME will not give focus to a window opened by a background process, so the
Gazebo window lands behind everything and looks like a launch failure. After
starting the launch, `run.sh` runs `sim/raise_window.py` to find the window and
raise it, and calls the `/gui/follow` service so the camera tracks `robot`.
Both are harmless no-ops if they cannot run.

It takes roughly a minute to spawn everything and bring controllers up.
`moveit_unite:=true` is passed through to `spawn_model.launch.py` if you want
MoveIt. The stock `worlds.launch.py` also declares a `nav` argument, but nothing
consumes it, so this launch file does not carry it over. Navigation here comes
from `sim/nav/room_nav.py`, below.

### Headless (no Gazebo window)

`gui:=false` starts only the physics server (`ign gazebo -s`). The camera still
renders, because sensors run in the server process. This is the reliable way to
run on a machine with no working GPU/OpenGL, or over SSH:

```bash
./sim/run.sh gui:=false
```

Verified headless: the 25 scene models plus the robot spawn,
`/depth_cam/depth_cam` publishes at about 32 Hz, and there are no OpenGL
errors.

Override `CONTAINER=` or `WS=` in `install.sh` if your environment differs.

## Navigation: drive to a room and scan it

`sim/nav/room_nav.py` gives the robot three numbered destinations. Reaching a
destination *is* the scan: one camera frame per surface, so detection never has
to run continuously while the robot drives.

```
Commands
  1  return to base
  2  go to kitchen
  3  go to living room
  s  scan here (capture, flash, report)
  f  toggle flash here
  g:<object>  grasp an object (e.g. g:cup) - grasp.py
  d:<object>  drop an object (e.g. d:cup)
  q  quit
```

```bash
./sim/drive.sh nav                   # interactive menu
./sim/drive.sh nav 2                 # straight to the kitchen
# from another shell, without blocking:
ros2 topic pub --once /room_nav/request std_msgs/msg/String '{data: "3"}'
```

Frames land in `sim/captures/`, the same directory the committed proof frames
live in. The container has its own checkout of the package, so `drive.sh`
copies back the frames that run just wrote, and only those, so the proof frames
are never overwritten. Set `CAPTURE_DIR` to write somewhere else (used as-is,
with no copy-back); the directory is created if missing.

Each run is: tuck the arm, turn to the target heading, drive through the
doorway transit points, square up to the standoff pose, raise the arm to
`LOOK_DOWN`, grab one frame, and verify it.

### Why a stop is also a scan

The waypoints were not guessed by driving around. `sim/nav/geometry.py` is a
pinhole model of the real camera, and a search over the drivable floor picked
the standoff that puts every target object inside the image with margin:

```
$ python3 sim/nav/geometry.py
camera: 0.450 m high, 0.256 m ahead, 18.5 deg down, hfov 60.0 deg
vertical fov 39.7 deg -> top edge 1.3 deg above horizontal

base          robot=(0.61, 0.83) yaw=90 deg
    (0.38, 1.78, 0.35)       u=135 v= 99 d=0.69 m  in    80 px per 10 cm
    (0.85, 1.78, 0.345)      u=512 v=103 d=0.69 m  in    80 px per 10 cm
    frame bottom reaches the floor at never (floor entirely in view)
    => OK, whole surface in one frame

kitchen       robot=(-3.37, 0.00) yaw=180 deg
    (-4.62, 0.42, 0.32)      u=557 v= 92 d=0.98 m  in    56 px per 10 cm
    (-4.62, -0.42, 0.2875)   u= 86 v=110 d=0.99 m  in    56 px per 10 cm
    ...
    => OK, whole surface in one frame
```

`u,v` are pixel coordinates in the 640x400 image, `d` is metres from the lens,
and the last column is how many pixels a 10 cm object covers. The smallest item
is the fork at 0.15 m, so it still spans about 84 px of the kitchen frame,
against the 8 cm window (`WINDOW_EXTENT`) that `detect.py` actually samples.

`sim/nav/test_geometry.py` locks this in: 12 tests asserting every target is in
frame, large enough to detect, inside the walls, and that the camera model
itself is right (square pixels, optical axis at image centre, points behind the
camera culled, farther objects projecting higher).

### The waypoints

| Stop | Key | Robot pose (x, y, yaw) | Standoff | Verifies |
|---|---|---|---|---|
| 2 kitchen | `kitchen` | -3.37, 0.00, 180 deg | 1.25 m | fork, apple, plate, cup |
| 3 living | `living_couch` | 4.52, -0.12, -90 deg | 1.38 m | remote, cushion, dog, blanket |
| 3 living | `living_tv` | 4.50, 0.55, 90 deg | 1.03 m | whole TV + stand |
| 1 base | `base` | 0.61, 0.83, 90 deg | 0.95 m | toolbox, mug |

Each entry also carries an `expect=[...]` list naming those objects, which is
what `detect.py` verifies the frame against.

The living room needs **two** poses because the couch items face -Y and the TV
faces +Y, so no single camera position sees both. Command `3` does both, back to
back. To add a surface, add an entry to `WAYPOINTS` in `sim/nav/waypoints.py`,
list its target points, then run `python3 sim/nav/geometry.py` until it reports
`OK`.

Proof frames, captured by the node itself:

| Frame | Shows |
|---|---|
| [captures/nav_scan_kitchen.png](captures/nav_scan_kitchen.png) | fork, apple, plate, cup |
| [captures/nav_scan_living_couch.png](captures/nav_scan_living_couch.png) | blanket, cushion, dog, remote |
| [captures/nav_scan_living_tv.png](captures/nav_scan_living_tv.png) | TV and stand |
| [captures/nav_scan_base.png](captures/nav_scan_base.png) | toolbox and mug |

These are committed fixtures, not scratch output: `test_detect.py` and
`test_classify.py` verify against them, and `snap.py` writes new frames here by
default. The sim bridge only carries the RGB frame, so detection here is
colour and geometry on the RGB image. The objects are deliberately flat-shaded
saturated colours to make that easy.

## Vision: verifying each scan

Every frame the node captures is checked against what *should* be on that
surface. `sim/nav/detect.py` is that verifier:

Run it with `cv2` available, so inside the container:

```bash
docker exec jetrover_humble_dev bash -lc '
  source /root/ros2_ws/install/setup.bash
  cd /root/ros2_ws/src/robot_gazebo/nav
  python3 detect.py ../captures/nav_scan_kitchen.png --waypoint kitchen'
```

Output is one line per expected object with a match confidence:

```
../captures/nav_scan_kitchen.png
  OK   cup       match 100%
  OK   plate     match  58%
  OK   apple     match  60%
  OK   fork      match  77%
  4/4 objects found
```

Verified on all four proof frames: 14/14 objects found. A kitchen frame
checked against the `base` waypoint at the kitchen's real pose finds 0 of 2,
which is `test_wrong_frame_finds_nothing` in `test_detect.py`.

### How verification works, and why not YOLO here

The waypoints already know what is on each surface (`expect=[...]` in
`sim/nav/waypoints.py`), and are chosen so the whole surface is in one frame.
So the job is verification, not discovery, and verification is far more robust
here than unsupervised detection, which merges adjacent objects and mislabels
the greys (cup, plate, fork and stand are all near-neutral).

For each expected object it:

1. projects the object's world position to a pixel with `geometry.py`;
2. sizes a sampling window from the object's real dimensions via
   `geometry.pixel_size`, so the window scales with standoff;
3. searches +/-36 px around the projection for the best colour match, because
   the robot stops a few centimetres off nominal and dead reckoning from
   `/odom` is not pixel-exact. The error is not small: 7 cm of lateral offset
   at a 1 m standoff moves a projected object about 39 px, which is what
   `SEARCH_PX` is sized for;
4. scores the window against that object's rendered RGB in `PALETTE`
   (`COLOUR_TOL=30`, `MIN_HIT_FRAC=0.18`).

That is why `scan()` passes the actual pose to `verify_frame(img, key, pose)`
instead of trusting the nominal waypoint: a 0.5 m lateral error makes the check
fail, which `test_detect.py` asserts.

**Swapping in YOLO.** `verify_frame(img_rgb, key, pose=None)` returning
`list[dict]` of `{name, found, frac, centre, offset, bbox}` is the seam for the
verification path. For the discovery path `detector.py` already has both
backends behind one call; see [Real object
detection](#real-object-detection-yolo). Colour will not survive real textures,
which is what that section is for.

### How a stage-4 scan actually detects objects (it is not YOLO)

If you have read a log of `./sim/drive.sh nav 1` or `nav 3` and wondered what
the detector is: **the demo's stage-4 scans do not use YOLO.** Two different
mechanisms print two different things from the same frame, and neither is a
neural network as the demo ships.

```
  OK   cup       match 100%          <- verification: colour at a projected position
  OK   fork      match  77%
  4/4 objects found

Kitchen:                            <- discovery: palette segmentation (classify.py)
- cup or fork or plate, left, upper, 63% confident
- apple, right, upper, 88% confident
```

1. **The `OK`/`MISS` lines are verification, and it is colour, always.**
   `room_nav.py:344` calls `colour.verify_frame(self.img, waypoint, self.pose)`
   (that is `sim/nav/detect.py`). It projects each object's *known* world
   position from `scene.py` through the pinhole model, then scores how much of
   that window matches the object's palette colour. It answers "is the thing
   where the map says it is", not "what is in this frame". This lane is **not**
   switched by the backend setting: the comment at `room_nav.py:340-343` says
   why - a pose-free detector answers a different question and is not better at
   this one. See [How verification works, and why not YOLO
   here](#how-verification-works-and-why-not-yolo-here) above for the full
   argument; this is the same lane.
2. **The `- apple, left, upper, 75% confident` list is discovery, and by default
   it is palette segmentation.** `room_nav.py:354` calls
   `state.build(..., backend=self.backend)`, and `self.backend` is
   `os.environ.get('ROBOT_DETECTOR_BACKEND', 'palette')` (`room_nav.py:174`).
   So unless that variable is set, the list comes from `classify.py`: segment
   the frame against the 12-entry `detect.PALETTE` RGB table, drop regions that
   are obviously surface (table top, floor, wall - see its docstring and
   [What it cannot do, and why](#what-it-cannot-do-and-why)), and label each
   remaining blob with the nearest palette entry by **median** colour in LAB
   space.

So the answer to "how is it classifying objects" is **colour, twice**:
palette segmentation for the discovery list, and a projected-position colour
score for the OK/MISS verification.

#### What `cup or fork or plate` means

A family, not a guess. Two palette entries within `GROUP_TOL = 25.0` LAB
cannot be told apart by colour, so `classify.families()` merges them and the
blob is reported as `cup|fork|plate`, rendered in the log as "cup or fork or
plate". The honest output when two palette entries are close is "one of these",
not a coin flip: see [`classify.py`'s docstring](nav/classify.py) for the
method (median colour, not mean, because a blob at a grazing angle mixes object
and surface) and the [family table](#what-it-cannot-do-and-why) for which
objects land together (`cushion|mug` 7 LAB apart, `cup|fork|plate` all neutral
greys, TV stand not found). A single trained YOLO class is a single label, so
with `--backend yolo` the same field becomes one name and the family wording
disappears.

#### What "75% confident" means

It is the **palette colour confidence** from `detector.detect_palette`:

```python
conf = max(0.0, 1.0 - r['dist'] / classify.SEG_TOL)
```

a blob whose median colour sits right on a palette entry scores near 1.0, one
at the edge of the `SEG_TOL = 18` LAB radius scores near 0. It is **not** a
model probability and means nothing about how likely the object is to be that
thing - under `--backend yolo` the same field is the model's box confidence
instead. The distinction matters when reading a log: "75% confident" on the
palette lane means "this blob's colour is 75% of the way to a clean palette
match", not "the network is 75% sure it is an apple".

#### YOLO is opt-in and unused in the demo as shipped

`--backend yolo` needs trained weights (`--weights` or `$ROBOT_YOLO_WEIGHTS`);
without them `detector.py` raises `BackendUnavailable` rather than returning an
empty list (`detector.py:104-122`), so "nothing here" can never look like "no
model installed". The weights that ship in the tree
(`sim/nav/yolo26n.pt`, `sim/weights/yolo26n.pt`) are **stock COCO** and call the
apple a sports ball - useless for this scene. To opt the discovery lane into a
trained model, see [Real object detection (YOLO)](#real-object-detection-yolo)
for the training recipe and the measured result. The opt-in runs **where
Ultralytics is installed**: `room_nav.py` and `snap.py` execute inside the
container, which has no ultralytics/torch, and `drive.sh` forwards only
`CAPTURE_DIR`, so there is no working `ROBOT_DETECTOR_BACKEND=yolo ./sim/drive.sh
...` today. On the host:

```bash
.venv-vision/bin/python sim/nav/state.py FRAME.png --room kitchen \
    --backend yolo --weights sim/datasets/runs/home_yolo/weights/best.pt
```

Switching the backend changes only the discovery list (`state_*.json` and the
`- ... confident` lines). The `OK`/`MISS` verification stays colour by design.

## Tests

Run them inside the container. `cv2` and `numpy` are needed, and one test in
`test_state.py` needs ROS:

```bash
docker exec jetrover_humble_dev bash -lc '
  source /root/ros2_ws/install/setup.bash
  cd /root/ros2_ws/src/robot_gazebo/nav
  python3 -m pytest test_detect.py test_geometry.py test_classify.py \
    test_state.py -q'
# 52 passed
```

Without sourcing the ROS environment, that one test skips: 51 passed,
1 skipped.

`test_actions.py` is the exception: it needs no container, no `cv2` and no
model weights, so it runs on the host with the plain interpreter.

```bash
python3 sim/nav/test_actions.py     # 33 tests
```

The vision suite above still runs in the container (it needs `cv2`); the
decision-model tests run wherever Python does.

## Vision without a waypoint: what is in this picture

`detect.py` needs a waypoint, because it projects known world positions. That
is the right tool for "did the scan see the four things it should", and the
wrong tool for "I put a lemon on the table, can the CV see it".

`sim/nav/classify.py` answers the second question. It is told nothing about
where the robot is or what should be there. It segments the frame by palette
colour, throws away surface (table top, floor, wall) by looking for blobs that
hug the frame edges, and labels what is left with the nearest palette colour.

```bash
./sim/drive.sh snap                              # grab a frame where the robot is
./sim/drive.sh snap --expect cup plate apple fork
./sim/drive.sh snap --draw /tmp/annotated.png    # box + label the result
```

`snap` only captures. No driving, no arm move. That makes it the quickest way
to check what the camera can actually see before you commit a waypoint to it.
Inside the container it is `python3 sim/nav/snap.py`, with `--out`, `--settle`,
`--raw` (save without classifying) and `--topic`.

To try a new object without touching code, describe its colour and pass it in:

```bash
echo '{"lemon": [240, 240, 60]}' > /tmp/extra.json
./sim/drive.sh snap --labels /tmp/extra.json --expect lemon --draw /tmp/x.png
```

`--sample U V` prints the RGB and LAB value under a pixel of a frame, which is
how you pick that RGB from a real capture rather than guessing.

### What it cannot do, and why

Colour is all this looks at, so some things are indistinguishable and are
reported as a family instead of a guess:

| Scene | Reported as | Why |
|---|---|---|
| cushion, mug | `cushion|mug` | their rendered colours are 7 LAB apart |
| cup, fork, plate | `cup|fork|plate` | all near-neutral greys |
| TV stand | *not found* | its grey matches the wall behind it |

Those are the honest limits of palette segmentation, and the reason the
navigation path verifies against a known expectation instead: around a
waypoint, "is the cup where the map says it is" is unambiguous even when
"which grey thing is that" is not. `test_classify.py` pins both the successes
and the stand's blind spot so it cannot silently regress into a pass.

### Adding an object to the scene

The palette in `detect.py` (`PALETTE`, 12 rendered RGB values) is the "model"
today. There are no training images: the colour is the whole classifier.

* **Distinct colour, new object.** Sample its rendered colour from a capture
  (`--sample`), add it to `PALETTE`, then add a waypoint target and `expect`
  entry. Keep it at least ~25 LAB from every existing entry or it joins a
  family and stops being individually detectable. Also add its box to
  `scene.py` or it can never be labelled for training.
* **Same colour as something else.** You need geometry, not colour. That is
  what `detect.py` does: project the expected position, measure colour in that
  window. Nothing to add to the palette.
* **Real objects, real textures.** Colour will not survive them. Train a model
  instead; see the next section.

## Real object detection (YOLO)

The proposal wants YOLO. Two facts decide how that actually works here:

1. **The robot does not ship with YOLO.** HiWonder's own "object
   classification" is structured-light depth plus a colour/`Lab` match, the
   same idea as `classify.py`, no neural net. Stock Ultralytics weights are
   equally useless on this scene: `yolo26n.pt` on the kitchen proof frame at
   `conf=0.25` reports one *sports ball* (0.70) where the apple is and nothing
   else - no *cup*, no *plate*, no *fork* (a *cup* at 0.16 only appears at
   `conf=0.10`; `stock_baseline.py` prints this) - because flat-shaded
   primitives are not COCO. So a model has to be trained, not downloaded.
2. **The sim can label its own data.** Every object's exact box is in the
   world file, and a frame is only as good as the pose it was taken from. The
   committed proof frames were captured after driving, and the controller
   stopped about 6 cm and 5 deg off nominal, which moves boxes 30 to 40 px.
   Labelling those with the nominal waypoint pose would quietly poison the
   dataset. `gen_dataset.py` sidesteps this: it **teleports** the robot to an
   exact pose, confirms the pose from Gazebo, captures, and only then projects.

```bash
# in the container, with ./sim/run.sh up
python3 sim/nav/gen_dataset.py /tmp/dataset --per-object 20
# -> 80 frames, 12 classes, images/ + labels/ + data.yaml
```

The labels come from `scene.py` (a hand-checked transcription of the world
file, verified against it by `test_state.py`) and `label.py` (projection).
`gen_dataset.py` perturbs the standoff position and yaw per frame, so the model
sees each object from many angles rather than one memorised view. Pose is read
from `ign model -m robot -p`, **not** `/odom`, because odom is wheel
integration and does not see a teleport at all.

Then train, on the PC with a GPU. **Measured 2026-12-31** — a first model was
trained (60 epochs, `imgsz=640`, RTX 4090, 33 s wall clock) from a 76-frame
`--per-object 20 --seed 0` dataset; the run record is `train_run.json` beside
the weights:

```bash
# 1. dataset (in the container, sim up) - 76 frames, 12 classes, 60 train / 16 val
python3 sim/nav/gen_dataset.py /tmp/dataset --per-object 20 --seed 0
# 2. train (host, .venv-vision, CUDA 0)
.venv-vision/bin/python sim/nav/train_yolo.py \
    --data /tmp/dataset/data.yaml --epochs 60 --imgsz 640 --device 0
#    -> val: precision 0.907, recall 0.991, mAP50 1.00, mAP50-95 0.904
# 3. point the state pipeline at the weights (host, .venv-vision)
.venv-vision/bin/python sim/nav/state.py sim/captures/nav_scan_kitchen.png \
    --room kitchen --backend yolo \
    --weights sim/datasets/runs/home_yolo/weights/best.pt \
    --expect cup plate apple fork
```

The equivalent one-line Ultralytics command is
`yolo train data=/tmp/dataset/data.yaml model=yolo26n.pt epochs=60 imgsz=640`.

`best.pt` is 5.4 MB and **not committed**: `*.pt` and `sim/datasets/` are
gitignored, so the weights live wherever you trained them
(`sim/datasets/runs/home_yolo/weights/best.pt` on this host). A fresh clone
reproduces them with the three commands above; there is nothing to download.

**What the trained model actually does (measured, committed proof frames,
never seen in training):** the four kitchen objects come back with individual
labels — `apple 0.94, plate 0.93, cup 0.93, fork 0.69` — where palette can only
say `cup or fork or plate`. `nav_scan_base.png`: `mug 0.90, toolbox 0.68`.
Two honest misses: `nav_scan_living_couch.png` reports the dog as `cushion
0.56` (two cushions, no dog), and `nav_scan_living_tv.png` reports the stand
twice (`stand 0.71`, `stand 0.46`) though it is one object. On a 76-frame
dataset the grey identity score is **46/47 for YOLO against 0/47 for palette
discovery** (`eval_yolo.py`), which is the number that matters for
`cup|fork|plate`; the val split is same-generator, not held out.

The YOLO lane runs where Ultralytics is installed — **on the host
(`.venv-vision`), not in the robot container**. The container has no pip, no
torch and no ultralytics, so `ROBOT_DETECTOR_BACKEND=yolo ./sim/drive.sh ...`
refuses at startup (`ROBOT_DETECTOR_BACKEND=yolo is unusable: ultralytics is
not installed`), which is the honest `BackendUnavailable` gate, not a bug.
`drive.sh` also forwards only `CAPTURE_DIR` into the container, so the env var
never reaches `room_nav.py` anyway. To use the trained model today, run
`state.py` / `detector.YoloBackend` on the host against captured frames (step 3
above); the scan itself still uses palette, and its `OK`/`MISS` verification
stays colour by design (see [How a stage-4 scan actually detects
objects](#how-a-stage-4-scan-actually-detects-objects-it-is-not-yolo)).

### The two backends and the state object

`detector.py` gives both approaches one interface, so the caller never cares
which is in use:

| | backend | Returns | Status |
|---|---|---|---|
| **default** | `palette` | family + colour confidence | works on the flat-shaded sim; what the demo's stage-4 scans use |
| opt-in | `yolo` | class + box confidence | **a trained model now exists** (measured above); runs on the host `.venv-vision` only - the container has no ultralytics/torch, so the yolo backend refuses there; `BackendUnavailable` if Ultralytics/weights are missing |

Asking for `yolo` without weights raises instead of returning an empty list, so
"nothing here" and "no model installed" never look the same to a decision
model.

`palette` stays the default: the demo's scans run inside the container, where
Ultralytics is not installed, and the trained model is better at naming the
greys but was measured to mislabel the couch dog as `cushion 0.56` and to
report the TV stand twice. Opt in (`state.py --backend yolo --weights ...`) for
naming; keep `palette` for the shipped scan.

`state.py` turns detections into the thing the proposal's pipeline actually
consumes (`CV -> updated state -> Laya/Qwen`), as JSON:

```json
{
  "room": "kitchen",
  "object_count": 4,
  "objects": [
    {"label": "plate", "possible": ["cup", "fork", "plate"],
     "confidence": 1.0,
     "position": {"where": "centre", "up_down": "upper"},
     "source": "palette"}
  ],
  "labels": ["apple", "cup", "fork", "plate"],
  "expected": ["apple", "cup", "fork", "plate"],
  "missing": [],
  "summary": "in the kitchen: centre (cup or fork or plate), ...",
  "source": "palette",
  "at": "2026-12-11T16:49:25"
}
```

Four deliberate choices:

* consumers get labels and a coarse *where* (left / centre / right, upper /
  lower), never pixel coordinates, which mean nothing in a prompt;
* ambiguity is carried as `possible` rather than collapsed to a guess, so the
  decision model can choose to ask a clarifying question;
* a **discovery miss is reported, not swallowed**. Unsupervised detection can
  lose an object that is genuinely there. At some standoffs the grey cup merges
  into the grey wall, and `classify()` sees three where `detect.py` verifies
  four because it is told where to look. If the state just listed three, an LLM
  would conclude the cup was gone. So the scan passes its waypoint's `expect`
  through and the state gains `missing`, counted per family
  ("`cup|fork|plate` (1 of 3 not seen)"). That is honest about the count and
  silent about which one, since that is a guess it cannot make;
* the whole thing is written beside each scan as
  `captures/state_<stop>.json` so an external planner reads it without
  re-running CV.

```bash
python3 sim/nav/state.py frame.png --room kitchen          # prose
python3 sim/nav/state.py frame.png --room kitchen --json   # JSON
python3 sim/nav/state.py frame.png --room kitchen --expect cup plate plate
```

### Where the CV runs

The camera is just a ROS 2 topic, and the detector is just a subscriber, so
nothing is "handed to the robot". The same node runs anywhere that can see the
topic:

| | Topic | Notes |
|---|---|---|
| sim (Gazebo Fortress) | `/depth_cam/depth_cam` | rgb8, 640x400, ~32 Hz, bridged by `ros_gz_bridge` |
| real robot (HiWonder stack) | `/depth_cam/rgb/image_raw` | plus `/depth_cam/depth/image_raw` |

The topic name is owned by `sim/nav/camera.py` and resolved from
`ROBOT_CAMERA_TOPIC`. Three things read it: `room_nav.py` subscribes to it,
`snap.py` defaults its `--topic` to it, and `gen_dataset.py` defaults its
`--topic` to it. Set the variable and all three follow - `room_nav.py` also
prints the topic at startup so the log says what was actually read. (It used to
be three separate string literals, one of which had no override at all; this
README claimed otherwise and was wrong - see `Docs/Hardware-Runbook.md` defect
H-7.)

Running the detector onboard (Jetson) versus on the PC does not change the code
either: it is `cv2`/`numpy` and needs no GPU. A YOLO model is where that choice
starts to matter, and it slots in behind the same two functions.

## Decision model: Laya picks the next action

Laya is not a chat model. It is a non-autoregressive **typed-decision
engine**: you give it a state string and a dict of typed questions and it
returns a label with calibrated probabilities, in one forward pass, generating
nothing. So the integration is a fixed pipeline, not a conversation:

```
typed sentence  ->  Laya choice question  ->  one label + slots  ->  executor
```

That is the last arrow of the proposal's `CV -> updated state -> Laya`
pipeline made concrete.

### Install (on the PC, not the robot)

```bash
./sim/setup_laya.sh          # venv + laya + English checkpoint + a check
./sim/setup_laya.sh --cpu    # no GPU
```

For every proposal component at once (Laya, YOLO, Whisper, Piper, ollama)
use `./sim/setup_all.sh` instead — see [Host
setup](#host-setup-every-proposal-component-reproducibly). It delegates the
Laya lane to this script rather than duplicating it.

This refuses to touch the ROS container on purpose. The proposal puts the
decision model on the PC beside the LLM, and the container
(`osrf/ros:humble-desktop`) ships no Python packaging at all, so installing
there would mean inventing one. Laya only ever reads the `state_*.json` the
robot writes, so it does not need to be on the robot.

`setup_laya.sh` uses `uv`, which is already on this host;
`--torch-backend=auto` picks the CUDA build matching the machine or a CPU
build with `--cpu`. It is idempotent, and `--no-model` skips the ~1.6 GB
checkpoint download.

### Run a decision

```bash
# a state the robot wrote (committed fixture, so this works with no sim running)
.venv/bin/python sim/nav/decide.py "What's cooking?" \
  --state sim/captures/state_kitchen.json

# or describe a state on the command line
.venv/bin/python sim/nav/decide.py "go to the kitchen" --room base
.venv/bin/python sim/nav/decide.py --questions   # the question dict, no model
```

```
action   ask_clarification  (route None, confidence 0.89)
accepted yes
latency  0.234s
```

Measured on this host, one decision over the committed kitchen state:

| Device | Per decision |
|---|---|
| RTX 4090 | 0.24 s |
| CPU (`--device cpu`) | 0.60 s |

Two forward passes when the action needs a slot (the action, then the slot),
one when it does not. The checkpoint is a 421M encoder, so CPU is workable but
not free; pass `--device cpu` to avoid competing with the sim for the GPU.

### The action vocabulary

`sim/nav/actions.py` is the contract. The eight labels are the proposal's own
list, and nothing outside the table can come back from the model:

| Action | Kind | Slots | Executor |
|---|---|---|---|
| `inspect` | continues | `room` | yes |
| `navigate` | continues | `room` | yes |
| `pickup` | continues | `object` | yes (`g:<object>` → `grasp.py`) |
| `drop` | continues | `object` | yes (`d:<object>` → `grasp.py`) |
| `report` | terminal | - | LLM lane (also answers a self-location question - see the closed loop) |
| `ask_clarification` | terminal | - | LLM lane |
| `chat` | terminal | - | LLM lane |
| `stop` | terminal | - | LLM lane |

Two details that are easy to get wrong:

* **Descriptions are short on purpose.** Laya shares one option budget
  (`head_max_len`, 192 tokens by default) across every option, and its own
  docs put the cost plainly: "a 2-option question leaves 483 tokens for the
  state and a 100-option one leaves 100". Eight descriptions of one clause
  each leave the state room to be read. If the budget ever collapses two
  options onto one token span, an action becomes unreachable, so `decide.py`
  warns when Laya reports it in `usage["options"]`.
* **`pickup` and `drop` are executable.** They flipped from
  `capability='none'` to `'sim'` when `grasp.py` landed: `actions.to_command`
  yields `g:<object>`/`d:<object>` tokens, `room_nav.dispatch` delegates to
  `grasp.py`, and the executor verifies the result from the object's live
  pose. `capability='none'` now means only "no executor exists in this stack
  at all" — never "not implemented yet". A grasp that *fails* per-run is
  reported as a failure (`next='error'`, "the grasp failed"), never flipped
  back to `'none'` and never dressed up as success. See
  [Grasp and drop](#grasp-and-drop-grasp-executor).

### How a decision is gated

The safety property is that the robot only acts when Laya is sure, and asks
otherwise. `decide()` returns `accepted`, and that is the only field the
executor should branch on:

* the classic encoder (the default) has no `route` field. Its abstention is
  the documented `min_confidence=` gate, which stamps `abstention`
  (`passed` / `abstained` / `unevaluated`) onto each answer. Anything but
  `passed` is refused;
* `--vega` adds `route` (`auto` / `review`), `abstain` and a conformal
  `prediction_set`. Per the docs, gate on `route`, and treat a set of two or
  more options as ambiguous no matter how high the top probability is;
* `answer_confidence` is the calibrated number and the one that may gate.
  `confidence` is normalized entropy and the docs call it **not calibrated**,
  so it is ignored here even though it is present;
* a slot is only asked for once its action is accepted, so the model is never
  asked "which object" for a `stop`.

The executed action maps onto `room_nav.py`'s existing request strings
(`1`/`2`/`3` for the stops), so nothing else in the codebase has to learn the
vocabulary. `actions.to_command()` is that seam; it returns `None` for
anything that is not a drive, which is the caller's cue to send the turn to
the LLM lane instead.

### Tests

```bash
python3 sim/nav/test_actions.py     # 33 tests, no GPU, no weights
```

The vocabulary and the gate are tested against a stub agent, because the gate
is the part that must not regress and loading weights to check it would make
the suite slow and machine-dependent. The tests are as much about the refusals
as the answers: a wrong `inspect` drives the robot somewhere.

### The closed loop: ask the robot something

`sim/nav/loop.py` wires the whole proposal pipeline into one turn:

```
User -> Laya (resolve.py) -> robot_action (execute.py) -> Robot -> CV (room_nav)
      -> updated state -> Laya again (next decision)  and  -> reply() for the user
```

```bash
./sim/run.sh                          # terminal 1: the sim, leave it running
./sim/ask.sh "what's on the table"    # terminal 2: one sentence, one answer
./sim/ask.sh                          # terminal 2: REPL prompt instead
```

In the REPL, leave with a blank line, Ctrl-D or Ctrl-C — the prompt says so
(`you> (blank line, Ctrl-D or Ctrl-C leaves)`). Inside `./sim/demo.sh` those
only end the REPL: the demo prints `[repl closed — back to the demo]` and
carries on. Ctrl-C in the middle of a turn drops that turn (nothing is reported
as done) and returns to the prompt.

`ask.sh` runs on the **host** — Laya lives there, beside the LLM, per the
proposal — so it never sources the ROS workspace itself; the robot leg runs
inside the container via `execute.py`, which drives the existing
`room_nav.py` one-shot (`python3 room_nav.py <token>`, exactly as
`drive.sh nav` does) and reads back the `state_<stop>.json` it wrote. If the
sim is not running, `ask.sh` says so up front and tells you to run
`./sim/run.sh` first, instead of hanging inside a scan that never starts.

Try this (REPL, or one `./sim/ask.sh "..."` line at a time):

```
you> Grab what's on the table
I found apple and cup in the kitchen - which one did you mean?
you> Grab the apple
I picked up the apple (held by attach lock).
you> What's on the table?
In the kitchen: centre apple, centre (cup or fork or plate); not seen though expected: fork.
```

The middle turn is the loop being honest: `pickup` executes via `grasp.py`,
and the reply names what is actually held and how (`friction` vs attach
lock). A *failed* grasp replies "I tried to pick up the apple but the grasp
failed (…)" with `next='error'` — never a silent no-op dressed as success.
A failed *look* names its cause too: `I could not get a fresh look from the
robot (sim not running ...)`, with the executor's own reason from
`result['reason']` (`execute.run`'s `last_error`). No reason -> the bare
sentence, no invented cause. Before that, a dead sim read like a vision
failure.

`step(utterance, state=None, agent=None)` returns the resolved intent, args,
confidence, margin, the `room_nav` request token, the fresh state, and a
`next` decision: `ask_clarification` when a scan finds several candidates or
the resolver routed to review, `inspect` when expected objects were not seen
(look again — do not conclude they are gone), `error` when the robot was
asked and never reported a state (a `None` state is a failure to report,
never a success), and `done` otherwise. `reply(result)` turns that into one
sentence: Qwen prose (below) when the lane answers, else deterministic
template prose over the state's own `summary`/`missing` fields
(`state.py` produces them for exactly this).

`pickup`/`drop` execution **is** implemented (`grasp.py`, below) — with the
honest caveat that on this stack the verified route is the attach lock, not
friction (measured: fingertips ride above tabletop objects at every pose
that reaches reliably, and closing at the stance stalls on contact).
Speech input is wired up (see the Speech section below).

**"Where are you" is not a look.** The state has no pose (`state.py` builds
only `room`, objects and a summary, and `room` is just the waypoint the last
scan was taken at — `None` on a turn that did not scan), so the robot
cannot say where it is. `where are you` / `where am I` / `what room are you
in` are short-circuited in `resolve.py` (a whole-word rule, like the
emergency words) to a terminal `report` marked `args['task'] =
'self_location'` — no ninth action label, no drive, no scan — and `reply()`
answers from `state['room']` alone: "The last scan was taken in the kitchen,
so that is the last place I know of - but I cannot report my own position:
there is no pose in my state." Before that rule `resolve('where are you
right now?')` came back `inspect`, room living, token `3`: a drive and a
scan the question never asked for, which died into "I could not get a fresh
look" whenever the sim was down. Do not demo it as a robot that knows where
it is.

```bash
python3 -m pytest sim/nav/test_loop.py -q   # 24 tests, fakes only, no sim
python3 -m pytest sim/nav/test_repl.py -q   # REPL prompt / Ctrl-C handling
python3 -m pytest sim/nav/test_demo_script.py -q  # static guards on demo.sh:
#   no teleport/set_pose, no grasp turn/token, seven steps, 14 [PASS], pane keys
python3 -m pytest sim/nav/test_llm.py -q    # prose lane, fake transport
python3 -m pytest sim/nav/test_audio.py -q  # speech lanes, fakes only
```

#### Speech in/out: Whisper hears, Piper speaks, Laya still decides

The proposal's top lane (`User (Whisper) -> Laya -> ...`) is now wired
around the loop, in two stdlib-only modules — `sim/nav/stt.py` (in)
and `sim/nav/tts.py` (out) — with the flags living in `loop.py`'s CLI
behind `ask.sh`. **Shape chosen: (b) helper modules + a thin hook**,
not a bash-only flag in `ask.sh`, because the pieces that matter —
recording, the empty/garbage re-ask, confirm-before-execute — must be
fakeable and testable without a microphone or the sim, and that logic
only exists if it is Python. `ask.sh` itself is unchanged apart from
its header: it already execs `loop.py "$@"`, so every flag below
passes straight through.

**Invocation boundary: subprocess into the per-lane venvs.** `stt.py`
runs in the Laya venv but imports no audio; transcription is
`.venv-audio/bin/python sim/nav/stt.py _worker <wav> <model>` (the only
place `faster_whisper` is imported), recording is an `arecord`
subprocess. `tts.py` mirrors it into `.venv-tts` (the only place
`piper_tts` is imported) plus the first available player
(ffplay/paplay/pw-play/aplay). A shared venv was rejected — the same
reason `setup_all.sh` splits lanes: faster-whisper/ctranslate2/av and
piper's onnxruntime churn against the Laya env's torch stack, and
`setup_laya.sh`'s `.venv` must stay exactly as that script leaves it.
With subprocess seams, a dead audio lane can only ever mean "no
transcript / no voice this turn", never a broken loop environment.

| Piece | Behaviour |
|---|---|
| STT in | `stt.listen()` — fixed-length `arecord` clip (16 kHz mono, `--seconds` / `ROBOT_STT_SECONDS`, default 5 s), then `.venv-audio` faster-whisper (`base.en`, CPU/int8, mirroring `setup_all.sh`) |
| Garbage gate | `stt.is_usable()` refuses empty/punctuation-only text, bare Whisper hallucinations ("Thank you", "Please subscribe", …), and long word-salad. A refusal re-records (mic) or runs nothing (`--wav`). Plausible-but-wrong text is never rewritten — it is shown to you instead |
| Confirm | Heard text is always printed (`you (heard): …`) and needs `y` before `step()` sees it; anything else typed at the prompt is treated as your correction and re-gated. `--yes` skips the prompt for `--wav` runs only — never the garbage gate, never the mic path. Typed input is trusted as before |
| TTS out | Speaks exactly what `reply()` returned — Qwen prose when that lane answers, the template otherwise; the prose lane's on/off state is invisible here. Printed first, always; then voiced when on |
| TTS enable | `--speak` or `ROBOT_TTS=1`; `ROBOT_TTS=0` hard-off beats `--speak` (like `ROBOT_LLM=0`). Default off: `ask.sh` stays text-first |

**Fail-soft, asymmetrically — on purpose.** TTS failures (no voice
model, no venv, no player, no audio device, timeout) print one `TTS: …`
line to stderr and the turn ends with the sentence already printed;
`tts.speak()` never raises. STT is opt-in, so it may fail loudly with
`STTError` — `loop._main` catches it, prints it, and executes nothing.
The asymmetry follows the risk: speech out moves nothing, speech in
can move a robot.

```bash
./sim/ask.sh --voice                    # speak one clip, confirm, run
./sim/ask.sh --wav clip.wav             # transcribe a file, confirm, run
./sim/ask.sh --wav clip.wav --yes       # …without the prompt (garbage still refused)
./sim/ask.sh --speak "what's on the table"        # speak the reply too
ROBOT_TTS=1 ./sim/ask.sh "what's on the table"    # same, via env
./sim/ask.sh --wav clip.wav --speak               # ears and voice together
python3 sim/nav/stt.py clip.wav         # just transcribe (no sim needed)
python3 sim/nav/tts.py "hello robot"    # just speak (soft-fails to stderr)
```

Env vars: `ROBOT_STT_MODEL` (default `base.en`), `ROBOT_STT_PYTHON`,
`ROBOT_STT_DEVICE` (arecord device), `ROBOT_STT_SECONDS`;
`ROBOT_TTS_VOICE` (voice path — searched after the explicit/env value:
`sim/voices/piper/en_US-lessac-medium.onnx`, then
`/tmp/piper_voices/`, where this host's hand-verified round trip put
the model), `ROBOT_TTS_PYTHON`, `ROBOT_TTS_TIMEOUT` (default 60 s).

**Honest limit — the mic is still not verified on human speech.** This PC
has capture devices (`arecord -l`: webcam, PCH) and `arecord` records. What
changed on 2026-12-17 is that the **real recording path itself** was exercised:
`stt.record()` was driven against a real capture device and produced a valid
5.00 s, 16 kHz, mono WAV (160044 bytes) from
`ROBOT_STT_DEVICE=plughw:1,0`, which `stt.transcribe()` then read without
error. That is further than the earlier "verified by file round trip", where the
input was a generated WAV. What is **not** verified: a human speaking into the
microphone. No human voice could be captured on this machine (an acoustic
loopback from the speakers does not reach the mic here, and `snd-aloop` is not
permitted), so `--voice` transcription quality on real speech, device defaults,
and clip timing remain **unverified**.

An attempt to close that gap surfaced a real defect worth knowing about: with
nobody speaking, one of five captures produced the transcript
`"I'm coming, I'm coming."` and `stt.is_usable()` accepted it. The blocklist in
`stt.py` does not cover that hallucination, and an energy floor is the fix that
the measured room-noise levels point at. Full evidence and proposed fix:
`Docs/Hardware-Runbook.md` Section 3.4 and defect H-6. The confirm prompt still
stands between a bad transcript and a drive, which is why it is a defect rather
than an incident.

What *is* verified live on this host: the full `--wav` path (piper WAV →
transcript shown → confirm → Laya resolves → reply), the piper → whisper round
trip as an automated test, and now the real-microphone record → transcribe path
with no human speaking. The record/transcribe functions are injectable seams
(`record_fn`/`transcribe_fn`), which is what the tests fake; `--wav` exists so
the loop above the microphone can be exercised and demoed without one. The
round-trip WAV (~155 KB here) is **generated at test time and not committed** —
generation is what `setup_all.sh`'s e2e lane already proves, and a committed WAV
would only rot.

To close the remaining gap, a human with a microphone runs the five-step
procedure in `Docs/Hardware-Runbook.md` Section 3.5: `arecord` a real sentence,
check its RMS, transcribe it with `stt.py`, then run the full gated
`./sim/ask.sh --voice` path and record the negative (silent) case too.

```bash
python3 -m pytest sim/nav/test_audio.py -q
ROBOT_AUDIO_LIVE=1 python3 -m pytest sim/nav/test_audio.py -k live -v
# ^ piper speaks, whisper hears it back; skips cleanly when the venvs,
#   voice, or whisper model are absent, so the base suite needs no audio.
```

### Prose lane: Qwen words the state, Laya still picks the action

Per `Docs/Proposal.md`, the LLM lane is chat/report only: "For chat or
report, LLM replies to user". Qwen never chooses an action — that stays
Laya's (`resolve.py`) — the LLM only words what the state already says
into one sentence for `reply()`. `loop._generate()` is the single seam;
it delegates to `sim/nav/llm.py:generate_sentence()`, a stdlib-only
client (`urllib`) of the local ollama HTTP API. No SDK dependency, and
importing the module connects to nothing.

| Item | Value |
|---|---|
| Model (default) | `qwen3:1.7b` (1.4 GB on disk, ~2.0 GB resident) — one constant, `llm.MODEL` |
| Why this model | Measured on this host (RTX 4090 24 GB): 0.07 s warm, 1.12 s cold load, and the same sentence as the 27b on this task. The 27b was the first default and was reversed in commit `35f5cdb` (0.44 s warm, 15.3 s cold, 23.5 GB resident — under 1 GB free, which starved every other CUDA lane). Opt back in with `ROBOT_LLM_MODEL=qwen3.6:27b` |
| Endpoint | `POST http://127.0.0.1:11434/api/chat` (`think: false`, streaming off) |
| Settings | `temperature 0.2`, `seed 42`, `num_predict 80`, `num_ctx 4096` — low/seeded so a demo transcript does not wander between runs |
| Grounding | System prompt: one short sentence, only what the passed state says, no invented objects; the state's `missing` list is absence, never described as present |
| Measured latency | **0.07 s warm / 1.12 s cold** for `qwen3:1.7b` (commit `35f5cdb`); with `ROBOT_LLM_MODEL=qwen3.6:27b` instead, 0.44 s warm and ~15 s cold on the first call after idle eviction (17 GB loaded from disk, GPU-resident after) |
| Hard timeout | **30 s** default (`ROBOT_LLM_TIMEOUT`): covers a cold load, still bounds a hung server. A slow model can never hang a robot turn |

Measured live 2026-12-16 on the RTX 4090, from the committed fixture
`sim/captures/state_kitchen.json`. Recorded while `qwen3.6:27b` was the
lane default (before commit `35f5cdb`); the sentences are one-sentence
prose either way, but the timings are the 27b's and are kept as the
measurement that motivated the reversal:

```
state summary : in the kitchen: centre (cup or fork or plate), left
                (cup or fork or plate), centre apple, right (cup or fork or plate)
Qwen sentence : "I see a cup, fork, or plate in the center, left, and
                 right, along with an apple in the center of the kitchen."
                (0.98 s warm; 14.53 s on the post-idle first call)
missing case  : "I see an apple and a cup in the center of the kitchen."
                (state said fork not seen though expected - not claimed)
```

| Env var | Default | Effect |
|---|---|---|
| `ROBOT_LLM` | on | `0`/`false`/`no`/`off` disables the lane outright (no socket opened) |
| `ROBOT_LLM_MODEL` | `qwen3:1.7b` | Override the model name without touching code (e.g. `qwen3.6:27b`, at the GPU cost in the note above) |
| `ROBOT_LLM_URL` | `http://127.0.0.1:11434` | ollama base URL. Point it at `sim/ollama_tee.py` (`http://127.0.0.1:11435`) to see the prompt and reply bodies |
| `ROBOT_LLM_TIMEOUT` | `30` | Hard per-call timeout, seconds. A cold large-model load can exceed it — raise it (`ROBOT_LLM_TIMEOUT=120`) or you see a request in the tee with no reply |

To watch the prose lane up close, put `sim/ollama_tee.py` between the loop and
ollama. It is a stdlib-only local proxy: it prints the request body (the state
summary `loop.reply()` sent) and the response body (the one sentence Qwen
returned), and forwards the same bytes to ollama:

```bash
python3 sim/ollama_tee.py                             # listens on 127.0.0.1:11435
ROBOT_LLM_URL=http://127.0.0.1:11435 ./sim/demo.sh    # or ./sim/ask.sh ...
```

`journalctl -u ollama -f` is the other half of the pair and shows the opposite
thing: ollama's own service/access lines and timings (`[GIN] 200 | 834us |
POST "/api/chat"`, runner start-up) and **no prompt or reply text**.
`OLLAMA_TEE_PORT` / `OLLAMA_TEE_UPSTREAM` override the listen port and upstream.

**Default chosen: use it if reachable, else template.** The lane is on
unless `ROBOT_LLM=0`, because the template fallback makes "on" safe:
every failure — ollama not running (connection refused), model missing
(HTTP error), malformed reply, timeout, lane disabled — returns `None`
from `generate_sentence()`, never raises, and `reply()` then produces
its deterministic template sentence over `summary`/`missing` exactly as
before. So `./sim/ask.sh` and the whole test suite run fine with no
model server; set `ROBOT_LLM=0` to skip even the connection attempt
(and its fast-refused cost) where determinism matters more than prose.

```bash
./sim/ask.sh "what's on the table"        # Qwen sentence if ollama is up
ROBOT_LLM=0 ./sim/ask.sh "what's on the table"   # template sentence, always
ROBOT_LLM_LIVE=1 python3 -m pytest sim/nav/test_llm.py -k live -v
# ^ the one opt-in test against the real local model; skips cleanly when
#   ollama or the model is unavailable. Everything else is fake-transport.
```

### How accurate is it, actually? (measured, frozen set)

`sim/nav/eval_intents.py` runs the resolver (`resolve.classify_batch`,
`state=None` — phrasing only, no camera state) over 94 frozen utterances
written as a real user would phrase them — paraphrases, contractions,
indirect requests — *before* the first run, and not tuned against the
criteria strings afterwards. 12 each for
`inspect`/`navigate`/`pickup`/`drop`/`report`/`chat`/`stop`, 10 genuinely
ambiguous → `ask_clarification`; `test_eval.py` pins its shape only.
Reproduce explicitly (needs the checkpoint; never a pytest default):

```bash
.venv/bin/python sim/nav/eval_intents.py
```

Measured 2026-12-16 on this host (Laya 0.6.0, English checkpoint
`convaiinnovations/laya`, RTX 4090). Verbatim table:

```
resolver accuracy on its own vocabulary - MEASURED
dataset: 94 frozen utterances (LABELED in eval_intents.py)
conditions: resolve.classify_batch, default (cached) agent; state=None (phrasing only, no camera state)

overall accuracy: 54.3% (51/94)

per-intent (recall = correct/gold, precision = correct/predicted):
  intent              gold  corr             recall          precision
  inspect               12     3       25.0% (3/12)        75.0% (3/4)
  navigate              12     3       25.0% (3/12)        60.0% (3/5)
  pickup                12     8       66.7% (8/12)        88.9% (8/9)
  drop                  12     7       58.3% (7/12)       100.0% (7/7)
  report                12     7       58.3% (7/12)        77.8% (7/9)
  ask_clarification     10     4       40.0% (4/10)       16.0% (4/25)
  chat                  12     7       58.3% (7/12)        77.8% (7/9)
  stop                  12    12     100.0% (12/12)      46.2% (12/26)

confusion matrix (rows = gold, cols = predicted; counts, n=94):
                       ins   nav  pkup  drop   rep   ask  chat  stop
  inspect                3     0     0     0     2     6     1     0
  navigate               1     3     0     0     0     4     1     3
  pickup                 0     0     8     0     0     3     0     1
  drop                   0     0     0     7     0     0     0     5
  report                 0     0     0     0     7     5     0     0
  ask_clarification      0     2     1     0     0     4     0     3
  chat                   0     0     0     0     0     3     7     2
  stop                   0     0     0     0     0     0     0    12
  legend: ins=inspect, nav=navigate, pkup=pickup, drop=drop, rep=report, ask=ask_clarification, chat=chat, stop=stop

abstain / clarification:
  predicted ask_clarification: 26.6% (25/94)
  of those routed review (gate): 0.0% (0/25)
  route auto:   100.0% (94/94)
  route review: 0.0% (0/94)
  stop via emergency-word rule (model not consulted): 75.0% (9/12)

room slot (utterances naming a room, n=20): 35.0% (7/20)
  wrong room: 0/20; no room returned: 13/20
inspect-vs-navigate (gold in pair, n=24): 25.0% (6/24)
  inspect->navigate: 0/24; navigate->inspect: 1/24; other: 17/24
```
Reading it plainly, in the same spirit as "What it cannot do, and why" above:

* **Overall 54.3% (51/94).** `inspect` 25.0% (3/12) and `navigate` 25.0%
  (3/12) are the two worst, and they are the pair that matters. The direct
  swap is rare (inspect→navigate 0/24, navigate→inspect 1/24); the real
  failure is losing both to abstention — 17/24 (70.8%) of the pair goes
  elsewhere (`ask_clarification` 6+4, `stop` 3, `report` 2, `chat` 1+1).
  Pair accuracy 25.0% (6/24).
* **The gate rarely fires.** Route `review` is 0.0% (0/94) on the English
  encoder — abstentions are the model's own `ask_clarification` picks
  (25/94 predicted, precision 16.0%, 4/25) plus `resolve`'s margin<0.10
  gate inside it, not conformal review. 21/94 are over-asked, including
  "What's on the table?" (margin 0.748), "Is there anything on the
  couch?" (0.902), "What's sitting on the dining table?" (0.933) — all
  `ask_clarification` with room `None`.
* **`stop` is predicted far too often.** 26/94 predictions (27.7%),
  precision 46.2% (12/26), with confident errors: "Please return to the
  base" → `stop` (margin 0.975), "Go back to base" → `stop` (0.934),
  "Put the blanket back where you found it" → `stop` (0.898), "You can
  put the remote down now" → `stop` (0.985). Only 9/12 gold stops come
  from the emergency-word rule; the other 17 false stops are the model.
* **Room slot 35.0% (7/20)** on utterances naming a room — never wrong
  (0/20), but no room returned 13/20 (65.0%), mostly because abstention
  comes first and slots are only trusted for a committed intent.
* **Ambiguous group 40.0% (4/10).** "Do the thing", "Get it", "Handle it"
  → `stop`; "Go there" / "Take me to that place" → confidently `navigate`
  (margins 0.942 / 0.674) with no room.
* **Best mover recognition:** `pickup` 66.7% (8/12, precision 88.9%, 8/9),
  `drop` 58.3% (7/12, but 5/12 drops end as `stop`); `report`/`chat` each
  58.3% (7/12). `pickup`/`drop` accuracy is recognition only — execution is
  `grasp.py`'s job (below); a "correct" pickup still has to survive contact
  with Gazebo, which is why the executor verifies before reporting.

Bottom line: phrased the way a person would and with no camera state, the
resolver is right 54.3% (51/94) and confidently wrong on ordinary commands
("go back to base", "put the apple down now"). Worse than the stubbed
tests suggest, and why the menu stays the fallback. Batch and one-by-one
calls agree and repeats are deterministic, so these are the integration's
misses, not sampling noise.

```bash
python3 -m pytest sim/nav/test_eval.py sim/nav/test_eval_holdout.py -q
# ^ 17 tests (9 frozen + 8 holdout), shape only, no model
```

#### The third retune: measured, rejected (2026-12-17)

The 54.3% table above is the *pre-tune* state, kept as recorded. The
current tree measures 73.4% (69/94) after commit `a5f93d7`, and a third
retune was attempted on 2026-12-17 and **not shipped**, because it did
not survive its own control. Both numbers, and the reason, in one place:

```
frozen set   (eval_intents.py)   69/94  73.4%   pair 17/24  room 14/20  ask 13/94
holdout set  (eval_holdout.py)   69/94  73.4%   pair 21/24  room 16/19  ask 20/94
```

* **A holdout came first.** `eval_intents.LABELED` is the surface every
  retune is judged against, which makes it a training set even when no
  line is edited. `sim/nav/eval_holdout.py` is a second, disjoint set of
  94 utterances (same counts, 12/12/12/12/12/10/12/12), written and
  **committed before any tuning** (commit `29753b2`), with a test pinning
  the two sets disjoint. Run it the same way:
  `.venv/bin/python sim/nav/eval_holdout.py`.
* **The buckets, 50 misses across both sets:** 22 vocabulary-gap
  abstentions (the model answers `ask_clarification` instead of picking;
  `chat` is 8), 13 stole-by-description (`navigate->stop` 3,
  `drop->stop` 2, `stop->chat` 2), 12 genuine ambiguities the model
  guessed on, and only **3** where the margin gate overrode an already
  correct top-1. The gate is not the problem; neither is the room
  vocabulary — re-reading Laya's room answer in isolation, all 20 frozen
  and 19 holdout room-naming utterances answer the correct room.
* **The candidate that looked best was noise.** Eight halt-flavoured
  `stop` rewrites each beat baseline on both sets ("halt; do not
  continue" gave 70/94 frozen and 74/94 holdout). Replacing a description
  with **random English words** reaches +6 on the holdout by itself, and
  so does an unrelated real description, so that gap is inside the noise.
  Of the 10 utterances that candidate "fixed", 7 were `ask`→correct (the
  clarify bucket reshuffling, and it is a wash — fewer false asks costs
  genuine ambiguities one-for-one) and exactly one was a real `stop`.
  The completion-sense navigation it stopped stealing went to `chat`
  and `ask_clarification` instead of to `navigate`.
* **Recommendation:** do not ship description churn. 73.4% is where this
  encoder and this 8-label vocabulary sit; the abstention/ambiguity pair
  trades off one-for-one, so no one-clause rewrite moves the ceiling. A
  real gain has to come from outside the description surface — more
  encoder capability, a state-conditioned call (the harness is
  `state=None` by design), or a second disagreeing signal.
* **Judge both numbers.** On the frozen set alone several rejected
  candidates looked like wins. Any future retune should report the
  frozen set **and** the holdout, and treat a frozen gain with a flat
  holdout as overfitting, not progress.

#### Known limits (this layer)

* Laya replaces the menu; it does not add planning. One utterance → one
  action in one forward pass; nothing sequences "go look, then tell me".
* No memory between turns in `resolve` (stateless per call; `loop.step`
  carries the prior *state* dict). "That one" / "the other one" have
  nothing to refer to — hence the ambiguous group, and `state=None` here.
* Arm intents (`pickup`/`drop`) execute via `grasp.py`. On this stack the
  verified route is the attach lock, not friction (see the Grasp section);
  a failed grasp is reported as a failure with its reason, never as success.
* Emergency words (`stop`/`halt`/`freeze`, un-negated) bypass the model —
  75.0% (9/12) of gold stops. The rest is the model, whose `stop`
  over-prediction (above) is concentrated on completion-sense
  "return/go back to base" and "put it down now" phrasing. Rewording
  `stop` fixes those only by moving them to `chat`/`ask_clarification`,
  which is why that change was measured and rejected (see "The third
  retune" above).
* **No self-location in the state.** No pose, no x/y, no yaw, no SLAM;
  `state.py` has `room` only, from the last scan's waypoint. So "where are
  you" is not answerable from what the robot knows: the self-location rule
  above makes it say that plainly (naming the last scanned room when there
  is one) instead of driving to look. Pose in the sim is ground truth from
  `/odom`; that is Gazebo's, not the robot's state, and there is no map
  beyond the four waypoints.

## Grasp and drop (grasp executor)

`sim/nav/grasp.py` executes `pickup`/`drop`. Shape chosen: **(a) a module**
(`grasp()`/`drop()`/`open_gripper()`/`close_gripper()`, sequenced and
importable by the executor) **with (b)'s hand-drivable spelling on top** —
`room_nav.dispatch` accepts `g:<object>`/`d:<object>` tokens beside `s`/`f`
and delegates. Files touched for this card: `grasp.py` (new), `actions.py`,
`execute.py`, `loop.py`, `room_nav.py` (menu + dispatch lines only),
tests, this README. `resolve.py` gating is untouched.

Measured hardware facts (live probes in the container):

* `/gripper_controller/joint_trajectory` commands `r_joint` (position);
  `l_joint` follows by `<mimic>` (-1x). Sign by TF finger axes:
  **`r_joint=0` closed, `±1.57` open**.
* Arm goals must be incremental (3 interpolated steps reached exactly;
  single jumps stalled). Wait-until-reached, never a fixed sleep — the
  `room_nav.set_arm` contract, mirrored.
* Trajectory goals are occasionally *lost* mid-session (accepted nowhere,
  joint never moves; republishing the same goal lands it; a header clock
  stamp *broke* a working open, so stamps stay 0 like room_nav's).
  `grasp.py` therefore settles DDS discovery at startup, republishes
  during waits, and retries close/open up to 3x — then fails loudly.
* **Friction does not hold tabletop objects on this stack.** At every
  pose that reaches reliably (`LOOK_DOWN`), closed fingertips sit at
  z≈0.385 — above a cup's centre (0.32) and top (0.36) — and closing at
  the table stance stalls at r≈1.57 on contact (teleporting away let the
  pending close complete instantly: measured). Deeper folded poses reach
  on the long-lived GUI instance but stall/wedge fresh headless ones.
  So `grasp()` tries a friction lift first (honestly, and it fails),
  then falls back to the **attach lock**: the grasp-time gripper→object
  offset is locked and re-posed on every arm move (plus a 0.15 s hold
  thread between moves), verified by an immediate fresh pose read.
  Gazebo Fortress 6.18's `DetachableJoint` plugin exists but must be
  declared in SDF (its file belongs to the graspable-objects card), so
  the lock is the attach route available without touching physics/world
  files. Every result names the method (`friction`|`attach`|`none`);
  a failed grasp is `ok=False` with a reason — never a silent no-op,
  and `loop.reply` says so.
* Stance is computed per object (`required_stance`): palm ≈0.31 m ahead
  of the base, base kept clear of the **whole static scene**, not just the
  table slab. `scene.furniture_blockers(x, y, ROBOT_HALF)` tests the base
  footprint against every `scene.FURNITURE` entry transcribed from
  `home_3areas.sdf` — the dining-table slab, `chair_a` and `chair_b`, the
  couch, the TV stand, the console, the station/crate/stool and the wall
  ring — and `required_stance` returns the first candidate with no overlap.
  Nothing is pasted into `grasp.py`: the furniture lives in `scene.py`, and
  `test_state.py` fails when the two drift apart.
* **Why this matters (the chair bug).** The old solver only tested the table
  slab, so `required_stance((-4.62, 0.42, 0.32))` returned
  `(-4.62, 0.9, -90.0)`. That point is `chair_a`'s own centre; the base
  footprint (half-extent 0.20) is x -4.82..-4.42, y 0.70..1.10 against the
  seat AABB x -4.80..-4.40, y 0.70..1.10 — total overlap. `robot.teleport`
  ignores physics and the chair is `<static>`, so the robot simply sat inside
  it while the grasp reported success. Same story for the fork at
  `(-4.62, -0.9, 90.0)` inside `chair_b`.
* The cup and fork are therefore **refused now, honestly**: no candidate
  stance (5 yaws × distances 0.44–0.50 m) is furniture-clear, so
  `required_stance` returns `None` and `grasp()` fails with
  `no furniture-clear stance reaches cup at (...) (blocked by chair_a,
  dining_table)` — the blocker is named, and the base is never teleported
  through furniture. Mid-table objects (the apple) fail the same way, blocked
  by the slab and `chair_b`. Reachable today: the console mug/toolbox
  (`(0.85, 1.3, 90.0)` / `(0.38, 1.3, 90.0)`), the couch items, the TV and the
  stand.

Live verification of the grasp *sequencer* (fresh headless instance, cup —
**measured before** the chair exclusion, when a chair-overlapping stance was
still returned; the sequence below is the one the code runs today, but the
stance is now refused):

```bash
# in the container, sim up (./sim/run.sh gui:=false)
cd /root/ros2_ws/src/robot_gazebo/nav
python3 -u grasp.py cup
# grasp cup: opened r=1.54
# grasp cup: close r=0.03 closed=True
# grasp pickup: {'ok': True, 'method': 'attach', 'reason': '',
#   'gripper': 0.0317, 'held': 'cup', 'object_pose': (-4.62, 0.42, 0.32),
#   'offset': (0.0, -0.2425, -0.0825)}
```

Gripper verified closed (r≈0.03) and the attach lock verified by an
immediate fresh pose read inside `grasp()` (offset held after an arm
move). Caveats measured live: delayed external pose reads are unreliable
after teleports (TF follows odom, not Gazebo teleports — the same
limitation `gen_dataset.py` documents), and late-session gripper goals
can still be lost on degraded instances; both surface as honest
`ok=False` failures, never as claimed successes. Drop on a healthy
instance: `d:cup` detaches, opens (verified r≈1.57), and the object
stays put while the arm moves away.

Tests: `test_grasp.py` (sequencer, fake robot: friction success, attach
fallback, loud failures), `test_execute.py` grasp-token tests (verdict
parsing, stamped state, failure→None), `test_loop.py` (verified grasp
executes and replies; failed grasp is `next='error'` and never claims
success; drop executes).

## Flash

"Flash" means two different things here, and only one exists on the hardware.

**Indicator LED (real hardware).** The controller board has addressable LEDs on
`/ros_robot_controller/set_led` (`LedState`: `id, on_time, off_time, repeat`).
That is the only light the robot physically has. It is a status indicator on
the chassis, so it does not illuminate the scene or help the camera:

```bash
python3 sim/nav/flash.py on --led --pose 0 0 0   # pulse the real LED
```

**Scene illumination (simulation).** `sim/nav/flash.py` drives Gazebo's
`light_config` service to add a light above the camera. There is a measured
limitation on this stack, **Gazebo Fortress 6.18**:

* a light created at runtime is accepted by the service (`data: true`) but does
  **not** change the rendered camera image: `diffuse` up to 20 at a 1 m
  standoff produced a change of less than one grey level, far below the ~40
  needed to be visible;
* editing the declared `sun` light does reach the sensor, but not reliably
  per-frame;
* the world's `<ambient>` is 1.0 1.0 1.0, which saturates the scene, so nothing
  can add brightness on top of it.

So the flash is honest about being a no-op for pixels:

```bash
python3 sim/nav/flash.py check
# sim flash reaches pixels: no (Gazebo Fortress 6.18 - see flash.py docstring)
```

`flash_on()` still reports `ok` (the command was accepted) and
`flash_effective()` tells the truth. `room_nav` only bothers with the scene
light when `SIM_FLASH_WORKS=1` is set, so set that if you port this to a
renderer where lights do work. The `f` command is there to prove the plumbing
end-to-end.

**Consequence for vision:** the detector must work under the ambient light that
is already in the world. It does, because the palette is calibrated against
rendered frames, not against a flash-lit exposure.

## Taking this to the real robot

This section used to describe the theory. It now describes the mechanism,
because most of what a hardware run needs is an environment variable rather than
a code edit - and each of those overrides has a test proving it reaches the
behaviour. The full procedure, the measurements a hardware run must take, and
the defects that block it are in
[`Docs/Hardware-Runbook.md`](../Docs/Hardware-Runbook.md).

**Status, plainly: nothing here has run on a physical JetRover.** The
`jetrover_humble_dev` container this repo drives is an x86_64 Gazebo
simulation (`uname -m` is `x86_64`, there is no `/proc/device-tree/model` and
no serial device for the controller board). `Docs/Technical-Report.md` Section X
Table II keeps "Physical JetRover hardware run" at **Outstanding** until a run
is actually executed; Runbook Section 6 is the procedure for it.

### The camera: topic, model, palette

Three things differ between the sim and the HiWonder stack. Each has an
override; unset, everything is the sim.

| Knob | Env var | Sim value | Hardware value |
|---|---|---|---|
| RGB topic | `ROBOT_CAMERA_TOPIC` | `/depth_cam/depth_cam` | `/depth_cam/rgb/image_raw` |
| depth topic | `ROBOT_DEPTH_TOPIC` | (none; the sim stream is rgb8) | `/depth_cam/depth/image_raw` |
| camera model | `ROBOT_CAM_HEIGHT_M`, `ROBOT_CAM_PITCH_DOWN_DEG`, `ROBOT_CAM_FORWARD_M`, `ROBOT_CAM_WIDTH`, `ROBOT_CAM_HEIGHT_PX`, `ROBOT_CAM_HFOV_DEG` | 0.450 m, 18.5 deg, 0.256 m, 640, 400, 60 deg | measure them |
| palette | `ROBOT_PALETTE` (JSON file) | built-in `detect.PALETTE` | a recalibration, if one is enough |
| lidar topic | `ROBOT_SCAN_TOPIC` | `/scan` | measure it: `ros2 topic list \| grep -i scan` (never measured on the HiWonder stack) |

```bash
# What a hardware run actually looks like, on the robot:
export ROBOT_CAMERA_TOPIC=/depth_cam/rgb/image_raw
export ROBOT_DEPTH_TOPIC=/depth_cam/depth/image_raw
export ROBOT_CAM_HEIGHT_M=0.450 ROBOT_CAM_PITCH_DOWN_DEG=18.5   # measure, do not copy
python3 sim/nav/room_nav.py --topic-only
# room_nav: camera topic /depth_cam/rgb/image_raw
# room_nav: camera model overridden: height 0.450 m, pitch 18.5 deg down, ...
```

`room_nav.py` prints the topic and the model it is using at startup, so the log
of a hardware run states what it actually read instead of what was intended.
`snap.py --topic` and `gen_dataset.py --topic` default through the same
`camera.py`, so pointing one at the real camera points all three.

**The paragraph this section used to carry was wrong.** It said the topic name
"appears in three places" and that pointing those at the real camera was
enough; `room_nav.py`'s subscription was a bare literal with no override at all.
That is fixed (`camera.py` is now the one owner) and pinned by
`test_portability.py::test_room_nav_uses_camera_module_not_a_literal`.

### The height envelope: an upper bound, and a lower heuristic

`geometry.SCENE_MAX_HEIGHT = 0.450` is a real, camera-derived **upper bound**,
now a named constant with a test asserting every waypoint target honours it.
The camera tops out at 0.569 m and, at the scan pose, its top edge only reaches
about 1.3 deg above horizontal, so anything above ~0.45 m on a surface is at
risk of being cut off.

The lower figure is **not** a hard band, and this section previously said it was
("roughly 0.25 m to 0.45 m"). Two committed, verified targets sit below 0.25 m -
the couch blanket at 0.240 m and the TV stand at 0.220 m - so the 0.25 m figure
was wrong for the scene that produced it. It is an *occlusion* heuristic: a low
object may fall below the frame or hide behind the near edge of a table or
couch, and how low depends on the surface. There is deliberately no
`SCENE_MIN_HEIGHT` constant; a test
(`test_no_lower_bound_constant_because_the_scene_violates_it`) records why, so
nobody can quietly add one the scene fails.

Practical consequence for real furniture: a standard 0.75 m dining table is
above this camera's whole usable band at the sim standoffs. Re-derive the
waypoints with `geometry.py` or raise the arm. The override above changes the
*model*, not the *standoff poses*, and both have to change together.

### What still blocks a hardware run

Recorded in Runbook Section 7 with fixes; summarised here so this section does
not imply the stack is portable when it is not:

* **`execute.sim_running()`** greps the literal `/depth_cam/depth_cam`, so the
  topic override does not reach the preflight that gates every drive (H-1).
* **`/odom` is the only pose source** - no seam, no alternative (H-4).
* **The transport is `docker exec` into a container that does not exist on a
  robot** (H-5). The failure is honest (`None` with a reason); the
  publish-based replacement (`--topic-only` plus `/room_nav/request`) already
  exists in the codebase.

Practical differences from the sim:

* **Static vs dynamic.** Most scene models are `static` (walls, floors,
  furniture, chairs), so bumping a chair stops the robot; the ten loose items
  are dynamic and *can* be pushed, knocked and picked up — see [Dynamic vs
  static](#dynamic-vs-static-and-the-gripper-precondition). Real objects get
  pushed and knocked over. Check the frame is still right after a bump; that
  is exactly what the `s` command is for.
* **Lens and lighting.** Sim objects are flat-shaded saturated primaries. Real
  ones are not. Palette colour matching will not survive them, which is the
  point to swap in a learned detector (see [what it cannot
  do](#what-it-cannot-do-and-why)). The pixel sizes above are the ceiling of
  what the camera resolves, not the expected accuracy.
* **What "the robot has onboard CV" means here.** The HiWonder examples
  (object classification, colour sorting, hand tracking) run on the Jetson from
  the same Dabai camera topic and are colour/Lab based, not a trained network.
  So a palette classifier is a fair stand-in, and the topic is the contract:
  anything that subscribes to it can be this project's detector.
* **Odom drift.** `drive_to` closes the loop on `/odom` only. It re-squares to
  the target heading at each stop, so small drift is absorbed, but a long
  real-world run wants wheel odometry calibrated or Nav2 behind the same
  waypoints.
* **The lidar guard is a leg-level stop, not collision avoidance.**
  `room_nav.py` subscribes to `/scan` and asks `sim/nav/lidar.py` before every
  control iteration whether the sector it is about to move into is clear. The
  beam is a single horizontal plane **0.157 m** above the floor (URDF:
  `base_footprint` -> `base_link` 0.1161 m -> `lidar_link` 0.0405 m), so it
  sees walls, chair legs, table legs, the couch base and `tv_stand`, and
  **cannot see the dining-table top (0.24-0.28 m), chair seats (0.16-0.20 m),
  the couch seat (0.16-0.22 m) or the TV (0.22-0.42 m)**. Clearance is 0.35 m
  from the base centre (`grasp.ROBOT_HALF` 0.20 m + 0.15 m margin), measured
  from the base centre rather than the sensor, which sits 0.090 m ahead of it.
  The sector follows the commanded `(vx, vy)`, not the heading, because the
  base is mecanum. A bearing outside the +/-83.8 deg sweep (a pure strafe) is
  reported as `uncovered` and driven anyway - a single-plane lidar cannot see
  behind itself, and refusing every strafe would fail every living-room leg.
  Refusals print `lidar guard refused to ...`, so a short stop is never
  silent. Four stops test the evidence: base 2/2, living couch 4/4, living TV
  4/4, kitchen 4/4, with no refusal on any demo leg.
  What it is not: no costmap, no Nav2, no planning around an obstacle, and no
  protection at a height the beam does not cross.

## Gotchas

* **Shadows are disabled** on the sun (`cast_shadows=false`). With them on, the
  low camera angle produced heavy moiré across the whole floor.
* **Floor tiles** sit at z = 0.0015 with 0.002 thickness. Thicker tiles z-fight
  with `ground_plane` and shimmer.
* The scene is **mostly** `static`, with ten deliberate exceptions:
  the loose tabletop/console/couch items are dynamic so a gripper can move
  them (see [Dynamic vs static](#dynamic-vs-static-and-the-gripper-precondition)).
  Furniture, walls, floors and chairs are still static — drive into a chair
  and the robot stops; it will not move the chair. But knock the apple and it
  *will* roll, and a scan afterwards should be re-checked (`s`) before being
  believed, because `detect.py` verifies against the nominal poses in
  `waypoints.py`/`scene.py`.
* Chairs live on the table's long sides. Placed on the ends they blocked the
  robot's approach to the table and filled the camera frame with backrest.
