# Hardware Runbook: taking Not-Dumb Robot to a physical JetRover

Status: **Phase 1 (hardware-free) complete. Phase 2 (on-robot) NOT run.**

`Docs/Technical-Report.md` Section I and Section X Table II carry two
outstanding items, and this document exists to move them and to say honestly
how far they moved:

| Report item | Where | Status after this document |
|---|---|---|
| "Physical JetRover hardware run \| Outstanding \| No hardware evidence in this report" | Section X, Table II | **Still Outstanding.** Section 6 is a procedure, not a result. |
| "Speech in ... verified by file round trip; human mic unverified" | Section X, Table II; Section VI-E | **Still unverified on human speech.** Section 3 records the real-microphone run that did happen, the one that could not, and the defect it found. |

Nothing in this document is a hardware measurement. Section 7 lists the
defects that Phase 1 *did* find, in the style of the report's Section VII.

## 0. Why Phase 2 could not run here (the finding, not an excuse)

The environment that produced this document has a container named
`jetrover_humble_dev`, and it is not a JetRover. Measured:

```
$ docker exec jetrover_humble_dev uname -m
x86_64
$ docker exec jetrover_humble_dev cat /proc/device-tree/model
cat: /proc/device-tree/model: No such file or directory
$ docker exec jetrover_humble_dev ls /dev/ttyUSB* /dev/ttyTHS* /dev/ttyACM*
ls: cannot access '/dev/ttyUSB*': No such file or directory   (all three absent)
$ docker exec jetrover_humble_dev hostname
work2
```

A Jetson reports `aarch64` in `uname -m`, has `/proc/device-tree/model`
(`NVIDIA Jetson Orin Nano` on the JetRover's carrier board), and has the
controller board on a serial port (`/dev/ttyTHS1` or `/dev/ttyUSB0`). All three
are absent, so this container is the Gazebo simulation on an x86_64 development
host - which is exactly what `sim/run.sh` starts. There is no wheel to drive,
no arm to move, and no camera but the simulated one.

That is the honest reason Phase 2 is a procedure here and not a log. Section 6
is written so a person standing next to a real robot can execute it without
re-deriving anything, and Section 6.6 states what must be recorded.

## 1. Sim-only assumptions: the audit

Every hard-coded assumption that only holds in the simulation, what it does on
a real JetRover, and what the code already does about it. "Configurable" below
means a supported override exists **and** a test asserts the override path
(Section 2 names the test); "Blocker" means it is not configurable and is
listed in Section 7.

### 1.1 Camera topic name

| | |
|---|---|
| **Value in sim** | `/depth_cam/depth_cam` |
| **Value on hardware** | `/depth_cam/rgb/image_raw`, plus `/depth_cam/depth/image_raw` |
| **What breaks** | Every subscriber gets zero frames. `room_nav.wait_ready()` blocks 30 s and exits "camera or odom never came up". `snap.py` prints "no frames on ...". `gen_dataset.capture` raises. |
| **What the code does** | `sim/nav/camera.py` owns both names (`SIM_RGB_TOPIC`, `HW_RGB_TOPIC`, `HW_DEPTH_TOPIC`) and resolves `ROBOT_CAMERA_TOPIC`. `room_nav.py`, `snap.py`, and `gen_dataset.py` all default through `camera.rgb_topic()`; none carries its own literal any more. `room_nav.py` logs `room_nav: camera topic <topic>` at startup so a hardware log names what it read. |
| **Status** | Configurable. Override: `ROBOT_CAMERA_TOPIC=/depth_cam/rgb/image_raw`. |
| **Verified** | Yes, including live in-container: with `ROBOT_CAMERA_TOPIC=/depth_cam/rgb/image_raw` the node printed `room_nav: camera topic /depth_cam/rgb/image_raw`. |
| **Residual blocker** | `execute.sim_running()` still greps the literal `/depth_cam/depth_cam` (Section 7, defect H-1). The topic is configurable; the *liveness check* that reads it is not. |

The README already documented this pair; this runbook adds that it is now a
mechanism with a test, not a comment.

### 1.2 The 0.45 m scene height envelope

| | |
|---|---|
| **Value in sim** | Objects must top out at or below 0.45 m; `sim/README.md` states a usable band of roughly 0.25 m to 0.45 m. |
| **What breaks on hardware** | Real furniture is the wrong height. A standard dining table is ~0.75 m; a sofa seat ~0.45 m. Objects on a 0.75 m table are outside the camera's vertical field of view at the sim standoffs, so a scan returns misses that look like "the object is not there". |
| **What the code does** | The upper bound is now `geometry.SCENE_MAX_HEIGHT = 0.450`, with a test asserting every waypoint target honours it and that `visible_z_range` actually reaches it at each standoff. There is deliberately **no** `SCENE_MIN_HEIGHT`: see defect H-2. |
| **Status** | Upper bound: named constant, tested. Lower bound: **documentation only, and wrong** - listed as a blocker. |
| **Verified** | Yes for the upper bound. The lower bound is a documented gap: `sim/README.md`'s 0.25 m excludes the couch blanket (0.240 m) and TV stand (0.220 m), both of which verify in committed proof frames. |

### 1.3 `CAM_HEIGHT` / `CAM_PITCH_DOWN` in `sim/nav/geometry.py`

| | |
|---|---|
| **Value in sim** | `CAM_HEIGHT = 0.450`, `CAM_PITCH_DOWN = 18.5 deg`, `CAM_FORWARD = 0.256`, `IMAGE_W/H = 640/400`, `HFOV = 1.047 rad` (59.99 deg), `FX = FY = 554.38`. Measured from `/tf` at the `LOOK_DOWN` arm pose. |
| **What breaks on hardware** | Every projection in `detect.verify_frame` is wrong, so verification reports misses and false hits. The standoff that put a whole surface in one frame no longer holds: a different height and pitch change both the visible height band and the pixels per object. The Dabai camera also has a different resolution and field of view from 640x400 / 60 deg, which changes `FX` and therefore the search-window size. |
| **What the code does** | `geometry.apply_camera_params(dict)` rebinds the model and recomputes `FX`/`FY`/`VCOV`/`HCOV`; `geometry.reset_camera_params()` restores the sim values; `geometry.camera_from_env()` reads `ROBOT_CAM_*`; `room_nav.py` applies the override in `__init__` and logs the effective model. The projection functions take `pitch_down=None`/`height=None` so a runtime override is actually observed (a plain `=CAM_HEIGHT` default would have frozen the sim value at import - defect H-3). |
| **Status** | Configurable. Override: `ROBOT_CAM_HEIGHT_M`, `ROBOT_CAM_PITCH_DOWN_DEG`, `ROBOT_CAM_FORWARD_M`, `ROBOT_CAM_WIDTH`, `ROBOT_CAM_HEIGHT_PX`, `ROBOT_CAM_HFOV_DEG`. |
| **Verified** | Yes, including live in-container: `ROBOT_CAM_HEIGHT_M=0.75 ROBOT_CAM_PITCH_DOWN_DEG=30` printed `room_nav: camera model overridden: height 0.750 m, pitch 30.0 deg down, 640x400, hfov 60.0 deg`. |
| **Residual blocker** | The override changes the *model*; it does not re-solve the *waypoints*. `waypoints.py`'s standoffs are only correct for the sim camera+furniture pair. Section 6.3 measures standoff accuracy because that is the assumption most likely to fail. |

### 1.4 Palette RGB values in `sim/nav/detect.py`

| | |
|---|---|
| **Value in sim** | 12 labels with RGB sampled from rendered Gazebo frames under the scene light, not the SDF literals: `apple (215,80,80)`, `cup (206,206,206)`, `plate (230,230,230)`, `fork (181,181,186)`, `tv (21,21,37)`, and so on. Matching uses `COLOUR_TOL = 30` LAB, `MIN_HIT_FRAC = 0.18`, `WINDOW_EXTENT = 0.08` m, `SEARCH_PX = 36`. |
| **What breaks on hardware** | These are flat-shaded, evenly lit primaries. A real apple is a mottled red with specular highlights and a shadow; a real white cup is anywhere from 170 to 250 grey depending on exposure. The LAB distance from a real object to these entries exceeds `COLOUR_TOL` for most pixels, so `MIN_HIT_FRAC = 0.18` is not reached and everything reports as MISS. The report predicts exactly this (Section III-A, Section IX, "Detection needs trained weights"). |
| **What the code does** | `detect.active_palette()` merges a `{"name": [r,g,b]}` JSON file named by `ROBOT_PALETTE` over the built-in table; `_score`/`_best_in`/`verify_frame` take the active palette, so the override reaches the actual verification. `snap.py` routes through the same function and `classify.merge_labels` shape-validates the file. The supported real fix is a trained detector behind the existing `detector.py` backend flag, not a recalibrated palette. |
| **Status** | Configurable (recalibration), and predicted to fail anyway. |
| **Verified** | The override path, yes: recolouring every label makes the committed kitchen frame report zero hits, which proves `verify_frame` reads the override and not the module constant. Whether the palette survives real textures is **not** testable here and is a Phase 2 measurement (Section 6.4). The report predicts it will not survive; that prediction is untested. |

### 1.5 Odometry-only pose

| | |
|---|---|
| **Value in sim** | `room_nav` closes the driving loop on `/odom` alone: `drive_to(tx, ty, tol=0.06)` and `turn_to(yaw, tol=0.05)`. `detect.verify_frame` is given the odom pose at capture time. `gen_dataset.py` explicitly refuses `/odom` for labelling and reads Gazebo's own state instead. |
| **What breaks on hardware** | Wheel odometry drifts. On a mecanum base, lateral slip while strafing is the dominant error and does not show up as wheel rotation, so the base can be 10-20 cm off after a few metres without the controller noticing. Two consequences: the robot stops off the waypoint (recoverable, because the verifier gets the *measured* pose), and `/odom`'s reported pose diverges from the physical pose (not recoverable, because the verifier then projects from a pose the camera was not at). Self-consistent drift - the controller believing it arrived - is the dangerous case. |
| **What the code does** | `drive_to` re-squares heading at each stop, which absorbs yaw drift. `verify_frame` takes the capture pose as an argument (`pose=`), so a better pose source is a caller change, not a rewrite. `detect.py --pose` and `snap.py`'s flags let a human supply a measured pose. There is **no** external pose source wired in (no AMCL, no Nav2, no fiducial). |
| **Status** | **Blocker.** Not configurable - no `ROBOT_ODOM_TOPIC`, no pose-provider seam. Listed as H-4. Section 6.3 measures the error rather than asserting it is fine. |

### 1.6 emulate-TTY / `docker exec` transport

| | |
|---|---|
| **Value in sim** | The host process (`loop.py`) and the robot (`room_nav.py`) talk through `docker exec`, with results in files: `execute.run()` launches a one-shot `room_nav.py <token>` under an in-container `timeout -k`, waits for `state_<stop>.json` in `/tmp/loop_captures`, and reads it back over stdout. `NAV_DIR` is `/root/ros2_ws/src/robot_gazebo/nav`. `CONTAINER` (default `jetrover_humble_dev`) and `DEFAULT_TIMEOUT = 300` are env-overridable. `room_nav.py` also has `--topic-only` mode and a TTY-aware stdin loop; `drive.sh` needs a real terminal for keyboard mode, which is why `tty_harness.py` exists for tests. |
| **What breaks on hardware** | The robot is a Jetson, not a container on the operator's laptop. `docker exec` has no target, so `execute.run()` returns `None` with "sim not running (no /depth_cam/depth_cam in the container)". Every drive request fails this way. Also: `room_nav.py` is launched by `execute.run` from the container's checkout, which does not exist on a robot, and the file-based return path assumes a shared filesystem a laptop-to-Jetson link does not give. |
| **What the code does** | The `dict | None` contract holds: a missing container is a reported failure, never a silent success and never an exception. `CONTAINER` is configurable. `room_nav.py --topic-only` is already usable as a long-lived node answering `/room_nav/request`, so a publish-based driver - the mode `execute.build_pub_command` and `require_subscriber` already support - is the natural hardware shape. |
| **Status** | **Blocker**, but the smallest one: the failure is honest and the replacement design already exists in the codebase (publish a token over DDS instead of `docker exec`). Listed as H-5. Section 6.2 uses `--topic-only` so the runbook does not depend on the container at all. |
| **Verified** | The failure mode, yes: pointed at a nonexistent container, `execute.run()` returns `None` with `last_error` naming the sim. That is the measured behaviour a hardware integrator will meet. |

### 1.7 Lidar obstacle guard (the beam is one plane)

| | |
|---|---|
| **Value in sim** | `room_nav.py` subscribes to `/scan` (`sensor_msgs/msg/LaserScan`, 270 samples over +/-1.46263 rad, 0.08..10 m, 10 Hz, `urdf/lidar.gazebo.xacro` -> `launch/ros_ign_bridge.launch.py`) and asks `sim/nav/lidar.py` before every control iteration of `drive_to`, and once at the start of `turn_to`, whether the sector it is about to move into is clear. Clearance is 0.35 m from the base centre (`grasp.ROBOT_HALF` 0.20 m + 0.15 m margin); the sector is +/-30 deg around the commanded `(vx, vy)`, because the base is mecanum and `drive_to` holds yaw while strafing. |
| **What the beam can see** | One horizontal plane **0.157 m** above the floor (URDF: `base_footprint` -> `base_link` 0.1161 m, `base_link` -> `lidar_link` 0.0405 m; TF in the running sim agrees: [0.090, 0.000, 0.157]). It sees walls (0..0.45 m), chair and table **legs** (0..0.16 / 0..0.24 m), the couch base (0..0.16 m), `tv_stand` (0..0.20 m), `base_console` (0..0.30 m), `base_stool` (0..0.40 m), `storage_crate` (0..0.28 m). |
| **What the beam cannot see** | The dining-table top (0.24..0.28 m), chair seats (0.16..0.20 m), the couch seat (0.16..0.22 m), the TV (0.22..0.42 m). So this is a **leg-level stop, not collision avoidance** - a chair is seen only while one of its legs crosses the beam, and the seat the robot would hit is above the plane. No costmap, no Nav2, no planning around an obstacle. |
| **What breaks on hardware** | Stage 1: the topic name is unverified. `/scan` is the sim's name by construction; the HiWonder A1 lidar's topic on the real robot has not been measured by anyone in this project. Stage 2: if the real lidar publishes at a different height (a lidar mounted higher will see tabletops, a lower one will not), the clearance means something different and the beam-height statement in `lidar.py` is wrong for that robot. Stage 3: `ROBOT_SCAN_TOPIC` unset and no publisher on `/scan` means every `drive_to` refuses with `absent` - which is the intended honest failure, not a silent blind drive. |
| **What the code does** | The topic is resolved through `lidar.scan_topic()` (`ROBOT_SCAN_TOPIC`, default `/scan`) and printed at startup, the same seam `camera.py` provides for the camera. A missing scan is reported `absent`, a scan older than 1.5 **sim** seconds `stale` (sim time, not wall time: the sim clock collapses when the physics jams, measured RTF 0.002 with the base wedged in a chair, and a wall-clock window would call a live sensor stale exactly when the robot is in trouble); the age is measured against the newest `/odom` stamp, which is the same Gazebo clock (the two were measured 6 ms apart). A bearing outside the +/-83.8 deg sweep is reported `uncovered` and driven anyway - a single-plane lidar cannot see behind itself and refusing every strafe would fail every living-room leg. `-inf` readings are dropped, not treated as contact: measured, a genuinely close wall reads **finite** (0.147 m at 0.147 m gap) while 14-ray `-inf` blocks appear in open space at a fixed pose (first draft treated `-inf` as contact and refused a legitimate drive to base). A sector with no usable reading at all is `uncovered`, never called clear. |
| **Status** | Configurable topic, verified in sim; the hardware topic is **unmeasured**. Refusals print `lidar guard refused to ...` and `do_stop` warns if a scan was taken from a refused pose, so a short stop is never silent. |
| **Verified** | Yes, live: the demo's two stop-4 legs still reach every stage with the guard active - base `2/2 objects found`, living couch `4/4 objects found`, living TV `4/4 objects found`, kitchen `4/4 objects found`, with no refusal on any leg. A genuine near wall is refused (`obstacle at 0.15 m, +0 deg off the travel direction: 0.24 m from the base centre is inside the 0.35 m clearance (beam plane 0.157 m up)`). The offline raycast of `sim/worlds/home_3areas.sdf` at z = 0.157 follows the live `/scan` to 0.10 m mean over all 270 returns, so the plane and offset match the shipped sensor. |

## 2. Proving the configurability, rather than claiming it

Every "Configurable" above is backed by a test in
`sim/nav/test_portability.py` (33 tests) that exercises the *override path*, not
just the presence of a variable. Run it host-only - no ROS, no robot:

```bash
.venv/bin/python -m pytest sim/nav/test_portability.py -q
# 33 passed
```

| Seam | Test that proves the override reaches the behaviour |
|---|---|
| Camera height/pitch | `test_override_moves_a_projection` - the same world point lands >20 px away once the model changes. `test_env_override_reaches_the_projection` - env dict to `CAM_HEIGHT`. |
| No stale default binding | `test_override_ignores_stale_default_arguments` - a point on the optical axis follows the *current* module height, and a point left at the old height lands elsewhere. This is the test that would have caught defect H-3. |
| Intrinsics | `test_override_recomputes_derived_intrinsics` - 1280x720 / 70 deg recomputes `FX`, `FY`, `VCOV`. |
| Partial override / reset | `test_partial_override_leaves_the_rest_alone`, `test_reset_restores_the_sim_camera_exactly` (bit-identical projection after reset). |
| Env parsing | `test_camera_from_env_reads_every_documented_variable`, `..._is_none_when_unset`, `..._rejects_garbage_loudly`. |
| Camera topic | `test_env_var_overrides_the_topic`, `test_blank_env_is_treated_as_unset`, `test_room_nav_uses_camera_module_not_a_literal`, `test_snap_uses_camera_module_not_a_literal`, `test_gen_dataset_capture_falls_back_to_the_module_name`. |
| Height envelope | `test_every_waypoint_target_respects_the_upper_bound`, `test_camera_actually_sees_the_upper_bound_at_every_standoff`, `test_no_lower_bound_constant_because_the_scene_violates_it`. |
| Palette | `test_verify_frame_actually_uses_the_override` - recolouring every label turns the committed kitchen frame's four hits into zero, which is only possible if `verify_frame` reads the active palette. Plus merge/validate/precedence tests. |
| Transport | `test_missing_container_is_a_reported_failure_not_a_hang`, `test_the_container_name_is_configurable`, `test_sim_liveness_still_greps_the_sim_topic` (pins the open blocker). |

Two of these were written expecting the code to be right and failed, which is
how defect H-2 was found. That is the point of the section: a claim with no
failing counterpart is a claim.

Suite state after this work, host, `pytest 9.2.0`:

```
254 existing tests  +  33 new portability tests  =  287 passed, 7 skipped
108 subtests passed
container: test_room_nav_stdin.py 11 passed
```

The 7 skips are the pre-existing opt-in/live/environment skips the report
records (Section VI-G) plus the proof-frame skip that only fires if a capture
is missing.

## 3. The microphone path: what was actually run

The report's second gap is that `stt.py` was only ever exercised with a
generated WAV. The task is to run it against a *real microphone capture*.
Machines here do have capture devices, so this was attempted.

### 3.1 Hardware present

```
$ arecord -l
card 1: WEBCAM [C270 HD WEBCAM], device 0: USB Audio [USB Audio]
card 2: PCH [HDA Intel PCH], device 0: ALC897 Analog [ALC897 Analog]
```

A Logitech C270 webcam microphone and the onboard analog capture both exist and
both record. `stt.py`'s recording seam is `arecord` (16 kHz mono S16_LE), so
this is exactly the device path `./sim/ask.sh --voice` uses.

### 3.2 Real capture through `stt.record()`, not a generated file

`stt.record()` was called directly - the real `arecord` code path, not a
fixture - and the resulting WAV handed to `stt.transcribe()`:

```
capture: /tmp/mic_real.wav  1 ch  16000 Hz  5.00 s  160044 bytes
transcript: ''
is_usable: False
```

**What this proves.** The recording half works end to end on real hardware: a
5.00 s, 16 kHz, mono, 160044-byte WAV came out of `arecord` on a real capture
device, through `stt.record()`, and `stt.transcribe()` read it without error.
That is further than "verified by file round trip" - the file was no longer
generated, it came off a microphone.

**What this does not prove.** No human spoke. A five-second clip of a quiet
room is, correctly, not usable speech, and `is_usable('')` returning `False` is
the safety gate doing its job, not a transcription. **Human speech into a
microphone remains unverified.**

### 3.3 The attempt to inject real speech failed, and that is recorded

An acoustic loop (Piper speaks, speaker to air, real microphone records) was
tried to get genuine spoken audio into the real capture device. It did not
work, and the way it failed is worth recording because it produced a misleading
result first:

* A/B test with a 1 kHz tone: the received 1 kHz band energy was **lower** with
  the tone playing than in the silence baseline (260702 vs 229122 arbitrary
  units) and RMS was *noisier* in the silent take (-24.9 dB vs -29.8 dB).
  Playback is not acoustically reaching the C270 microphone in this
  environment, so nothing can be injected that way.
* `snd-aloop` (a kernel loopback device) is not available:
  `modprobe: ERROR: could not insert 'snd_aloop': Operation not permitted`.
* Piping a synthesised signal through a virtual sink and reading it back is
  possible, but that is a *generated* signal again and proves nothing the
  report has not already proven.

### 3.4 A real defect found by doing this

Running the default device (no `ROBOT_STT_DEVICE`) four times while nobody
spoke produced:

```
rms  1050.3 | usable False | transcript '. . . . . .'
rms  1086.9 | usable False | transcript '... ... ... ... ... ...'
rms  1111.6 | usable False | transcript 'You'
rms  1192.3 | usable False | transcript ''
and once:  usable True  | transcript "I'm coming, I'm coming."
```

The fifth take returned `"I'm coming, I'm coming."` from a microphone with
nobody speaking, and `is_usable()` accepted it. That is a Whisper hallucination
on room noise that the hallucination blocklist does not contain, and it is a
real defect: it defeats the "a misheard command must never silently drive the
robot" gate. Recorded as H-6 in Section 7 with a proposed fix, not fixed here,
because the fix belongs in `stt.py` and is a behaviour change outside this
task's portability scope.

### 3.5 The command a human must run, and the expected output

Because human speech is still unverified, this is the exact procedure and the
exact pass condition. It is **not** marked done.

Preconditions: a microphone the robot's host can record from, the audio venv
(`./sim/setup_all.sh --skip vision,tts,ollama` builds it), and the sim up if the
sentence is going to drive (not needed for the transcription check alone).

```bash
# 1. Find the capture device (note card,device - e.g. 1,0 for a C270).
arecord -l

# 2. Prove the device records *and* has a human voice on it. Say
#    "go to the kitchen" while this runs.
arecord -q -t wav -f S16_LE -r 16000 -c 1 -d 5 \
        -D plughw:1,0 /tmp/check.wav
ffmpeg -hide_banner -i /tmp/check.wav -af astats -f null - 2>&1 \
       | grep -E 'RMS level dB|Peak level dB'
#   PASS: Peak near -6 to -12 dB AND RMS clearly above -20 dB while speaking.
#   FAIL: RMS below about -22 dB. Do not proceed - fix the device first.
#
#   Do NOT use a wide "RMS -20 to -30 dB" band as the pass test. Measured on
#   this host, a room with nobody speaking records at RMS -29.5 dBFS
#   (1101 on the 16-bit scale), i.e. inside a casual band. The level that
#   separates speech is PEAK, not RMS: room noise peaks around -17 dBFS
#   (peak ~4900) while speech pushes the peak toward full scale. Judge on
#   peak, treat RMS only as "is the device open at all".

# 3. Transcribe that real capture. This is the gap being closed.
.venv/bin/python sim/nav/stt.py /tmp/check.wav
#   PASS: the printed transcript contains "kitchen" (case-insensitive).
#   FAIL: empty, "(nothing)", or an unrelated sentence.

# 4. The full gated path: record through stt.record(), show, confirm.
ROBOT_STT_DEVICE=plughw:1,0 ./sim/ask.sh --voice --seconds 5
#   Expected interaction:
#     you (heard): go to the kitchen
#     run "go to the kitchen"? [y/N] y
#     <loop drives to the kitchen and prints one sentence>
#   PASS: the heard line matches what was said and the reply is one sentence.
#   A "(nothing)" transcript, a re-ask, or "I could not make that out" is a
#   FAIL to record, not a pass to explain away.

# 5. Record the negative case too - it is the safety property.
./sim/ask.sh --voice --seconds 5      # stay silent
#   PASS: "I could not make that out" / re-ask, and nothing drives.
#   FAIL: any transcript that passes the gate and a drive that follows
#         (defect H-6 is exactly this failure).
```

`ROBOT_STT_DEVICE` is `stt.py`'s documented device seam
(`default_record(..., device)` reads it), so no code change is needed to point
at the robot's own microphone.

## 4. The full round trip, step by step

This is the one spoken sentence end to end: host venv, container (or robot)
launch, topics to confirm, one utterance, and what a correct result looks like.
Section 4 is the same procedure for sim and hardware except where marked
**[hardware only]**.

### 4.1 Host setup

```bash
cd <repo>
./sim/setup_all.sh                 # all lanes; or --skip vision,tts,ollama for speech+decision only
./sim/setup_all.sh --cpu           # CPU-only torch builds (laya, vision)
```

This builds `.venv` (Laya), `.venv-vision`, `.venv-audio`, `.venv-tts` and
verifies ollama. It ends with a Piper -> Whisper round trip; if that prints
`round trip OK` the audio lanes are healthy. It is idempotent and it never runs
CUDA inference (see the GPU-contention note in its header).

### 4.2 Start the ROS side

**Sim:**

```bash
./sim/run.sh                       # terminal 1; add gui:=false for headless
```

**Hardware [hardware only]:** the robot's own bring-up replaces `run.sh`. On the
JetRover that is the HiWonder stack on the Jetson - there is no container and no
Gazebo. Then run the nav node on the robot, pointed at the hardware topics:

```bash
# on the robot (Jetson), ROS 2 Humble sourced
export ROBOT_CAMERA_TOPIC=/depth_cam/rgb/image_raw
export ROBOT_DEPTH_TOPIC=/depth_cam/depth/image_raw
# measure these before trusting them - see Section 6.3
export ROBOT_CAM_HEIGHT_M=<measured>     ROBOT_CAM_PITCH_DOWN_DEG=<measured>
export ROBOT_CAM_FORWARD_M=<measured>
python3 sim/nav/room_nav.py --topic-only   # answers /room_nav/request, no stdin needed
```

`--topic-only` is deliberate: it needs no TTY, so it can run under `nohup`, a
systemd unit, or an ssh session that will be closed.

### 4.3 Confirm the topics are publishing (do not skip)

A scan against a silent camera is a 30-second hang, not an error message. Check
before speaking. In the sim, run these inside the container
(`docker exec -it jetrover_humble_dev bash` then source ROS); on hardware, run
them on the robot.

```bash
ros2 topic list | grep -E 'depth_cam|odom|cmd_vel|joint_states'
ros2 topic hz /depth_cam/depth_cam        # sim:  ~32 Hz  (measured 28-32)
ros2 topic hz /depth_cam/rgb/image_raw    # hw:   publisher rate
ros2 topic echo --once /depth_cam/depth_cam --field encoding
#   sim must print: rgb8
#   hw  must print: rgb8   (the depth topic prints 32FC1)
ros2 topic echo --once /depth_cam/depth_cam --field width
#   sim must print: 640
ros2 topic echo --once /depth_cam/depth_cam --field step
#   sim must print: 1920
```

The camera `step`/`encoding`/`width` must agree with the camera model in force.
If `width` is not 640, `ROBOT_CAM_WIDTH`/`ROBOT_CAM_HEIGHT_PX` must be set or
every projection is scaled wrong. `room_nav` prints the model it is using on
startup; compare its numbers with these.

For the round trip's drive leg the node also needs `/odom` and publishes to
`/controller/cmd_vel` and `/arm_controller/joint_trajectory`. On hardware,
confirm those names on the HiWonder stack before assuming they match - they are
not configurable here (defect H-4 covers the pose source; the actuator topic
names are on the same list to verify).

### 4.4 One spoken sentence, end to end

```bash
# terminal 2, host
ROBOT_STT_DEVICE=<card,device> ./sim/ask.sh --voice --seconds 5
```

Say **"go to the kitchen"**. What a correct run looks like, line by line:

```
you (heard): go to the kitchen          <- transcript shown BEFORE anything moves
run "go to the kitchen"? [y/N] y        <- explicit confirmation
in the kitchen: centre (cup or fork or plate), centre (cup or fork or plate),
  centre (cup or fork or plate), centre apple          <- fresh state, 4 objects
I found cup, fork, plate and apple in the kitchen - which one did you mean?
```

The last line is the template reply asking a clarifying question, because a
scan that returns several objects ends in `ask_clarification` (`loop._decide_next`).
A single-object state would instead print "In the kitchen: centre apple." or a
Qwen worded sentence. Both are correct; the *shape* is what matters:

| Checkpoint | Correct | Wrong |
|---|---|---|
| Transcript shown before any motion | yes | robot moves before you confirm |
| Transcript matches what you said | yes | misheard word, or `(nothing)` |
| Confirm prompt appears | yes | it executed without asking |
| Drive completes | stops at the kitchen standoff | drifts, times out at 90 s, or never moves |
| Fresh state written | `state_kitchen.json`, `object_count` 4, `missing []` | `missing` non-empty, or no file |
| Reply | one sentence naming the room | "I could not get a fresh look" |

The typed path is the control:

```bash
./sim/ask.sh "go to the kitchen"        # no mic, same loop
```

### 4.5 Where the output lands

| File | Written by | Contains |
|---|---|---|
| `sim/captures/scan_kitchen.png` | `room_nav.scan` | the raw frame at the stop |
| `sim/captures/state_kitchen.json` | `room_nav.publish_state` | the state `loop` consumed |
| stdout | `loop.reply()` | the one sentence |

`execute.run()` copies these back from the container's `/tmp/loop_captures` for
the run that just happened. **[hardware only]** that copy-back does not exist -
see defect H-5; on hardware the files are already where `room_nav` wrote them.

## 5. Stop everything (read this before the robot drives)

The robot moves under this stack. Every command below stops motion first, then
tears down the software. Sections 6 and 4 both assume this section has been read.

### 5.1 Stop the robot immediately

Nearest stop wins. Try them in this order; the first one available is enough.

```bash
# 1. The nav node's own quit token - stops publishing, so the base coasts to a
#    halt on its controller's own stop behaviour.
ros2 topic pub --once /room_nav/request std_msgs/msg/String '{data: "q"}'

# 2. A zero Twist straight to the base. This is the fastest software stop and
#    it does not need room_nav to be alive.
ros2 topic pub --times 5 /controller/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.0}}'

# 3. Kill the nav node. On hardware, find it and stop it.
pkill -f room_nav.py

# 4. Physical: the JetRover's own power switch / e-stop. Always available and
#    always correct when the robot is moving and the software is not listening.
```

Notes that matter under stress:

* Ordering 1 before 2 is deliberate. If `room_nav` is mid-`drive_to`, a single
  zero Twist only stops it for one control cycle - it keeps publishing the next
  cycle. Either publish repeatedly (hence `--times 5`) or kill the node.
* `pkill -f room_nav.py` is safe in the sim (the node is a child of the
  launch) and on the robot; it does not touch `gazebo` or the controller
  manager.
* The arm keeps its last target. `set_arm` has already returned, so no new
  trajectory arrives; the arm holds. To park it, send the tuck pose:
  `ros2 topic pub --once /arm_controller/joint_trajectory
  trajectory_msgs/msg/JointTrajectory '{joint_names: [joint1,joint2,joint3,joint4,joint5],
  points: [{positions: [0.0, 0.833, 0.0, 0.833, 0.0], time_from_start: {sec: 2}}]}'`

### 5.2 Stop the stack

**Sim:**

```bash
# Ctrl-C in the ./sim/run.sh terminal, then confirm nothing is left:
pgrep -af 'ign gazebo|ros2 launch|room_nav.py'
docker exec jetrover_humble_dev pgrep -af 'ign gazebo|room_nav.py'
# If anything survives Ctrl-C (a known orphaning pattern), kill it by PID:
docker exec jetrover_humble_dev pkill -f 'ign gazebo'
```

**Hardware [hardware only]:**

```bash
pkill -f room_nav.py
pkill -f stt.py                  # only if a --voice run is wedged
# The HiWonder base bring-up is stopped by its own service/launch; if in doubt,
# cut power. A stopped raspberry-pi-class service is not worth guessing about
# while the robot can still move.
```

### 5.3 Stop the host lanes

```bash
pkill -f 'sim/nav/loop.py'       # the ask.sh REPL
pkill -f 'ollama'                # only if the prose lane must free VRAM
# audio lanes are subprocesses of loop.py; killing loop.py ends them
```

Nothing in the host lanes can move the robot once `room_nav.py` is dead: they
only print sentences and write files.

### 5.4 Rollback for a hardware attempt

If a hardware session went badly, put the tree back to the verified state and
prove it:

```bash
git status                       # expect only the files this work touched
.venv/bin/python -m pytest sim/nav -q --ignore=sim/nav/test_room_nav_stdin.py
#   expect 287 passed, 7 skipped
# unset every hardware override so the next sim run is the sim:
unset ROBOT_CAMERA_TOPIC ROBOT_DEPTH_TOPIC ROBOT_CAM_HEIGHT_M \
      ROBOT_CAM_PITCH_DOWN_DEG ROBOT_CAM_FORWARD_M ROBOT_CAM_WIDTH \
      ROBOT_CAM_HEIGHT_PX ROBOT_CAM_HFOV_DEG ROBOT_PALETTE ROBOT_STT_DEVICE \
      ROBOT_SCAN_TOPIC
```

The overrides are environment-only, so "rollback" is `unset`. No source edit is
needed to go back to the sim, which is the whole reason they are env vars.

## 6. Phase 2: the on-robot procedure (NOT run)

Every subsection below is a *procedure with a place to write the result*, not a
result. Where a number is expected it is marked `<fill in>`. Nothing here has
been executed against a JetRover. Running Section 6 is what would move Table
II's "Physical JetRover hardware run" row to Verified, and until it has been
run that row must stay Outstanding.

Prerequisite: read Section 5 first. The robot moves.

### 6.1 Prerequisites and the first thing to confirm

```bash
# On the robot - this is the check that proves it is a robot, not the sim.
uname -m                                  # expect: aarch64
cat /proc/device-tree/model               # expect: NVIDIA Jetson ...
ls /dev/ttyTHS* /dev/ttyUSB*              # expect: the controller board's serial port
```

If `uname -m` says `x86_64` or `/proc/device-tree/model` is missing, this is not
a JetRover and Section 6 does not apply - that is exactly the finding in
Section 0.

Record: `uname -m` = <fill in>, `/proc/device-tree/model` = <fill in>.

### 6.2 Bring-up checklist

1. Robot powered, controller board enumerated (`ls /dev/ttyTHS*`), base answers
   a small forward command and stops.
2. Camera publishing on the topic `room_nav` will actually be pointed at:
   `ros2 topic hz /depth_cam/rgb/image_raw` > 0.
3. Depth publishing: `ros2 topic hz /depth_cam/depth/image_raw` > 0.
4. `ros2 node list` shows the arm and gripper controllers; `ros2 topic list`
   shows `/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory`,
   `/joint_states`, `/odom`, `/controller/cmd_vel`. **Record the real names** -
   `room_nav.py` hard-codes `/controller/cmd_vel` and `/arm_controller/joint_trajectory`.
   If a name differs, that is a defect to record and fix in `room_nav.py`, not
   something an env var covers today.
5. Arm moves to `LOOK_DOWN` and the camera sees the target surface. This is the
   single most likely first failure: the real arm's joint limits, calibration,
   or payload may not match the sim's URDF.
6. `room_nav.py --topic-only` starts and prints its camera topic and camera
   model lines. Record both verbatim.

### 6.3 Measure standoff accuracy against the waypoint's nominal pose

The sim waypoints put the robot within ~6 cm of nominal (`detect.py` says so).
On hardware this is an assumption to test.

```bash
# At each waypoint, after the drive leg has stopped, read the pose the node used:
ros2 topic echo --once /odom --field pose.pose.position
# and compare with the nominal (x, y) in sim/nav/waypoints.py.
```

Procedure: drive to each of the four waypoints three times. For each arrival
record `(measured_x, measured_y, measured_yaw)` and subtract the nominal pose
from `waypoints.py`:

| Waypoint | Nominal (x, y, yaw) | Run 1 error | Run 2 | Run 3 | max abs error |
|---|---|---|---|---|---|
| kitchen | (-3.37, 0.00, 180 deg) | <fill in> | <fill in> | <fill in> | <fill in> |
| living_couch | (4.52, -0.12, -90 deg) | <fill in> | <fill in> | <fill in> | <fill in> |
| living_tv | (4.50, 0.55, 90 deg) | <fill in> | <fill in> | <fill in> | <fill in> |
| base | (0.61, 0.83, 90 deg) | <fill in> | <fill in> | <fill in> | <fill in> |

Pass condition, stated up front so it cannot be argued after the fact: lateral
error under 0.10 m and heading error under 5 deg at every arrival, over three
runs each. The sim controller's own tolerance is 0.06 m / 0.03 rad; real
odometry slipping on a mecanum base is expected to do worse, and the number is
the measurement, not a target.

Also record the *verification* outcome per arrival - `detect.verify_frame`'s
found/total for the waypoint - because a pose that is inside this tolerance but
outside the verifier's 36 px search window produces misses that look like
missing objects.

### 6.4 Does the palette survive real textures? (the report predicts: no)

`Docs/Technical-Report.md` Section IX predicts the colour lane will not survive
real objects. This tests that prediction, and a negative result is a valuable
result.

```bash
# One clean frame per surface, with the arm at LOOK_DOWN, no edits:
python3 sim/nav/snap.py --topic /depth_cam/rgb/image_raw \
        --out /tmp/hw_kitchen.png --raw
python3 sim/nav/detect.py /tmp/hw_kitchen.png --waypoint kitchen \
        --pose <measured_x> <measured_y> <measured_yaw_deg>
python3 sim/nav/classify.py /tmp/hw_kitchen.png
```

Record per surface:

| Surface | Expected | `detect.py` found | `classify.py` found | Palette survived? |
|---|---|---|---|---|
| kitchen | cup, plate, apple, fork | <fill in>/4 | <fill in> | <fill in> |
| living_couch | remote, cushion, dog, blanket | <fill in>/4 | <fill in> | <fill in> |
| living_tv | tv, stand, tv, tv | <fill in>/4 | <fill in> | <fill in> |
| base | toolbox, mug | <fill in>/2 | <fill in> | <fill in> |

Then, *only if* the answer is "partially", try a recalibration and say whether
it helped:

```bash
# sample true colours from the frame, write them as JSON, retry
python3 sim/nav/classify.py /tmp/hw_kitchen.png --sample <u> <v>
echo '{"cup": [r, g, b]}' > /tmp/pal.json
ROBOT_PALETTE=/tmp/pal.json python3 sim/nav/detect.py /tmp/hw_kitchen.png \
        --waypoint kitchen --pose <x> <y> <yaw>
```

The prediction under test is that per-label recalibration helps a little and a
*trained* detector is required for a usable result. If recalibration gets all
four surfaces to 100%, the report's prediction is wrong and should say so.

### 6.5 Real decision latency: Jetson versus host

The report's decision-latency figures are host (RTX 4090) numbers: 0.012-0.032 s
per decision loaded, CPU median 0.508 s. The Jetson is the interesting device
because that is where the robot's own compute runs.

```bash
# On the Jetson, in the Laya venv, over the committed fixture:
python3 sim/nav/decide.py "What's cooking?" --state sim/captures/state_kitchen.json
# repeat 10x and record the `latency` line each time; same again with --device cpu.
# Same command on the host, same 10x, for the comparison.
```

| Device | median decision | min | max | notes |
|---|---|---|---|---|
| Jetson (GPU) | <fill in> | <fill in> | <fill in> | |
| Jetson (CPU) | <fill in> | <fill in> | <fill in> | report: 0.508 s host CPU |
| Host RTX 4090 | <fill in> | <fill in> | <fill in> | report: 0.012-0.032 s |

Record the *turn* latency too, not just the decision: the report's live turn was
91.2 s of drive+scan. On hardware the drive speed, the arm's travel time, and
the camera's auto-exposure settle all differ, so record the wall-clock of one
full `ask.sh "go to the kitchen"` turn and split it into drive, arm, settle, and
reply.

### 6.6 What to record, and what makes this row Verified

The deliverable of a real Phase 2 run is a *defect list* in the style of the
report's Section VII: what broke, the evidence, and the fix. A run with no
defects recorded is almost certainly a run that did not measure anything.

Minimum record for each of the three measurements above plus the round trip:

* the command, verbatim;
* the exact output, verbatim (log excerpts, not paraphrase);
* the pass/fail against the condition stated before the run;
* for each failure: symptom, cause, fix, and the test that now pins the fix.

Turn Table II's row to **Verified** only when Sections 6.2-6.5 have all been
executed on a physical JetRover and their numbers recorded. A partially executed
Phase 2 is recorded as "Verified with limits" with the untested parts named -
the report already uses that wording for the grasp executor (Section X).

## 7. Defects found by doing the portability work

In the style of `Docs/Technical-Report.md` Section VII. Each entry is a defect
that *running the work* exposed, with the evidence that exposed it. None is a
hardware result; all were found on the host or in the x86_64 container, and
several are precisely the ways a hardware run would fail.

### H-1. The sim liveness check ignores the configurable camera topic

**Symptom.** `ROBOT_CAMERA_TOPIC=/depth_cam/rgb/image_raw` re-points
`room_nav.py`, `snap.py`, and `gen_dataset.py` correctly, but
`execute.sim_running()` still greps for the literal `/depth_cam/depth_cam`. On
hardware - where the camera topic *is* the hardware one - the preflight that
gates every drive request reports "sim not running" and no action executes.

**Evidence.** `sim/nav/execute.py:265`:
`return '/depth_cam/depth_cam' in (proc.stdout or '')`. Pinned by
`test_portability.py::TestTransport::test_sim_liveness_still_greps_the_sim_topic`,
which asserts the literal is still there so the defect stays visible.

**Cause.** `sim_running()` predates `camera.py` and conflates "a camera topic
exists" with "the sim is up".

**Fix (not applied).** Either rename it to what it means
(`camera_topic_present()`) and match on `camera.rgb_topic()`, or split the two
questions - a hardware run does not need to prove a sim is running.
`camera.is_sim_topic()` already exists as the predicate the fix would use. Not
applied because `execute.py` sits on the `loop.step` execution path the task
asked not to change in behaviour, and the correct fix is a rename plus a
signature decision, not a one-line edit.

**Status.** Open blocker. Blocks every hardware drive request through
`execute.run()`.

### H-2. The documented 0.25 m lower bound is not what the scene obeys

**Symptom.** `sim/README.md` states the usable band is "roughly 0.25 m to
0.45 m". A test written to pin that as a constant failed twice: the couch
blanket's target is at **0.240 m** and the TV stand's at **0.220 m**, and both
verify in the committed proof frames (`test_detect.py` finds them). The
documented floor is wrong for the scene that produced it, by 3 cm.

**Evidence.** `test_portability.py::TestHeightEnvelope::
test_no_lower_bound_constant_because_the_scene_violates_it` asserts the lowest
verified target is exactly 0.220 m and that no `SCENE_MIN_HEIGHT` exists. The
failure that found this read:
`living_couch target blanket at z=0.2400 is outside the 0.250..0.450 envelope`.

**Cause.** The 0.25 m figure is an *occlusion* heuristic (a low object may hide
behind the near table edge), not a camera limit, and it was written as if it
were a hard band. Different surfaces obscure differently, so no single number
expresses it.

**Fix.** The upper bound became `geometry.SCENE_MAX_HEIGHT = 0.450` with a test
(the camera-derived one, which *is* a hard limit). No lower-bound constant was
invented, because inventing one would have made the scene fail its own test.
`sim/README.md` is reworded as part of this work.

**Status.** Upper bound closed (constant + test). Lower bound: documentation
corrected, no code constant, by design.

### H-3. `geometry.py` bound the sim camera into every function signature

**Symptom.** Adding `apply_camera_params()` did not change what `project()`
returned. With the module height overridden to 1.2 m, a point on the optical
axis still projected as if the camera were at 0.450 m.

**Evidence.** `def project(point, cam_xy, yaw, pitch_down=CAM_PITCH_DOWN,
height=CAM_HEIGHT)` - Python evaluates those defaults once, at import. Same for
`in_frame`, `pixel_size`, `floor_hit`, `visible_z_range`.

**Cause.** Default-argument binding, invisible until something mutates the
module value. It is the class of bug a "just edit CAM_HEIGHT" instruction
cannot survive: the docs said "only CAM_HEIGHT and CAM_PITCH_DOWN change", and
at that point they could not.

**Fix.** Applied. The projection functions now default to `None` and read the
module value at call time; `test_override_ignores_stale_default_arguments` pins
it. This is the most important fix in the portability work: without it the
camera override was decorative.

**Status.** Fixed and tested.

### H-4. There is no pose source other than `/odom`

**Symptom.** Nothing in the stack can be told to use a better pose. `room_nav`
subscribes to `/odom` with a literal topic name and feeds that pose to
`detect.verify_frame`; there is no env var, no seam, no alternative.

**Evidence.** `room_nav.py:121` `self.create_subscription(Odometry, '/odom', ...)`.
`grep` for `ROBOT_ODOM`, `AMCL`, `nav2` in the tree finds nothing.

**Cause.** In the sim, `/odom` *is* ground truth because Gazebo integrates it
from the physics engine. That does not transfer.

**Fix (not applied).** Add a transform lookup (`tf2` base_link -> map) or a
`ROBOT_POSE_TOPIC` seam. The verifier already accepts a `pose=` argument, so the
seam is one layer above where the verifier reads it. Not built because it needs
a decision on whether the robot has a map frame at all - on a bare HiWonder
stack it may not.

**Status.** Open blocker. Measured, not fixed - Section 6.3 quantifies the error
rather than this document assuming it is tolerable.

### H-5. The transport has no non-container mode

**Symptom.** `execute.run()` cannot address a robot. Its first act after building
a token is `sim_running(container)`, then `docker exec` into `NAV_DIR`. On a
Jetson there is no container and no such directory.

**Evidence.** Measured against a nonexistent container:
`sim_running('no_such_container_xyz')` is `False`, and `execute.run(...)`
returns `None` with `last_error == 'sim not running (no /depth_cam/depth_cam in
the container; start it with ./sim/run.sh)'`. Pinned by
`test_missing_container_is_a_reported_failure_not_a_hang`.

**Cause.** The host/container split was the right shape for a simulation on a
laptop. A robot is one machine.

**Fix (not applied).** The publish-based driver is half-built:
`execute.build_pub_command()` and `execute.require_subscriber()` exist, and
`room_nav.py --topic-only` is a node that answers `/room_nav/request` with no
TTY. The fix is a `ROBOT_TRANSPORT=exec|dds` switch that, in `dds` mode,
publishes the token and reads the state from a shared path or a state topic. Not
applied because it changes `execute.run()`'s behaviour, which the task excluded.

**Status.** Open blocker. The failure mode is honest (a reported `None`, never a
silent success), which makes it the least urgent blocker - it fails loudly and
the replacement design already exists.

### H-6. A Whisper hallucination gets past the "nothing run on noise" gate

**Symptom.** With no human speaking, four of five real microphone captures were
correctly refused, but one produced the transcript `"I'm coming, I'm coming."`
and `stt.is_usable()` returned **True**. That transcript would be shown, and if
confirmed would reach `loop.step()` - a room-noise burst becoming a command.

**Evidence.** Section 3.4, the five-run table. `is_usable` is
`stt.py:196-219`; `_HALLUCINATIONS` is a fixed set of nine phrases which does
not include this one.

**Cause.** The gate refuses empty text, punctuation-only text, nine specific
Whisper boilerplate phrases, and long word-salad. `"I'm coming, I'm coming."` is
short, has repeated words (so it reads as language), and is not on the
blocklist, so it passes all four tests.

**Fix (not applied - a behaviour change in `stt.py`, outside this task's scope).**
Two candidates, in order of preference:

1. **An energy floor.** `arecord` already produces the samples, so the level is
   available without any new dependency. Measured on this host, an empty room
   sits at **RMS 1050-1190 (about -29.5 dBFS), peak ~4900 (-17 dBFS)**. That is
   the floor the gate should refuse below.

   **Use peak, not RMS, as the discriminator.** This is measured, not assumed:
   room noise at -29.5 dBFS RMS is loud enough to defeat a naive RMS threshold,
   and it is exactly the noise band that produced the `"I'm coming"` transcript.
   Peak separates the two cases cleanly because speech pushes the peak toward
   full scale while room noise does not. An RMS-only gate would have to sit so
   high it started refusing quiet speech.
2. **Extend `_HALLUCINATIONS`** with this phrase and its variants - cheap, but it
   is a blocklist and the next hallucination is not on it.

The confirm prompt in `loop._main` is the backstop that kept this from moving
the robot unattended today, which is why it is a defect rather than an incident:
the gate failed, but a human confirmation still stood between the transcript and
a drive.

**Status.** Open defect. Found by Phase 1; belongs to a `stt.py` card.

### H-7. `sim/README.md` claimed a mechanism that did not exist

**Symptom.** "The topic name appears in three places: `room_nav.py` subscribes
to it, `snap.py` takes `--topic`, and `gen_dataset.py` takes `--topic`. Point
those at the real camera and nothing else changes." True of two of the three;
`room_nav.py`'s subscription was a literal with no flag or env var at all.

**Evidence.** Before this work, `room_nav.py:122` read
`create_subscription(Image, '/depth_cam/depth_cam', ...)` with no override, and
there was no `--topic` on its CLI.

**Cause.** Documentation written from the intent rather than the code.

**Fix.** Applied. `camera.py` names both stacks; `room_nav.py` resolves its
subscription through `camera.rgb_topic()` and prints the result; `snap.py` and
`gen_dataset.py` default through the same function. Pinned by
`test_room_nav_uses_camera_module_not_a_literal` (a source-level assertion,
because `room_nav` imports `rclpy` and cannot be imported host-only).

**Status.** Fixed and tested. This is the defect that motivated `camera.py`: the
README's claim was the specification, and the code did not meet it.

### H-8. The hardware lidar topic has never been measured

**Symptom.** `lidar.scan_topic()` defaults to `/scan`, which is the sim's name
by construction (`urdf/lidar.gazebo.xacro` publishes `scan`;
`launch/ros_ign_bridge.launch.py` bridges it to `/scan`). On the HiWonder
stack the A1 lidar's topic has not been listed by anyone in this project, so
whether it is `/scan` there is an assumption, not a measurement.

**Fix applied (the seam).** `ROBOT_SCAN_TOPIC` overrides it and
`room_nav.py` prints `room_nav: lidar topic <topic>` at startup, so a hardware
log names what it subscribed to - the same pattern as `ROBOT_CAMERA_TOPIC`.

**Fix not applied (the measurement).** Run `ros2 topic list | grep -i scan` on
the robot and either confirm `/scan` or export the measured name. Until then,
an unset `ROBOT_SCAN_TOPIC` on a stack that publishes the lidar under another
name makes every `drive_to` refuse with `absent` - honest, but a refusal the
robot did not need.

**Also unmeasured: the beam height on the real robot.** `lidar.py` states the
beam is 0.157 m up from the URDF of this sim. A real lidar mounted higher sees
tabletops; mounted lower it does not. The docstring and the `1.7` table above
name what this plane can and cannot see, and that statement is only true for
the geometry it was measured on.


## 8. What changed, and what did not

Changed (all host-side, all tested, no behaviour change to
`grasp.py`/`execute.py`/`loop.py`/`resolve.py`):

| File | Change |
|---|---|
| `sim/nav/camera.py` | **new** - the sim/hardware topic pair and the `ROBOT_CAMERA_TOPIC` / `ROBOT_DEPTH_TOPIC` / `ROBOT_PALETTE` resolution, stdlib only so it is host-testable. |
| `sim/nav/geometry.py` | `apply_camera_params` / `camera_params` / `reset_camera_params` / `camera_from_env`; `SCENE_MAX_HEIGHT = 0.450`; projection functions read the module model at call time instead of binding it as a default. Sim defaults unchanged, bit-identical projection after reset. |
| `sim/nav/detect.py` | `active_palette()` and `palette=` threaded through `_score` / `_best_in` / `verify_frame`, so `ROBOT_PALETTE` reaches verification. |
| `sim/nav/room_nav.py` | subscribes to `camera.rgb_topic()` instead of a literal; applies `ROBOT_CAM_*` and prints the topic and model at startup. Drive/scan logic untouched. |
| `sim/nav/snap.py` | `--topic` defaults through `camera.rgb_topic()`; palette through `active_palette()`. |
| `sim/nav/gen_dataset.py` | `--topic` and `capture()` default through `camera.rgb_topic()`. |
| `sim/nav/test_portability.py` | **new** - 33 tests proving each override path. |
| `Docs/Hardware-Runbook.md` | this document. |
| `sim/README.md` | "Taking this to the real robot" now describes the mechanism, not the theory; the 0.25 m lower bound reworded per H-2; the topic paragraph corrected per H-7. |

Not changed, on purpose: `grasp.py`, `execute.py`, `loop.py`, `resolve.py`
behaviour. The two blockers that live in those files (H-1 and H-5, both in
`execute.py`) are recorded with fixes rather than patched, because patching them
changes the execution path this task was told to leave alone.

Not claimed: anything about a physical JetRover. Section 0 explains why, Section
6 says how to get it, and `Docs/Technical-Report.md` Section X Table II keeps
"Physical JetRover hardware run" at **Outstanding**.

## 9. Next work, indexed by what actually blocks it

Section 7 is the defect detail; this is the routing table. An item is
*actionable* only if it can be finished and verified in this tree without a
robot, a microphone, or a design decision from a human.

| Item | Actionable here? | Blocked on | Where |
|---|---|---|---|
| **H-6** mic energy floor | **Yes** - code + test, measurement is in hand | nothing | Section 7 H-6 |
| **H-1** liveness greps a literal | **Yes** - one function in `execute.py` | a decision: rename vs split (see below) | Section 7 H-1 |
| **H-5** no non-container transport | No | a design decision: `ROBOT_TRANSPORT=exec\|dds` | Section 7 H-5 |
| **H-4** `/odom` only | No | does the robot have a map frame at all? | Section 7 H-4 |
| **H-8** hardware lidar topic unmeasured | No | a physical robot: `ros2 topic list \| grep -i scan` | Section 7 H-8 |
| **Phase 2** hardware measurements | No | a physical JetRover | Section 6 |
| **Human speech check** | No | a person with a microphone | Section 3.5 |

### Why H-1 needs a decision before it is a one-line fix

`sim_running()` is called in two different senses: "is the simulation up" (a
host-side preflight) and "is a camera topic present" (what the function actually
tests). On hardware the first question is meaningless and the second is the real
one. Renaming it `camera_topic_present()` and matching `camera.rgb_topic()` is
the smaller change but it silently changes what `execute.run()` means by
"running"; splitting the two questions is more honest but touches callers. Both
are behaviour changes to a file a previous task deliberately froze, so this
needs to be picked, not assumed.

### Ordered recommendation

1. **H-6.** It is the only open item that is a safety defect rather than a
   missing feature, the evidence is measured, and the fix is contained: a level
   gate in `stt.py` plus two tests. It does not touch the four frozen files.
2. **H-1**, once the rename-vs-split decision is made.
3. **H-5**, once a transport shape is chosen. This is the gate on Phase 2 - until
   it lands, `execute.run()` cannot address a robot at all.
4. **H-4**, once a pose source is chosen.
5. **Phase 2** and the **human speech check** whenever the hardware and a person
   are in the same room as the robot.

Nothing in this list changes `Docs/Technical-Report.md` Section X Table II until
Phase 2 runs. That is deliberate.
