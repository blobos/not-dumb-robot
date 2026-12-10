# Three-area home scene for JetRover

A Gazebo Fortress world for the JetRover mecanum base with three connected
rooms and placeholder objects the robot camera can actually see.

```
+-----------+  +-----------+  +-------------+
|  KITCHEN  |  | HOME/BASE |  | LIVING ROOM |
|  x -6..-2 |  |  x -2..2  |  |   x 2..6    |
+-----------+  +-----------+  +-------------+
  [2] dining table      [1] console      [3] couch: remote cushion dog
      cup plate apple                       blanket
      fork                              [3] tv on stand
```

`[1] [2] [3]` are the navigation stops — see
[Navigation](#navigation-drive-to-a-room-and-scan-it).

## Quick start

```bash
./sim/run.sh            # terminal 1: opens Gazebo, takes ~1 minute
./sim/drive.sh          # terminal 2: keyboard control, then Ctrl-C to stop
```

That is all you need. `run.sh` raises the Gazebo window for you and points the
GUI camera at the robot, so you should see it as soon as the world loads.

**If you see no window**, it is not a failed launch — GNOME opens it behind
your other windows. `run.sh` raises it automatically; if it still ends up
hidden (or you pressed something), run `python3 sim/raise_window.py`, or pick
"Gazebo" from the window switcher (`Super`+`Tab`).

See [Running it](#running-it) for the details.

## The height constraint

The robot camera sits on the end of the arm, and even fully extended it never
gets higher than **0.569 m** above the floor (0.534 m when it is not pitched
up). So the whole scene is built inside a **0.45 m** envelope:

* walls are 0.45 m tall — the robot sees over them into the neighbouring rooms;
* every piece of furniture tops out at or below 0.45 m;
* every loose object sits on a surface below that.

This is why the furniture looks low and flat. It is deliberate: anything taller
would put objects outside the camera's view or hide them behind their own
furniture. If you add models, keep them under 0.45 m or the camera will not see
the room the same way.

0.45 m is the **ceiling**, though, not the whole rule — there is a floor to the
band as well. See [Taking this to the real
robot](#taking-this-to-the-real-robot) for the usable range and why.

## Rooms and objects

Kitchen (x `-6..-2`), base (x `-2..2`), living room (x `2..6`); all rooms span
y `-2..2`. Dividers at x = -2 and x = 2 have 1.8 m doorways on y = 0, wide
enough for the robot to drive through without clipping.

### Kitchen

| Model | Pose (x y z) | Notes |
|---|---|---|
| `dining_table` | -4.6 0 0 | 1.2 x 1.4 m top, surface z = 0.28 |
| `chair_a` / `chair_b` | -4.6 ±0.9 0 | on the table's long sides, facing in |
| `table_cup` | -4.62 0.42 0.32 | white cylinder |
| `table_plate` | -4.62 0.14 0.29 | white disc |
| `table_apple` | -4.62 -0.14 0.325 | red sphere |
| `table_fork` | -4.62 -0.42 0.2875 | grey bar |

### Living room

| Model | Pose | Notes |
|---|---|---|
| `couch` | 4.5 -1.5 0 | seat top z = 0.22, backrest z = 0.34 |
| `couch_remote` | 4.0 -1.45 | black block |
| `couch_cushion` | 4.35 -1.5 | yellow block |
| `couch_dog` | 4.72 -1.45 | brown block |
| `couch_blanket` | 5.0 -1.5 | teal flat slab |
| `tv_stand` | 4.5 1.6 0.10 | top z = 0.20 |
| `tv` | 4.5 1.6 0.32 | dark panel |

The four couch items are the interchangeable set — swap their poses/colours
freely, they are all plain boxes.

### Home / base

| Model | Pose | Notes |
|---|---|---|
| `base_station` | -1.3 1.3 0.12 | green charging dock |
| `storage_crate` | -1.3 -1.3 0.14 | tan crate |
| `base_console` | 0.6 1.78 0.15 | low shelf, top z = 0.30 |
| `console_toolbox` | 0.38 1.78 0.35 | red block on the console |
| `console_mug` | 0.85 1.78 0.345 | yellow cylinder on the console |
| `base_stool` | -0.5 1.1 0.20 | blue cylinder |

## Running it

Two scripts, two terminals. `run.sh` installs the scene into the container first
(`install.sh`) and then launches it.

```bash
# terminal 1 - starts Gazebo in a window, leave it running
./sim/run.sh

# terminal 2 - drive with the keyboard (i forward, , back, j/l turn, k stop)
./sim/drive.sh
```

Wait for the robot to appear (about a minute). `run.sh` raises the Gazebo
window when it appears and aims the GUI camera at the robot, so the robot stays
in frame while you drive. `./sim/drive.sh` is stock `teleop_twist_keyboard`,
remapped to `/controller/cmd_vel`. Hold Shift for `I J K L` to strafe — this
base is mecanum, so it slides sideways without turning. Run
`./sim/drive.sh nav` instead for the room menu (`1` base, `2` kitchen,
`3` living room, `s` scan, `q` quit).

`drive.sh` needs an interactive terminal for the keyboard mode (the teleop node
reads raw keystrokes), so run it directly in a terminal window rather than from
a script or pipe. `./sim/drive.sh nav` has no such restriction.

If the Gazebo window does not open, pass `gui:=false` to `run.sh`; everything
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

`run.sh` also runs `xhost +si:localuser:root` first: the container runs as root
but talks to your desktop X server, which otherwise refuses it with
`qt.qpa.xcb: could not connect to display` and the GUI dies while the server
keeps running.

GNOME will not give focus to a window opened by a background process, so the
Gazebo window lands behind everything and looks like a launch failure. After
starting the launch, `run.sh` runs `sim/raise_window.py` to find the window and
raise it, and calls the `/gui/follow` service so the camera tracks `robot`.
Both are harmless no-ops if they cannot run.

It takes roughly a minute to spawn everything and bring controllers up.
`moveit_unite:=true` is passed through to `spawn_model.launch.py` if you want
MoveIt. (The stock `worlds.launch.py` also declares a `nav` argument, but it is
a no-op — nothing consumes it — so this launch file does not carry it over.)
Navigation here comes from `sim/nav/room_nav.py`, below.

### Headless (no Gazebo window)

`gui:=false` starts only the physics server (`ign gazebo -s`). The camera still
renders, because sensors run in the server process — this is the reliable way
to run on a machine with no working GPU/OpenGL, or over SSH:

```bash
./sim/run.sh gui:=false
```

Verified headless: 26 models spawn, `/depth_cam/depth_cam` publishes ~19-30 Hz,
no OpenGL errors.

Override `CONTAINER=` or `WS=` in `install.sh` if your environment differs.

## Navigation: drive to a room and scan it

`sim/nav/room_nav.py` gives the robot three numbered destinations. Reaching a
destination *is* the scan — one camera frame per surface, so detection never
has to run continuously while the robot drives.

```
Commands
  1  return to base
  2  go to kitchen
  3  go to living room
  s  scan here (capture, flash, report)
  f  toggle flash here
  q  quit
```

```bash
./sim/drive.sh nav                   # interactive menu
./sim/drive.sh nav 2                 # straight to the kitchen
# from another shell, without blocking:
ros2 topic pub --once /room_nav/request std_msgs/msg/String '{data: "3"}'
```

Set `CAPTURE_DIR` to choose where the PNGs land (default: cwd; the directory is
created if missing).

Each run is: tuck the arm, turn to the target heading, drive through the
doorway transit points, square up to the standoff pose, raise the arm to
`LOOK_DOWN`, grab one frame, and verify it (below).

### Why a stop is also a scan

The waypoints were not guessed by driving around. `sim/nav/geometry.py` is a
pinhole model of the real camera, and a search over the drivable floor picked
the standoff that puts **every** target object inside the image with margin:

```
$ python3 sim/nav/geometry.py
camera: 0.450 m high, 0.256 m ahead, 18.5 deg down, hfov 60.0 deg
vertical fov 39.7 deg -> top edge 1.3 deg above horizontal

kitchen       robot=(-3.37, 0.00) yaw=180 deg
    (-4.62, 0.42, 0.32)      u=557 v= 92 d=0.98 m  in    56 px per 10 cm
    (-4.62, -0.42, 0.2875)   u= 86 v=110 d=0.99 m  in    56 px per 10 cm
    ...
    => OK, whole surface in one frame
```

`u,v` are pixel coordinates in the 640x400 image, `d` is metres from the lens,
and the last column is roughly how many pixels a 10 cm object covers — the
smallest item (the fork, ~17 cm long) still spans most of a 100 px budget.

`sim/nav/test_geometry.py` locks this in: 12 tests asserting every target is in
frame, large enough to detect, inside the walls, and that the camera model
itself is right (square pixels, optical axis at image centre, points behind the
camera culled, farther objects projecting higher).

### The waypoints

| Stop | Key | Robot pose (x, y, yaw) | Standoff | Verifies |
|---|---|---|---|---|
| 2 kitchen | `kitchen` | -3.37, 0.00, 180 deg | 1.25 m | fork, apple, plate, cup |
| 3 living | `living_couch` | 4.52, -0.12, -90 deg | 1.35 m | remote, cushion, dog, blanket |
| 3 living | `living_tv` | 4.50, 0.55, 90 deg | 1.03 m | whole TV + stand |
| 1 base | `base` | 0.61, 0.83, 90 deg | 0.95 m | toolbox, mug |

Each entry also carries an `expect=[...]` list naming those objects, which is
what `detect.py` verifies the frame against.

The living room needs **two** poses because the couch items face -Y and the TV
faces +Y; no single camera position sees both. Command `3` does both, back to
back. To add a surface, add an entry to `WAYPOINTS` in `sim/nav/waypoints.py`,
list its target points, then run `python3 sim/nav/geometry.py` until it reports
`OK`.

Proof frames, captured by the node itself:

| Frame | Shows |
|---|---|
| [docs/nav_scan_kitchen.png](docs/nav_scan_kitchen.png) | fork, apple, plate, cup |
| [docs/nav_scan_living_couch.png](docs/nav_scan_living_couch.png) | blanket, cushion, dog, remote |
| [docs/nav_scan_living_tv.png](docs/nav_scan_living_tv.png) | TV and stand |
| [docs/nav_scan_base.png](docs/nav_scan_base.png) | toolbox and mug |

Note the camera has no depth output, so detection here is colour/geometry on
the RGB image. The objects are deliberately flat-shaded saturated colours to
make that easy.

## Vision: verifying each scan

Every frame the node captures is checked against what *should* be on that
surface. `sim/nav/detect.py` is that verifier:

```bash
python3 sim/nav/detect.py ../docs/nav_scan_kitchen.png --waypoint kitchen
python3 sim/nav/detect.py --image f.png --waypoint living_tv --pose 4.50 0.55 90
```

Output is one line per expected object with a match confidence:

```
$ CAPTURE_DIR=/tmp/final python3 sim/nav/room_nav.py 2
  at kitchen      (-3.31, 0.00) facing 178 deg - whole surface in one frame
  captured /tmp/final/scan_kitchen.png
  OK   cup       match  99%
  OK   plate     match  61%
  OK   apple     match  65%
  OK   fork      match  99%
  4/4 objects found
```

Verified on all four proof frames: 14/14 objects, and a mismatched
frame/waypoint pair correctly reports misses rather than false positives.

### How it works, and why not YOLO yet

The waypoints already know what is on each surface (`expect=[...]` in
`sim/nav/waypoints.py`), and are chosen so the whole surface is in one frame.
So the job is **verification, not discovery** — and verification is far more
robust here than unsupervised detection, which merges adjacent objects and
mislabels the greys (cup/plate/fork/stand are all near-neutral).

For each expected object it:

1. projects the object's world position to a pixel with `geometry.py`;
2. sizes a sampling window from the object's real dimensions via
   `geometry.pixel_size`, so the window scales with standoff;
3. searches +/-36 px around the projection for the best colour match, because
   the robot stops 3-7 cm off nominal (~40 px at a 1 m standoff) and dead
   reckoning from `/odom` is not pixel-exact;
4. scores the window against that object's rendered RGB in `PALETTE`
   (`COLOUR_TOL=30`, `MIN_HIT_FRAC=0.18`).

That is why `scan()` passes the *actual* pose to `verify_frame(img, key,
pose)` rather than trusting the nominal waypoint: a 0.5 m lateral error makes
the check fail, which `test_detect.py` asserts.

**Swapping in YOLO.** `verify_frame(img_rgb, key, pose=None)` returning
`list[dict]` of `{name, found, frac, centre, offset, bbox}` is the seam. A real
detector drops in behind that same signature — the rest of the node (`scan`,
`summarise`, the CLI) does not change. Do that when you move to real objects
with real textures; the colour palette approach would not survive them.

Tests need `cv2`, so run them inside the container (the project sources
`sim/docs` alongside `nav/` for exactly this):

```bash
docker exec jetrover_humble_dev bash -lc '
  source /root/ros2_ws/install/setup.bash
  cd /root/ros2_ws/src/robot_gazebo/nav
  python3 -m pytest test_detect.py test_geometry.py -q'
# 17 passed
```

## Flash

"Flash" means two different things here, and only one exists on the hardware.

**Indicator LED (real hardware).** The controller board has addressable LEDs on
`/ros_robot_controller/set_led` (`LedState`: `id, on_time, off_time, repeat`).
That is the only light the robot physically has. It is a status indicator on
the chassis — it does not illuminate the scene or help the camera:

```bash
python3 sim/nav/flash.py on --led --pose 0 0 0   # pulse the real LED
```

**Scene illumination (simulation).** `sim/nav/flash.py` drives Gazebo's
`light_config` service to add a light above the camera. Be aware of a measured
limitation on this stack — **Gazebo Fortress 6.18**:

* a light *created at runtime* is accepted by the service (`data: true`) but
  does **not** change the rendered camera image: `diffuse` up to 20 at a 1 m
  standoff produced a <1 grey-level change, far below the ~40 needed to be
  visible;
* editing the *declared* `sun` light does reach the sensor, but not reliably
  per-frame;
* the world's `<ambient>` is 1.0 1.0 1.0, which saturates the scene — nothing
  can add brightness on top of it.

So the flash is honest about being a no-op for pixels:

```bash
python3 sim/nav/flash.py check
# sim flash reaches pixels: no (Gazebo Fortress 6.18 - see flash.py docstring)
```

`flash_on()` still reports `ok` (the command was accepted) and
`flash_effective()` tells the truth; `room_nav` only bothers with the scene
light when `SIM_FLASH_WORKS=1` is set, so set that if you port this to a
renderer where lights do work. The `f` command is there to prove the plumbing
end-to-end.

**Consequence for vision:** the detector must work under the ambient light that
is already in the world. It does — the palette is calibrated against rendered
frames, not against a flash-lit exposure.

## Taking this to the real robot

The 0.45 m envelope is an **upper bound**, not the only rule. Two limits stack:

1. **Top.** The camera tops out at 0.569 m and, at the scan pose, its top edge
   only reaches ~1.3 deg above horizontal. Anything above ~0.45 m on a surface
   is at risk of being cut off, so keep object tops under it.
2. **Bottom.** At the scan pose the camera is pitched 18.5 deg down with a
   39.7 deg vertical field of view, so the frame's bottom edge is 38 deg below
   horizontal. An object sitting on a surface **lower than about 0.25 m** tends
   to fall below the bottom of the frame at these standoffs, or be hidden by
   the near edge of the table/couch.

So the usable band on a real surface is roughly **0.25 m to 0.45 m above the
floor**. A table at 0.30 m with items 0.05-0.15 m tall lands inside it. If your
real furniture is standard height (a dining table at 0.75 m), either raise the
arm, stand further back, or drop the assumption and re-derive the waypoints
with `geometry.py` — the maths is the same, only `CAM_HEIGHT`/`CAM_PITCH_DOWN`
change.

Practical differences from the sim:

* **Static vs dynamic.** Scene models are `static`, so bumping a chair stops
  the robot. Real objects get pushed and knocked over. Check the frame is
  still right after a bump — that is exactly what the `s` command is for.
* **Lens and lighting.** Sim objects are flat-shaded saturated primaries.
  Real ones are not. Budget for that when swapping in a real detector: the
  pixel sizes above are the ceiling, not the expected accuracy.
* **Odom drift.** `drive_to` closes the loop on `/odom` only. It re-squares to
  the target heading at each stop, so small drift is absorbed, but a long
  real-world run wants wheel odometry calibrated or Nav2 behind the same
  waypoints.

## Gotchas

* **Shadows are disabled** on the sun (`cast_shadows=false`). With them on, the
  low camera angle produced heavy moiré across the whole floor.
* **Floor tiles** sit at z = 0.0015 with 0.002 thickness. Thicker tiles
  z-fight with `ground_plane` and shimmer.
* The scene is `static`: nothing falls over or gets pushed. Drive into a chair
  and the robot stops; it will not move the chair.
* Chairs live on the table's long sides. Placed on the ends they blocked the
  robot's approach to the table and filled the camera frame with backrest.
