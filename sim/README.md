# Three-area home scene for JetRover

A Gazebo Fortress world for the JetRover mecanum base with three connected
rooms and placeholder objects the robot camera can actually see.

```
+-----------+  +-----------+  +-------------+
|  KITCHEN  |  | HOME/BASE |  | LIVING ROOM |
|  x -6..-2 |  |  x -2..2  |  |   x 2..6    |
+-----------+  +-----------+  +-------------+
       dining table +          couch +
       cup plate apple fork     remote cushion dog blanket
```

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

`sim/install.sh` copies the world and launch file into the running
`jetrover_humble_dev` container's `robot_gazebo` package and re-points the
`build/` + `install/` symlinks (the workspace uses `--symlink-install`).

```bash
./sim/install.sh

docker exec -it jetrover_humble_dev bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
export MACHINE_TYPE=JetRover_Mecanum LIDAR_TYPE=A1 DEPTH_CAMERA_TYPE=Dabai
export DISPLAY=:1 QT_X11_NO_MITSHM=1
ros2 launch robot_gazebo home_3areas.launch.py
```

It takes roughly a minute to spawn everything and bring controllers up.
`nav:=true` and `moveit_unite:=true` are passed through to `worlds.launch.py`
if you want Nav2 or MoveIt.

Override `CONTAINER=` or `WS=` in `install.sh` if your environment differs.

## Capturing camera frames

The camera publishes RGB (not depth, despite the name) on
`/depth_cam/depth_cam` — 640x400, hfov 1.047 rad. `capture_views.py` drives to
the table, couch and TV, poses the arm, and saves a PNG per stop:

```bash
# inside the container, with the scene running
python3 sim/capture_views.py          # writes PNGs to $CAPTURE_DIR or cwd
```

What it produces is checked in under `docs/`:

| Frame | Shows |
|---|---|
| [docs/kitchen_table.png](docs/kitchen_table.png) | fork, apple, plate, cup on the table |
| [docs/living_couch.png](docs/living_couch.png) | blanket, dog, cushion, remote on the couch |
| [docs/living_tv.png](docs/living_tv.png) | TV on its stand |
| [docs/base_area.png](docs/base_area.png) | toolbox and mug on the base console |

The arm pose it uses (`joint2=0.95, joint3=-0.55, joint4=1.50`) puts the camera
at ~0.45 m pitched ~30 deg down, which frames a whole table or couch top from
about 1 m away. That is the pose to copy for object-detection work: higher arm
poses look level and overshoot the furniture, lower ones lose the room.

Note the camera has no depth output, so detection here is colour/geometry on
the RGB image. The objects are deliberately flat-shaded saturated colours to
make that easy.

## Gotchas

* **Shadows are disabled** on the sun (`cast_shadows=false`). With them on, the
  low camera angle produced heavy moiré across the whole floor.
* **Floor tiles** sit at z = 0.0015 with 0.002 thickness. Thicker tiles
  z-fight with `ground_plane` and shimmer.
* The scene is `static`: nothing falls over or gets pushed. Drive into a chair
  and the robot stops; it will not move the chair.
* Chairs live on the table's long sides. Placed on the ends they blocked the
  robot's approach to the table and filled the camera frame with backrest.
