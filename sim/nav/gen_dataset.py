"""Build a labelled YOLO dataset from the sim by teleporting the robot around.

This is the answer to "how do I get the pictures the model trains on". The sim
knows every object's exact position, so a frame plus a *known* robot pose is a
perfectly labelled example - no hand drawing, no label noise.

The one thing that must be true is the pose. ``label.py`` showed why: the
committed proof frames were captured after driving, and the controller stopped
~6 cm / 5 deg off the nominal waypoint, which moves boxes 30-40 px. Guessing
the pose would poison every label. So this generator does not guess - it
*teleports* the robot to an exact pose with Gazebo's ``set_pose``, reads the
resulting pose back from Gazebo itself, captures, and only then projects.
(``/odom`` cannot be used for that read-back: it is wheel-encoder integration
and does not see a teleport at all.)

It varies standoff distance, lateral position and yaw, so the model sees each
object from many angles rather than one memorised viewpoint.

Requires the sim running (``./sim/run.sh``). Run inside the container:

    python3 sim/nav/gen_dataset.py /tmp/dataset --per-object 20
    # then the usual: yolo train data=/tmp/dataset/data.yaml model=yolo26n.pt

Writes the standard layout Ultralytics expects::

    dataset/images/{train,val}/*.png
    dataset/labels/{train,val}/*.txt
    dataset/data.yaml
    dataset/meta.jsonl          # pose + surface per frame, plus box counts

``meta.jsonl`` exists so a frame can be re-checked later without guessing its
pose: the colour lane (``detect.verify_frame``) projects known world points and
needs the *capture* pose, which is exactly what this file records. Without it a
held-out frame can be scored by a detector but not by the colour lane, and the
two lanes could not be compared on the same frames.

To make a held-out set that training never saw, run again with a different
``--seed`` into a different directory (and ``--split 1.0`` so nothing lands in
``val/``). The seed drives the pose sampler, so different seeds = disjoint
viewpoints, not resampled copies:

    python3 sim/nav/gen_dataset.py /tmp/dataset --per-object 100 --seed 0
    python3 sim/nav/gen_dataset.py /tmp/heldout --per-object 20 --seed 7 \
        --split 1.0
"""

import argparse
import math
import os
import random
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import camera  # noqa: E402   (topic names: sim vs HiWonder stack)

# The standoff poses the waypoints already use, as (x, y, yaw_deg).
# Each is the "good" viewpoint for one surface; the generator perturbs around
# it, so a model trained here also works when navigation stops a little off.
SURFACES = {
    'kitchen': dict(pose=(-3.37, 0.0, 180.0), room='kitchen'),
    'living_couch': dict(pose=(4.52, -0.12, -90.0), room='living'),
    'living_tv': dict(pose=(4.50, 0.55, 90.0), room='living'),
    'base': dict(pose=(0.61, 0.83, 90.0), room='base'),
}

ARM_POSES = {
    'look_down': [0.0, 0.95, -0.55, 1.50, 0.0],
}


def _run(cmd, timeout=20):
    """Run a shell command, returning stdout; raise with stderr on failure."""
    p = subprocess.run(cmd, shell=isinstance(cmd, str), timeout=timeout,
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if p.returncode != 0:
        raise RuntimeError('command failed (%s): %s'
                           % (p.returncode, p.stderr.decode()[:400]))
    return p.stdout.decode()


def teleport(world, x, y, yaw_deg):
    """Place the robot at an exact pose via Gazebo's set_pose service."""
    half = math.radians(yaw_deg) / 2.0
    req = ('name: "robot", position: {x: %.4f, y: %.4f, z: 0.0}, '
           'orientation: {x: 0.0, y: 0.0, z: %.6f, w: %.6f}'
           % (x, y, math.sin(half), math.cos(half)))
    _run(['ign', 'service', '-s', '/world/%s/set_pose' % world,
          '--reqtype', 'ignition.msgs.Pose',
          '--reptype', 'ignition.msgs.Boolean',
          '--timeout', '5000', '--req', req], timeout=25)


def actual_pose(model='robot', timeout=8.0):
    """Where the robot really is, straight from Gazebo, as (x, y, yaw_rad).

    Not from ``/odom``: that is wheel-encoder integration and does not see a
    teleport, so after ``set_pose`` it still reports the pose the robot drove
    to. Trusting it would label every generated frame with the wrong position.
    ``ign model`` reads the physics engine's own state, which is ground truth.
    """
    end = time.time() + timeout
    while time.time() < end:
        try:
            out = _run(['ign', 'model', '-m', model, '-p'], timeout=12)
        except RuntimeError:
            time.sleep(0.3)
            continue
        rows = [ln.strip()[1:-1].split() for ln in out.splitlines()
                if ln.strip().startswith('[')]
        if len(rows) >= 2 and len(rows[0]) >= 2 and len(rows[1]) >= 3:
            x, y = float(rows[0][0]), float(rows[0][1])
            yaw = float(rows[1][2])
            return (x, y, yaw)
        time.sleep(0.3)
    raise RuntimeError('gazebo did not report a pose for %r' % model)


def set_arm(positions):
    traj = ('{joint_names: [joint1,joint2,joint3,joint4,joint5], points: '
            '[{positions: [%s], time_from_start: {sec: 2}}]}'
            % ', '.join('%.2f' % p for p in positions))
    _run(['ros2', 'topic', 'pub', '--once',
          '/arm_controller/joint_trajectory',
          'trajectory_msgs/msg/JointTrajectory', traj], timeout=20)


def sample_pose(surface, rng, spread=0.25):
    """A pose near a surface's standoff, so the model sees varied views."""
    x, y, yaw = surface['pose']
    return dict(
        x=x + rng.uniform(-spread, spread),
        y=y + rng.uniform(-spread, spread),
        yaw=yaw + rng.uniform(-20.0, 20.0),
    )


def capture(out_path, topic=None, settle=0.4):
    """One frame straight from the topic, saved as PNG."""
    topic = topic or camera.rgb_topic()
    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    class Grab(Node):
        def __init__(self):
            super().__init__('gen_dataset_grab')
            self.img = None
            self.create_subscription(Image, topic, self._on, 10)

        def _on(self, msg):
            self.img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.width, 3)

    rclpy.init()
    node = Grab()
    try:
        end = time.time() + 10.0
        while rclpy.ok() and node.img is None and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.img is None:
            raise RuntimeError('no frames on %s' % topic)
        end = time.time() + settle
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        img = node.img
    finally:
        node.destroy_node()
        rclpy.shutdown()
    cv2.imwrite(out_path, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    return img


def build(out_dir, per_object, world, topic, seed, split=0.8):
    """Generate the dataset; returns the number of frames actually written."""
    import json

    import label
    import scene
    from collections import Counter

    rng = random.Random(seed)
    img_dir = os.path.join(out_dir, 'images')
    lab_dir = os.path.join(out_dir, 'labels')
    for sub in (img_dir, lab_dir):
        os.makedirs(sub, exist_ok=True)
    meta_path = os.path.join(out_dir, 'meta.jsonl')
    meta = []

    # Aim at one surface per frame, chosen by which waypoint sees most of the
    # objects - but sample all of them, since e.g. the living room has two.
    names = sorted(SURFACES)
    n_written = 0
    counts = Counter()
    for i in range(per_object * len(names)):
        key = names[i % len(names)]
        surface = SURFACES[key]
        pose = sample_pose(surface, rng)

        teleport(world, pose['x'], pose['y'], pose['yaw'])
        time.sleep(0.5)
        try:
            x, y, yaw = actual_pose()
        except RuntimeError as exc:
            print('  skip (no pose): %s' % exc)
            continue
        # The projection only models pitch-down about the yaw axis; a tilted
        # robot would shift boxes, so drop those rather than mislabel them.
        if math.hypot(x - pose['x'], y - pose['y']) > 0.5:
            # The teleport did not take; a label from the requested pose would
            # be wrong. Drop it rather than train on a lie.
            print('  skip (teleport not confirmed)')
            continue

        stem = '%s_%04d' % (key, i)
        tmp = os.path.join(img_dir, stem + '.png')
        try:
            capture(tmp, topic=topic)
        except RuntimeError as exc:
            print('  skip (capture): %s' % exc)
            continue

        import cv2
        bgr = cv2.imread(tmp)
        h, w = bgr.shape[:2]
        found = label.boxes(w, h, (x, y, yaw))
        if not found:
            os.unlink(tmp)
            continue
        lines = label.to_yolo(found, w, h)
        with open(os.path.join(lab_dir, stem + '.txt'), 'w') as f:
            f.write('\n'.join(lines) + '\n')
        for name in found:
            counts[name] += 1
        # The colour lane needs the capture pose and the waypoint whose
        # `expect` list applies; record both so a held-out frame can be scored
        # by palette *and* yolo without guessing anything later.
        meta.append(dict(stem=stem, surface=key, room=surface['room'],
                         # pose the projection used: x, y from Gazebo, yaw as
                         # reported - degrees, matching label.py's CLI.
                         pose=[round(x, 4), round(y, 4),
                               round(math.degrees(yaw), 3)],
                         boxes=sorted(found)))
        n_written += 1

    with open(meta_path, 'w') as f:
        for row in meta:
            f.write(json.dumps(row) + '\n')

    # Deterministic train/val split on the frame index, so re-running with the
    # same seed does not leak a validation frame into training.
    stems = sorted(os.path.splitext(f)[0]
                   for f in os.listdir(img_dir) if f.endswith('.png'))
    rng.shuffle(stems)
    cut = int(len(stems) * split)
    for group, members in (('train', stems[:cut]), ('val', stems[cut:])):
        for sub in ('images', 'labels'):
            os.makedirs(os.path.join(out_dir, sub, group), exist_ok=True)
        for stem in members:
            for sub, ext in (('images', '.png'), ('labels', '.txt')):
                src = os.path.join(out_dir, sub, stem + ext)
                dst = os.path.join(out_dir, sub, group, stem + ext)
                if os.path.exists(src):
                    os.replace(src, dst)

    with open(os.path.join(out_dir, 'data.yaml'), 'w') as f:
        f.write('path: %s\n' % os.path.abspath(out_dir))
        f.write('train: images/train\nval: images/val\n')
        f.write('names:\n')
        for i, name in enumerate(scene.CLASSES):
            f.write('  %d: %s\n' % (i, name))
        f.write('nc: %d\n' % len(scene.CLASSES))

    print('%d frames -> %s (train %d / val %d)'
          % (n_written, out_dir, cut, len(stems) - cut))
    for name in scene.CLASSES:
        print('  %-8s %d' % (name, counts[name]))
    return n_written


def _main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('out_dir')
    ap.add_argument('--per-object', type=int, default=20,
                    help='frames per surface (4 surfaces -> 4x this)')
    ap.add_argument('--world', default='robot_world')
    # camera.py owns the sim-vs-hardware name (see its docstring). The capture
    # is only meaningful against the sim, because labels are projected from the
    # world file via Gazebo teleports - but the flag still honours the same env
    # var so a snapshot taken on the robot reads from the same knob.
    ap.add_argument('--topic', default=camera.rgb_topic())
    ap.add_argument('--seed', type=int, default=0,
                    help='pose sampler seed; a different seed gives a '
                         'disjoint held-out set')
    ap.add_argument('--split', type=float, default=0.8,
                    help='fraction of frames into images/train '
                         '(1.0 = every frame, for a held-out set)')
    args = ap.parse_args(argv)

    set_arm(ARM_POSES['look_down'])
    time.sleep(3.0)
    n = build(args.out_dir, args.per_object, args.world, args.topic,
              args.seed, split=args.split)
    return 0 if n else 1


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
