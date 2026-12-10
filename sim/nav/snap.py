#!/usr/bin/env python3
"""Grab one frame from the running sim and optionally classify it.

This is the "just look at what the camera sees" tool. ``room_nav.py`` does
this as part of a stop (drive, raise the arm, capture, verify); this does only
the capture, so it works whether you are driving with the keyboard, testing a
new object pose by hand, or pointing the arm somewhere the waypoints do not
know about.

    python3 sim/nav/snap.py                 # save, then report what is there
    python3 sim/nav/snap.py --raw           # save only, no detection
    python3 sim/nav/snap.py --expect cup plate
    python3 sim/nav/snap.py --out /tmp/x.png

Output defaults to ``captures/`` beside ``nav/``, the same directory the
committed proof frames live in. ``CAPTURE_DIR`` overrides it.

Point the arm first if you want the scan pose:

    ros2 topic pub --once /arm_controller/joint_trajectory ...
or just run ``room_nav.py`` and use its menu; this tool does not move anything.
"""

import argparse
import os
import sys
import time

import cv2
import rclpy
import numpy as np
from PIL import Image as PILImage
from rclpy.node import Node
from sensor_msgs.msg import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import classify as classifier  # noqa: E402


class Snapper(Node):
    def __init__(self, topic):
        super().__init__('snap')
        self.img = None
        self.create_subscription(Image, topic, self._on_image, 10)

    def _on_image(self, msg):
        self.img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
            msg.height, msg.width, 3)

    def grab(self, settle, timeout=10.0):
        """Wait for frames, then return the newest one after ``settle`` more.

        Discarding a settle window matters after an arm move: the sensor keeps
        publishing while the camera is still travelling, so the first frame is
        the old view. It also lets auto-exposure in a real camera catch up.
        """
        end = time.time() + timeout
        while rclpy.ok() and self.img is None and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.img is None:
            return None
        end = time.time() + settle
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.img


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', help='where to write the PNG')
    ap.add_argument('--topic', default='/depth_cam/depth_cam')
    ap.add_argument('--settle', type=float, default=0.5,
                    help='seconds of frames to discard first (default 0.5)')
    ap.add_argument('--raw', action='store_true',
                    help='save only, no detection')
    ap.add_argument('--expect', nargs='*',
                    help='objects that should be present')
    ap.add_argument('--labels',
                    help='JSON {"name": [r, g, b]} to add to the palette')
    ap.add_argument('--draw', help='also write an annotated copy here')
    args = ap.parse_args(argv)

    out_dir = os.environ.get('CAPTURE_DIR') or os.path.join(HERE, '..',
                                                            'captures')
    out = os.path.abspath(args.out or os.path.join(out_dir, 'snap.png'))
    os.makedirs(os.path.dirname(out), exist_ok=True)

    rclpy.init()
    node = Snapper(args.topic)
    try:
        img = node.grab(args.settle)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if img is None:
        print('no frames on %s - is the sim running?' % args.topic)
        return 1

    PILImage.fromarray(img).save(out)
    print('captured %s (%dx%d)' % (out, img.shape[1], img.shape[0]))
    if args.raw:
        return 0

    palette = classifier.d.PALETTE
    if args.labels:
        palette = classifier.merge_labels(palette, args.labels)
    found = classifier.classify(img, palette)
    print(classifier.summarise(found, args.expect, palette))
    if args.draw:
        cv2.imwrite(args.draw,
                    classifier.draw(img, found, args.expect, palette))
        print('  wrote %s' % args.draw)
    return 0


if __name__ == '__main__':
    sys.exit(main())
