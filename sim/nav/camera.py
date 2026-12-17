"""Where the robot's camera lives, and which palette reads it.

The sim and the HiWonder stack do not use the same topic names, and that
difference used to be buried in three modules as string literals - which meant
"point it at the real camera and nothing else changes" was a claim, not a
mechanism. This module is that mechanism, and it is deliberately stdlib-only so
the override path can be unit-tested on the host with no ROS and no container
(``test_portability.py``). ``room_nav.py`` / ``snap.py`` / ``gen_dataset.py``
all default to :func:`rgb_topic` instead of their own literal.

Measured topics (``ros2 topic list`` in the sim container, 2026-12-17):

    sim (Gazebo Fortress)   /depth_cam/depth_cam        rgb8, 640x400
    real robot (HiWonder)   /depth_cam/rgb/image_raw    plus
                            /depth_cam/depth/image_raw

Env vars (all optional; unset reproduces the sim exactly):

    ROBOT_CAMERA_TOPIC      RGB topic to subscribe to
                            (default ``/depth_cam/depth_cam``)
    ROBOT_DEPTH_TOPIC       depth topic to subscribe to, when a lane needs one
                            (default ``/depth_cam/depth/image_raw``; unused by
                            the current palette lane, which is 2-D only)
    ROBOT_PALETTE           JSON file of ``{name: [r, g, b]}`` merged over
                            ``detect.PALETTE`` - the supported way to recalibrate
                            for real textures without editing code

One thing this module deliberately does **not** fix, because it is a geometry
problem rather than a naming problem: the hardware RGB stream is a different
resolution and field of view from the sim's 640x400. See
``geometry.apply_camera_params`` and the "camera model" row of
``Docs/Hardware-Runbook.md``.
"""

import os

# The two topic families, named once. A caller that needs the *other* stack's
# name says so explicitly rather than retyping a literal.
SIM_RGB_TOPIC = '/depth_cam/depth_cam'
HW_RGB_TOPIC = '/depth_cam/rgb/image_raw'
HW_DEPTH_TOPIC = '/depth_cam/depth/image_raw'

__all__ = ['SIM_RGB_TOPIC', 'HW_RGB_TOPIC', 'HW_DEPTH_TOPIC',
           'rgb_topic', 'depth_topic', 'palette_path', 'is_sim_topic']


def rgb_topic(default=SIM_RGB_TOPIC, environ=None):
    """RGB topic to subscribe to: ``ROBOT_CAMERA_TOPIC`` or ``default``."""
    env = os.environ if environ is None else environ
    return (env.get('ROBOT_CAMERA_TOPIC') or '').strip() or default


def depth_topic(default=HW_DEPTH_TOPIC, environ=None):
    """Depth topic: ``ROBOT_DEPTH_TOPIC`` or ``default``.

    Defaults to the *hardware* name because the sim has no separate depth
    topic (its single ``/depth_cam/depth_cam`` stream is rgb8 despite the
    name, measured: ``encoding: rgb8``, ``width: 640``, ``step: 1920``).
    """
    env = os.environ if environ is None else environ
    return (env.get('ROBOT_DEPTH_TOPIC') or '').strip() or default


def palette_path(environ=None):
    """``ROBOT_PALETTE`` (a JSON file) or None when the built-in palette is used."""
    env = os.environ if environ is None else environ
    return (env.get('ROBOT_PALETTE') or '').strip() or None


def is_sim_topic(topic, environ=None):
    """True when *topic* is the sim's topic, i.e. the sim is what is upstream.

    ``execute.sim_running()`` uses this exact string as its liveness check
    (``execute.py``), so this predicate is the honest name for "the thing
    publishing is Gazebo, not a camera on a robot".
    """
    return (topic or '').strip() == rgb_topic(environ=environ)
