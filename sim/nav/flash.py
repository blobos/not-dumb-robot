"""Camera flash / indicator light control.

There are two different "flashes" on this robot and it matters which one you
mean, because only one of them exists on the hardware:

**Indicator LED (real hardware).** The controller board has addressable LEDs
driven by ``ros_robot_controller/set_led`` - a ``LedState`` message of
``id, on_time, off_time, repeat`` (``on_time``/``off_time`` in seconds,
``repeat`` for blinking). That is the only light the robot physically has. It
is a status indicator on the chassis, not an illuminator: it does nothing for
what the camera sees.

**Scene illumination (simulation only).** Gazebo can add light to the render,
which is what would actually help the camera. This module drives it through the
world's ``light_config`` service so a capture can be taken "with the flash on"
and the result compared against "off".

Be aware of the current limitation, measured on Gazebo Fortress 6.18: a light
created at runtime through ``light_config`` appears to be recorded by the
service but does **not** change the rendered camera image (``diffuse`` up to
20 at a 1 m standoff produced a <1 grey-level change, far below the ~40 needed
to be visible). Editing the *declared* ``sun`` light does reach the sensor, but
per-frame it is not a reliable flash either. So on this stack the sim flash is
a no-op for pixels and is reported as such - the function still returns
``ok`` because the command is accepted, but ``flash_effective()`` tells the
truth. Do not build a vision pipeline that assumes the flash brightens the
frame here.

Usage::

    python3 sim/nav/flash.py on  [--pose X Y YAW_DEG] [--led]
    python3 sim/nav/flash.py off [--pose X Y YAW_DEG]
    python3 sim/nav/flash.py check        # report whether it reaches pixels
"""

import argparse
import math
import os
import subprocess
import sys

WORLD = os.environ.get('GZ_WORLD', 'robot_world')
LIGHT_NAME = 'cam_flash'

# Types from ignition/msgs/light.proto.
POINT, SPOT, DIRECTIONAL = 0, 1, 2

# Intensity is carried by the diffuse colour, not a separate field.
FLASH_RGB = (4.0, 4.0, 4.0)
FLASH_RANGE = 8.0


def _service():
    return '/world/%s/light_config' % WORLD


def _set_light(name, rgb, position, range_m=FLASH_RANGE, light_type=POINT):
    """Create or update a light. Zero diffuse is the portable way to mute one."""
    req = (
        'name: "{name}" type: {t} '
        'pose {{ position {{ x: {x} y: {y} z: {z} }} }} '
        'diffuse {{ r: {r} g: {g} b: {b} a: 1 }} '
        'specular {{ r: {r} g: {g} b: {b} a: 1 }} '
        'range: {range} '
        'attenuation_constant: 1.0 attenuation_linear: 0.05 '
        'attenuation_quadratic: 0.0'
    ).format(name=name, t=light_type,
             x=position[0], y=position[1], z=position[2],
             r=rgb[0], g=rgb[1], b=rgb[2], range=range_m)
    cmd = ['ign', 'service', '-s', _service(),
           '--reqtype', 'ignition.msgs.Light',
           '--reptype', 'ignition.msgs.Boolean',
           '--timeout', '3000', '--req', req]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=8)
    except (OSError, subprocess.SubprocessError) as exc:
        return False, 'cannot run ign: %s' % exc
    if out.returncode != 0:
        return False, (out.stderr or out.stdout).strip() or 'ign failed'
    return 'data: true' in out.stdout, out.stdout.strip()


def flash_on(pose, rgb=FLASH_RGB, light_type=POINT):
    """Turn the scene light on above the camera. ``pose`` is (x, y, yaw)."""
    x, y, yaw = pose
    pos = (x + 0.30 * math.cos(yaw), y + 0.30 * math.sin(yaw), 1.10)
    return _set_light(LIGHT_NAME, rgb, pos, light_type=light_type)


def flash_off(pose=(0.0, 0.0, 0.0)):
    """Mute the light instead of deleting it (re-creating is the slow path)."""
    return _set_light(LIGHT_NAME, (0.0, 0.0, 0.0),
                      (pose[0], pose[1], 1.10))


def flash_effective():
    """Whether a runtime light is known to change the rendered image.

    False on Gazebo Fortress 6.18 (see module docstring). Callers use this to
    decide whether to bother turning the flash on for a capture.
    """
    return os.environ.get('SIM_FLASH_WORKS') == '1'


def publish_led(on_time=0.2, off_time=0.0, repeat=1, led_id=1):
    """Drive the real controller board's LED. No-op when ROS is absent.

    This is the light the hardware actually has; it is a status indicator, not
    illumination, but it is what ``ros_robot_controller/set_led`` controls.
    """
    try:
        import rclpy
        from ros_robot_controller_msgs.msg import LedState
    except ImportError:
        return False
    owned = not rclpy.ok()
    if owned:
        rclpy.init()
    node = rclpy.create_node('cam_flash_led')
    try:
        pub = node.create_publisher(LedState, '/ros_robot_controller/set_led', 1)
        msg = LedState(id=led_id, on_time=float(on_time),
                       off_time=float(off_time), repeat=int(repeat))
        for _ in range(5):
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        if owned:
            rclpy.shutdown()
    return True


def _main(argv):
    ap = argparse.ArgumentParser(description='Camera flash / indicator light.')
    ap.add_argument('state', choices=['on', 'off', 'check'])
    ap.add_argument('--pose', nargs=3, type=float,
                    metavar=('X', 'Y', 'YAW_DEG'), default=[0.0, 0.0, 0.0])
    ap.add_argument('--led', action='store_true',
                    help='also pulse the real controller LED')
    args = ap.parse_args(argv)

    if args.state == 'check':
        print('sim flash reaches pixels: %s'
              % ('yes' if flash_effective() else
                 'no (Gazebo Fortress 6.18 - see flash.py docstring)'))
        return 0

    pose = (args.pose[0], args.pose[1], math.radians(args.pose[2]))
    fn = flash_on if args.state == 'on' else flash_off
    ok, detail = fn(pose)
    print('flash %s: %s (%s)' % (args.state, 'ok' if ok else 'FAILED', detail))
    if args.state == 'on' and not flash_effective():
        print('note: accepted by Gazebo but does not brighten the camera image')
    if args.led:
        print('led published' if publish_led() else
              'led skipped (no ros_robot_controller here)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))