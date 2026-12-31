"""Lidar obstacle guard: what the beam can see, and when to refuse to drive.

The sim has always carried a lidar and this project never read it.
``urdf/lidar.gazebo.xacro`` defines a ``gpu_lidar`` on ``lidar_link``, topic
``scan``: 270 samples over +/-1.46263 rad (+/-83.8 deg), 0.08..10 m, 10 Hz,
bridged to ROS as ``sensor_msgs/msg/LaserScan`` on ``/scan``. This module is
the only place that turns those ranges into a driving decision.

**The beam is one horizontal plane 0.157 m above the floor.** Taken from the
URDF: ``base_footprint`` -> ``base_link`` is +0.1161 m
(``car_mecanum.urdf.xacro``: 0.0965/2 + 0.067841082) and ``base_link`` ->
``lidar_link`` is +0.04052 m (``lidar.urdf.xacro``, ``lidar_joint``). TF in the
running sim agrees: ``base_footprint`` -> ``lidar_link`` translates to
[0.090, 0.000, 0.157]. The sensor also sits 0.090 m *ahead* of the base centre,
which is why a range reading is not a distance from the robot centre.

What that plane sees, and what it does not (heights from
``sim/worlds/home_3areas.sdf``):

* sees: walls (0..0.45 m), chair and table *legs* (0..0.16 / 0..0.24 m), the
  couch base (0..0.16 m), ``tv_stand`` (0..0.20 m), ``base_console``
  (0..0.30 m), ``base_stool`` (0..0.40 m), ``storage_crate`` (0..0.28 m).
* does **not** see: the dining-table top (0.24..0.28 m), chair seats
  (0.16..0.20 m), the couch seat (0.16..0.22 m), the TV (0.22..0.42 m).

So this is a leg-level guard, **not collision avoidance**. A chair is seen
only while one of its legs crosses the beam; the seat the robot would hit is
above the plane and invisible. Nothing here may be described as "collision
avoidance" in the docs.

Checked against the running sim: an offline raycast of the SDF at z = 0.157
follows the live ``/scan`` to 0.10 m mean over all 270 returns (0.02 m over
the interior rays, the rest being edge rays where the two samplings disagree
by one step), so the plane and offset used here match the shipped sensor.

Env var (optional; unset is the sim):

    ROBOT_SCAN_TOPIC    lidar topic to subscribe to (default ``/scan``)

``/scan`` is the sim's name by construction (``urdf/lidar.gazebo.xacro``
publishes ``scan``, ``launch/ros_ign_bridge.launch.py`` bridges it to
``/scan``). The HiWonder A1 lidar's topic on the real robot has not been
measured by anyone in this project - check ``ros2 topic list`` there and set
``ROBOT_SCAN_TOPIC`` if it is not ``/scan``. The two are not assumed to match,
which is the same seam ``camera.py`` provides for the camera topic.

No ROS is imported here: the guard is decided on plain numbers so it can be
tested on the host (``test_lidar_guard.py``), and ``room_nav.py`` feeds it the
live scan.

Three refusals, all of them spoken rather than silent:

* ``blocked``  - something is inside the clearance in the travel sector;
* ``absent``   - no scan has ever arrived (dead/renamed topic);
* ``stale``    - the newest scan is older than ``STALE_S``;

and one allowed-but-reported case:

* ``uncovered`` - no ray covers the commanded travel direction, so that leg is
  unguarded. The lidar spans +/-83.8 deg, so a mecanum strafe (a bearing near
  +/-90 deg) falls outside it. A single-plane lidar cannot see behind itself;
  refusing every strafe would fail every living-room leg, so it is reported
  rather than hidden.
"""

import math
import os

import grasp

# Topic name, owned here for the same reason camera.py owns the camera's: one
# place names the sim side, and ROBOT_SCAN_TOPIC overrides it.
SIM_SCAN_TOPIC = '/scan'

# Beam plane height and sensor offset from the base centre (URDF, see above).
BEAM_HEIGHT_M = 0.157
LIDAR_X_M = 0.090

# Footprint: the same base half-extent the slab-clearance check in grasp.py
# uses, imported rather than copied so the two cannot drift apart.
ROBOT_HALF_M = grasp.ROBOT_HALF          # 0.20 m

# Margin on top of the footprint. 0.15 m covers, in order of size: the odom
# drift this project already documents as unmeasured on hardware (10-20 cm
# after a few metres, Docs/Hardware-Runbook.md defect H-4), the coast after
# the zero Twist lands (0.30 m/s commanded, ~20 ms control period), and the
# sensor's own 0.01 m gaussian noise. It is deliberately not larger: the guard
# only sees one plane, so a bigger margin would start refusing drives for
# furniture that is nowhere near the base.
MARGIN_M = 0.15

# Clearance, measured from base_footprint (the base centre), not from the
# lidar. 0.35 m here = ROBOT_HALF_M + MARGIN_M. For a head-on return that is
# 0.26 m on the wire (0.35 - LIDAR_X_M) because the sensor is 0.09 m ahead.
CLEARANCE_M = ROBOT_HALF_M + MARGIN_M    # 0.35 m

# Half-width of the guarded sector around the *commanded* travel direction.
# At the clearance radius a +/-30 deg wedge spans +/-0.175 m, which is the
# base's half-width including wheels: the wedge covers the swept corridor at
# the distance that matters. The sector follows (vx, vy), never the heading -
# the base is mecanum and drive_to holds yaw while strafing.
SECTOR_HALF_RAD = math.radians(30.0)

# Staleness in *sim* seconds, not wall seconds. The scan is 10 Hz in sim time,
# so 1.5 s is 15 missed scans. A wall-clock window would be wrong here: the
# sim clock collapses when the physics jams (measured real-time factor 0.002
# with the base wedged in a chair, i.e. about one scan every 60 s of wall
# time), and a wall window would report a live sensor as stale.
STALE_S = 1.5

__all__ = ['SIM_SCAN_TOPIC', 'BEAM_HEIGHT_M', 'LIDAR_X_M', 'ROBOT_HALF_M',
           'MARGIN_M', 'CLEARANCE_M', 'SECTOR_HALF_RAD', 'STALE_S',
           'scan_topic', 'check_drive', 'check_turn']


def scan_topic(default=SIM_SCAN_TOPIC, environ=None):
    """Lidar topic to subscribe to: ``ROBOT_SCAN_TOPIC`` or ``default``."""
    env = os.environ if environ is None else environ
    return (env.get('ROBOT_SCAN_TOPIC') or '').strip() or default

def _wrap(a):
    """Angle wrapped to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def _verdict(status, reason, range_m=None, bearing_deg=None, clearance_m=None,
             rays=0):
    """One guard decision. *reason* always names the numbers behind it."""
    return dict(status=status, reason=reason, range_m=range_m,
                bearing_deg=bearing_deg, clearance_m=clearance_m, rays=rays)


def _fresh(scan, age_s, topic, stale_s):
    """Verdict for a scan that is missing or too old, or None when fresh."""
    if scan is None:
        return _verdict(
            'absent',
            'no lidar scan on %s: refusing to drive blind (check the sensor '
            'is publishing and ROBOT_SCAN_TOPIC names it)' % topic)
    if age_s is None:
        return _verdict('stale',
                        'lidar scan on %s carries no age: refusing to drive '
                        'blind' % topic)
    if age_s > stale_s:
        return _verdict(
            'stale',
            'lidar scan on %s is %.1f s old in the sim clock (stale after '
            '%.1f s): refusing to drive blind' % (topic, age_s, stale_s))
    return None


def _sector_min(scan, bearing, half_rad):
    """Nearest obstacle point in a sector of the scan, in the base frame.

    Returns ``(best, n_rays)`` where *best* is ``(clearance, range, deg,
    too_close)`` or None. *clearance* is measured from the **base centre**: the
    lidar sits ``LIDAR_X_M`` ahead of it, so a head-on return of ``r`` is
    ``LIDAR_X_M + r`` away, and an identical ``r`` at an angle is slightly
    further.

    Reading conventions, measured on the running sim rather than assumed -
    the first draft of this module got ``-inf`` wrong, and the live run showed
    it (a legitimate drive to base at (0,0) was refused with "obstacle closer
    than range_min, -4 deg"):

    * ``+inf`` (or anything past ``range_max``) is *no return*: clear.
    * a finite ``r`` in ``[range_min, range_max]`` is an obstacle at ``r``.
      Measured: the robot teleported to 0.147 m from the west wall reads
      ``0.147`` on the centre ray, so a genuinely close surface is *finite*,
      not ``-inf``.
    * ``-inf`` is a **dropped reading**, not a contact report. Measured in the
      sim's ``gpu_lidar``: 14-ray blocks of ``-inf`` appear and disappear at a
      fixed pose in open space (e.g. rays 128..141 at (0, 0) yaw 0 deg where
      the offline raycast says 1.6 m to the console, with the rest of the
      sector reading a 0.95 m minimum). Treating them as contact refuses
      every legitimate drive; they carry no distance, so there is nothing to
      measure with.
    * ``nan`` is dropped for the same reason.

    A sector with **no** usable reading at all (every ray ``-inf`` or ``nan``)
    is reported as ``uncovered`` rather than as clear: the guard must not
    claim a direction is clear when it could not see it. This is safe because
    the clearance is 0.35 m from the base centre (0.26 m on the wire) and
    ``range_min`` is 0.08 m: the guard engages long before a surface can get
    close enough for its return to fall below ``range_min``.
    """
    amin = float(scan.angle_min)
    inc = float(scan.angle_increment)
    rmin = float(getattr(scan, 'range_min', 0.0) or 0.0)
    rmax = float(getattr(scan, 'range_max', 0.0) or 0.0)
    best, seen, usable = None, 0, 0
    for i, raw in enumerate(scan.ranges):
        r = float(raw)
        if math.isnan(r):
            continue                      # dropped: carries no distance
        a = amin + i * inc
        if bearing is not None and abs(_wrap(a - bearing)) > half_rad:
            continue
        seen += 1                         # a ray that could see, in the sector
        if math.isinf(r):
            if r > 0:
                usable += 1
            continue                      # +inf: clear; -inf: dropped reading
        if r < 0 or (rmin and r < rmin):
            # A negative finite return is not a distance either; a sub-min
            # finite one is below what the sensor claims to report.
            continue
        usable += 1
        if rmax and r > rmax:
            continue                      # past the sensor's own limit
        clearance = math.hypot(LIDAR_X_M + r * math.cos(a), r * math.sin(a))
        if best is None or clearance < best[0]:
            best = (clearance, r, math.degrees(a))
    return best, seen, usable


def _blocked(best, reference, beam_height_m, clearance_m):
    """The refusal a *best* reading inside the clearance earns."""
    clearance, r, deg = best
    return _verdict(
        'blocked',
        'obstacle at %.2f m, %+.0f deg %s: %.2f m from the base centre is '
        'inside the %.2f m clearance (beam plane %.3f m up)'
        % (r, deg, reference, clearance, clearance_m, beam_height_m),
        range_m=r, bearing_deg=deg, clearance_m=clearance)


def check_drive(scan, vx, vy, age_s, topic=SIM_SCAN_TOPIC,
                clearance_m=CLEARANCE_M, half_rad=SECTOR_HALF_RAD,
                stale_s=STALE_S, beam_height_m=BEAM_HEIGHT_M):
    """Verdict for a base-frame velocity command (vx, vy): drive or refuse.

    *scan* is a ``LaserScan`` (duck-typed: ``ranges``, ``angle_min``,
    ``angle_increment``, ``range_min``, ``range_max``) or None. *vx*/*vy* are
    the command in the **base frame**, so the guarded sector follows what the
    base will actually do - on a mecanum base that is not the heading.

    ``status`` is ``'ok'`` (drive), ``'uncovered'`` (drive, but the reason says
    the leg is unguarded because the commanded bearing is outside the sweep),
    ``'blocked'``, ``'absent'`` or ``'stale'``. A scan cannot say *what* the
    obstacle is - only how far and which way - so that is all the reason claims.
    """
    if scan is None:
        return _fresh(None, age_s, topic, stale_s)
    bad = _fresh(scan, age_s, topic, stale_s)
    if bad is not None:
        return bad
    if not vx and not vy:
        return _verdict('ok', 'no commanded motion to guard')
    bearing = math.atan2(vy, vx)
    best, seen, usable = _sector_min(scan, bearing, half_rad)
    inc = abs(float(scan.angle_increment)) or 1.0
    want = max(1, int(round(2.0 * half_rad / inc)))
    coverage = seen / float(want)
    swept = (math.degrees(float(scan.angle_min)),
             math.degrees(float(scan.angle_min) +
                          float(scan.angle_increment) *
                          (len(scan.ranges) - 1)))
    # A refusal always wins over a coverage complaint: an obstacle in the
    # covered part of the sector is a real obstacle.
    if best is not None and best[0] < clearance_m:
        return _blocked(best, 'off the travel direction', beam_height_m,
                        clearance_m)
    if coverage < 0.9:
        return _verdict(
            'uncovered',
            'the commanded bearing %+.0f deg lies outside the lidar sweep '
            '(%+.0f..%+.0f deg): %d of ~%d rays cover that sector, so this '
            'leg is driven unguarded'
            % (math.degrees(bearing), swept[0], swept[1], seen, want),
            rays=seen)
    if usable == 0:
        return _verdict(
            'uncovered',
            'no usable lidar reading in the %d-ray sector for bearing %+.0f '
            'deg: this leg is driven unguarded' % (seen,
                                                     math.degrees(bearing)),
            rays=seen)
    if best is None:
        return _verdict('ok', 'clear: no return nearer than the sensor limit '
                        'in the %d-ray sector' % seen, rays=seen)
    return _verdict('ok', 'clear: nearest %.2f m from the base centre, %+.0f '
                    'deg off the travel direction' % (best[0], best[2]),
                    range_m=best[1], bearing_deg=best[2], clearance_m=best[0],
                    rays=seen)


def check_turn(scan, age_s, topic=SIM_SCAN_TOPIC, clearance_m=CLEARANCE_M,
               stale_s=STALE_S, beam_height_m=BEAM_HEIGHT_M):
    """Verdict for a rotation in place: the whole scan, not one sector.

    Rotating sweeps the base's circumscribed circle, so a return anywhere in
    the scan nearer than *clearance_m* blocks the turn, whichever side of the
    heading it is on.
    """
    if scan is None:
        return _fresh(None, age_s, topic, stale_s)
    bad = _fresh(scan, age_s, topic, stale_s)
    if bad is not None:
        return bad
    best, seen, usable = _sector_min(scan, None, 0.0)
    if usable == 0:
        return _verdict(
            'uncovered',
            'no usable lidar reading in the scan: this turn is unguarded',
            rays=seen)
    if best is None:
        return _verdict('ok', 'clear: no return nearer than the sensor limit '
                        'in %d rays' % seen, rays=seen)
    if best[0] < clearance_m:
        return _blocked(best, 'from the heading', beam_height_m, clearance_m)
    return _verdict('ok', 'clear: nearest %.2f m anywhere in the scan, %+.0f '
                    'deg' % (best[0], best[2]), range_m=best[1],
                    bearing_deg=best[2], clearance_m=best[0], rays=seen)
