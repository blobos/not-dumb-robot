"""Lidar guard tests: no ROS, no sim, no container.

    python3 -m pytest sim/nav/test_lidar_guard.py -q

The guard decides on plain numbers (``lidar.check_drive`` / ``check_turn``), so
it is testable on the host. What is pinned here:

* an obstacle inside the clearance sector stops the drive, and the reason
  names the range and the obstacle's bearing;
* a clear sector drives normally (``status == 'ok'``);
* a missing or stale scan is *reported*, never silently ignored and never
  silently refused-everything;
* the sector follows the commanded (vx, vy), not the heading - the base is
  mecanum;
* the clearance is derived from the robot footprint, not invented;
* the beam height is stated, and what the plane cannot see is documented.
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import grasp  # noqa: E402
import lidar  # noqa: E402

# The shipped sensor's sweep, from urdf/lidar.gazebo.xacro: 270 samples over
# +/-1.46263 rad, 0.08..10 m.
N = 270
AMIN = -1.46263
AMAX = 1.46263
INC = (AMAX - AMIN) / (N - 1)
RMIN = 0.08
RMAX = 10.0


class _Scan(object):
    """Duck-typed LaserScan: only the fields the guard reads."""

    def __init__(self, fill=float('inf')):
        self.angle_min = AMIN
        self.angle_max = AMAX
        self.angle_increment = INC
        self.range_min = RMIN
        self.range_max = RMAX
        self.ranges = [fill] * N

    def put(self, angle_deg, value):
        """Set the ray nearest *angle_deg* (0 = straight ahead)."""
        i = int(round((math.radians(angle_deg) - AMIN) / INC))
        self.ranges[i] = value
        return self


def _scan(angle_deg=None, value=None, fill=float('inf')):
    s = _Scan(fill)
    if angle_deg is not None:
        s.put(angle_deg, value)
    return s


class TestClearance:
    def test_clearance_is_the_footprint_plus_a_margin(self):
        """Not invented: ROBOT_HALF from grasp.py, plus a stated margin."""
        assert lidar.ROBOT_HALF_M == grasp.ROBOT_HALF
        assert lidar.CLEARANCE_M == lidar.ROBOT_HALF_M + lidar.MARGIN_M
        assert 0.30 <= lidar.CLEARANCE_M <= 0.35, lidar.CLEARANCE_M

    def test_clearance_is_measured_from_the_base_centre(self):
        """The sensor sits 0.09 m ahead of the base centre, so a head-on
        reading of r is (0.09 + r) from the centre: a 0.26 m return is
        0.35 m from the centre, not 0.26 m."""
        # 0.30 m on the wire is LESS than the 0.35 m clearance, so measuring
        # from the sensor would refuse it - but measured from the base centre
        # it is 0.09 + 0.30 = 0.39 m, which is clear.
        v = lidar.check_drive(_scan(0.0, 0.30), 1.0, 0.0, 0.0)
        assert v['status'] == 'ok', v
        assert abs(v['clearance_m'] - 0.39) < 0.005, v
        assert abs(v['range_m'] - 0.30) < 1e-9, v
        # 0.24 m on the wire is 0.33 m from the centre: refused.
        assert lidar.check_drive(_scan(0.0, 0.24), 1.0, 0.0,
                                 0.0)['status'] == 'blocked'

    def test_beam_height_is_stated(self):
        """A plane 0.157 m up cannot see a chair seat at 0.18 m."""
        assert abs(lidar.BEAM_HEIGHT_M - 0.157) < 1e-9

    def test_docstring_says_what_the_plane_cannot_see(self):
        doc = lidar.__doc__
        assert '0.157' in doc, 'beam height must be in the module docstring'
        assert 'not collision avoidance' in doc.lower()
        assert 'chair' in doc.lower()
        assert 'plane' in doc.lower()


class TestClearDrive:
    def test_clear_sector_drives_normally(self):
        v = lidar.check_drive(_scan(), 1.0, 0.0, 0.0)
        assert v['status'] == 'ok', v
        assert 'clear' in v['reason']

    def test_no_return_within_range_max_is_clear(self):
        """+inf is "nothing within 10 m", not "no data"."""
        v = lidar.check_drive(_scan(0.0, float('inf')), 1.0, 0.0, 0.0)
        assert v['status'] == 'ok', v

    def test_a_zero_command_needs_no_guard(self):
        v = lidar.check_drive(_scan(0.0, 0.10), 0.0, 0.0, 0.0)
        assert v['status'] == 'ok', v

    def test_a_clear_scan_allows_the_turn(self):
        assert lidar.check_turn(_scan(), 0.0)['status'] == 'ok'


class TestBlockedDrive:
    def test_obstacle_inside_the_sector_stops_the_drive(self):
        s = _scan(0.0, 0.15)
        v = lidar.check_drive(s, 1.0, 0.0, 0.0)
        assert v['status'] == 'blocked', v
        assert '0.15 m' in v['reason'], v['reason']
        assert 'clearance' in v['reason'], v['reason']
        assert v['range_m'] == 0.15

    def test_reason_names_where_the_obstacle_is(self):
        s = _scan(-22.0, 0.14)
        v = lidar.check_drive(s, 1.0, 0.0, 0.0)
        assert v['status'] == 'blocked'
        assert '-22 deg' in v['reason'], v['reason']

    def test_obstacle_outside_the_sector_does_not_stop_the_drive(self):
        """The guard looks where the base is going, not all around it."""
        s = _scan(60.0, 0.15)
        assert lidar.check_drive(s, 1.0, 0.0, 0.0)['status'] == 'ok'

    def test_obstacle_beyond_clearance_does_not_stop_the_drive(self):
        v = lidar.check_drive(_scan(0.0, 0.40), 1.0, 0.0, 0.0)
        assert v['status'] == 'ok', v

    def test_neg_inf_is_a_dropped_reading_not_a_contact(self):
        """Measured: a genuinely close wall reads FINITE (0.147 m), while
        -inf appears in 14-ray blocks in open space at a fixed pose. Treating
        -inf as contact refused the legitimate drive to base in the live run,
        so it is dropped instead - it carries no distance."""
        s = _scan()
        for i in range(128, 142):
            s.ranges[i] = float('-inf')
        v = lidar.check_drive(s, 1.0, 0.0, 0.0)
        assert v['status'] == 'ok', v

    def test_a_real_near_wall_is_still_refused(self):
        """0.147 m on the wire (the measured west-wall value) is 0.24 m from
        the base centre: inside 0.35 m."""
        v = lidar.check_drive(_scan(0.0, 0.147), 1.0, 0.0, 0.0)
        assert v['status'] == 'blocked', v
        assert '0.15 m' in v['reason'], v['reason']

    def test_a_nan_is_dropped_not_treated_as_contact(self):
        s = _scan(0.0, float('nan'))
        assert lidar.check_drive(s, 1.0, 0.0, 0.0)['status'] == 'ok'

    def test_a_sector_with_no_usable_reading_is_not_called_clear(self):
        """Every ray -inf/nan: the guard must not claim the way is clear."""
        s = _Scan(fill=float('-inf'))
        v = lidar.check_drive(s, 1.0, 0.0, 0.0)
        assert v['status'] == 'uncovered', v
        assert 'no usable lidar reading' in v['reason'], v['reason']
        assert lidar.check_turn(_Scan(fill=float('nan')),
                                0.0)['status'] == 'uncovered'



class TestSectorFollowsTheBase:
    """Mecanum: the base translates holonomically, so 'forward' is the
    commanded direction and the sector has to follow (vx, vy)."""

    def test_the_sector_follows_the_command_not_the_heading(self):
        # An obstacle 45 deg to the right blocks a diagonal drive that way...
        s = _scan(-45.0, 0.14)
        diag = lidar.check_drive(s, 0.707, -0.707, 0.0)
        assert diag['status'] == 'blocked', diag
        # ...but not the same drive to the left, and not straight ahead.
        assert lidar.check_drive(s, 0.707, 0.707, 0.0)['status'] == 'ok'
        assert lidar.check_drive(s, 1.0, 0.0, 0.0)['status'] == 'ok'

    def test_the_sector_half_width_covers_the_base(self):
        assert lidar.SECTOR_HALF_RAD >= math.radians(20.0)
        assert lidar.SECTOR_HALF_RAD <= math.radians(45.0)

    def test_a_bearing_the_sweep_does_not_cover_is_reported_uncovered(self):
        """+/-83.8 deg of sweep cannot guard a pure -x (reverse) leg."""
        v = lidar.check_drive(_scan(), -1.0, 0.0, 0.0)
        assert v['status'] == 'uncovered', v
        assert 'outside the lidar sweep' in v['reason'], v['reason']

    def test_an_uncovered_leg_still_drives(self):
        """Reported, not refused: refusing every mecanum strafe would fail
        every living-room leg."""
        v = lidar.check_drive(_scan(), 0.0, 1.0, 0.0)
        assert v['status'] == 'uncovered', v
        assert 'unguarded' in v['reason'], v['reason']

    def test_full_sweep_legs_are_reported_ok(self):
        for vx, vy in ((1.0, 0.0), (0.707, 0.707), (0.707, -0.707)):
            assert lidar.check_drive(_scan(), vx, vy, 0.0)['status'] == 'ok', \
                (vx, vy)


class TestMissingOrStaleScan:
    def test_no_scan_at_all_is_reported_absent(self):
        v = lidar.check_drive(None, 1.0, 0.0, None)
        assert v['status'] == 'absent', v
        assert '/scan' in v['reason'], v['reason']
        assert 'refusing to drive blind' in v['reason'], v['reason']

    def test_a_stale_scan_is_reported_stale(self):
        v = lidar.check_drive(_scan(), 1.0, 0.0, 99.0)
        assert v['status'] == 'stale', v
        assert '99.0 s old' in v['reason'], v['reason']
        assert 'refusing to drive blind' in v['reason'], v['reason']

    def test_a_scan_with_no_age_is_reported_stale(self):
        """An unstamped scan is not evidence of anything fresh."""
        assert lidar.check_drive(_scan(), 1.0, 0.0, None)['status'] == 'stale'

    def test_a_fresh_scan_is_not_refused_for_age(self):
        assert lidar.check_drive(_scan(), 1.0, 0.0, 0.2)['status'] == 'ok'

    def test_absent_and_stale_are_told_apart(self):
        assert (lidar.check_drive(None, 1.0, 0.0, None)['status']
                != lidar.check_drive(_scan(), 1.0, 0.0, 99.0)['status'])

    def test_a_missing_scan_refuses_the_turn_too(self):
        assert lidar.check_turn(None, None)['status'] == 'absent'
        assert lidar.check_turn(_scan(), 99.0)['status'] == 'stale'


class TestTurn:
    def test_a_close_return_anywhere_blocks_the_turn(self):
        """Rotating sweeps the circumscribed circle: whole scan, one sector."""
        v = lidar.check_turn(_scan(-70.0, 0.12), 0.0)
        assert v['status'] == 'blocked', v
        assert '0.12 m' in v['reason'], v['reason']


class TestTopicSeam:
    def test_sim_default_is_scan(self):
        assert lidar.scan_topic(environ={}) == '/scan'
        assert lidar.SIM_SCAN_TOPIC == '/scan'

    def test_env_overrides_the_topic(self):
        env = {'ROBOT_SCAN_TOPIC': '/lidar/scan'}
        assert lidar.scan_topic(environ=env) == '/lidar/scan'

    def test_blank_env_is_treated_as_unset(self):
        assert lidar.scan_topic(environ={'ROBOT_SCAN_TOPIC': '   '}) == '/scan'

    def test_the_reason_names_the_configured_topic(self):
        """A hardware log must name what it actually subscribed to."""
        v = lidar.check_drive(None, 1.0, 0.0, None, topic='/lidar/scan')
        assert '/lidar/scan' in v['reason'], v['reason']
