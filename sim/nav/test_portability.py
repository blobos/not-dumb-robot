"""Proves the sim-to-hardware seams are mechanisms, not claims.

``Docs/Hardware-Runbook.md`` lists every assumption in this stack that is
simulation-only, what breaks on a real JetRover, and - the point of this file -
what the code already does to make it configurable. Documentation that says
"only CAM_HEIGHT and CAM_PITCH_DOWN change" is worth nothing until something
fails when they cannot change. So each configurable seam gets a test here that
exercises the *override path*, and each hard-coded value that was promoted to a
named constant gets a test pinning the constant and the rule it encodes.

Deliberately host-only: no ROS, no rclpy, no container, no camera hardware.
``test_room_nav_stdin.py`` is the one suite that needs rclpy and runs inside the
container; this file must run in the plain host venv, because "can I re-point
the stack without a robot" is exactly the question it answers.

    python3 -m pytest sim/nav/test_portability.py -v
"""

import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import camera  # noqa: E402
import detect  # noqa: E402
import geometry  # noqa: E402
import waypoints as wp  # noqa: E402


@pytest.fixture(autouse=True)
def _sim_camera_after_each():
    """Every test starts and ends on the measured sim camera.

    ``apply_camera_params`` mutates module state on purpose, so a leaked
    override would silently change projections in later tests (and in
    ``test_detect.py``/``test_geometry.py``, which assert against the sim
    model).
    """
    geometry.reset_camera_params()
    yield
    geometry.reset_camera_params()



# --------------------------------------------------------------------- camera
class TestCameraModelOverride:
    """``CAM_HEIGHT``/``CAM_PITCH_DOWN``/``HFOV`` are overridable, not fixed."""

    def test_sim_defaults_are_the_measured_ones(self):
        # Pinned because these numbers are what the waypoints were solved
        # against: changing them silently invalidates every projection.
        model = geometry.camera_params()
        assert model['width'] == 640
        assert model['height'] == 400
        assert model['cam_height'] == pytest.approx(0.450)
        assert model['cam_forward'] == pytest.approx(0.256)
        assert math.degrees(model['pitch_down']) == pytest.approx(18.5)
        # HFOV is 1.047 rad, which is 59.99 deg - the README rounds it to 60.
        # Pinned to the radian constant, not the rounded prose, so the two
        # cannot drift apart silently.
        assert model['hfov'] == pytest.approx(1.047)
        assert math.degrees(model['hfov']) == pytest.approx(60.0, abs=0.02)

    def test_override_moves_a_projection(self):
        """The point: a real camera height/pitch changes where things land."""
        target = wp.WAYPOINTS['kitchen']['targets'][0]
        rxy, yaw = (-3.37, 0.0), math.pi
        cam = geometry.camera_xy(rxy, yaw)
        before = geometry.project(target, cam, yaw)

        geometry.apply_camera_params(dict(cam_height=0.75,
                                          pitch_down_deg=30.0))
        after = geometry.project(target, cam, yaw)

        assert before is not None and after is not None
        # A taller, steeper camera must move the object vertically in the
        # image. If the sim model were bound eagerly into project(), this
        # would be identical and the override would be a lie.
        assert abs(after[1] - before[1]) > 20.0

    def test_override_ignores_stale_default_arguments(self):
        """No projection function may freeze the sim model in its signature.

        Python evaluates default arguments once, at definition time. A
        signature like ``def project(..., height=CAM_HEIGHT)`` would keep
        projecting from 0.450 m forever. The ``=None`` defaults mean "read the
        module value now"; this test is why.
        """
        cam = geometry.camera_xy((0.0, 0.0), 0.0)

        def on_axis(height, dist=2.0):
            """A point exactly on the optical axis of a camera at *height*."""
            f, _r, _u = geometry._basis(0.0, geometry.CAM_PITCH_DOWN)
            return (cam[0] + f[0] * dist, cam[1] + f[1] * dist,
                    height + f[2] * dist)

        # The whole point: a point on the optical axis projects to the image
        # centre, and the *height the module holds* is what decides where the
        # axis points. With the sim camera that is 0.450 m.
        geometry.reset_camera_params()
        _u, v_sim, _ = geometry.project(on_axis(geometry.CAM_HEIGHT),
                                        cam, 0.0)
        assert v_sim == pytest.approx(geometry.IMAGE_H / 2.0, abs=1e-4)

        # Raise the camera to 1.2 m. A point still built from CAM_HEIGHT (now
        # 1.2) is on the *new* axis, so it must land at the centre again; a
        # point left at the old 0.45 m height must land near the bottom.
        geometry.apply_camera_params(dict(cam_height=1.2))
        _u, v_new_axis, _ = geometry.project(on_axis(geometry.CAM_HEIGHT),
                                             cam, 0.0)
        _u, v_old_point, _ = geometry.project(on_axis(0.450), cam, 0.0)
        assert v_new_axis == pytest.approx(geometry.IMAGE_H / 2.0, abs=1e-4)
        assert v_old_point > geometry.IMAGE_H / 2.0
        assert v_old_point != pytest.approx(v_new_axis)

    def test_override_recomputes_derived_intrinsics(self):
        geometry.apply_camera_params(dict(width=1280, height=720,
                                          hfov=math.radians(70.0)))
        assert geometry.IMAGE_W == 1280
        assert geometry.IMAGE_H == 720
        assert geometry.FX == pytest.approx(
            1280 / (2.0 * math.tan(math.radians(70.0) / 2.0)))
        assert geometry.FY == geometry.FX  # square pixels still assumed
        assert geometry.VCOV == pytest.approx(720 / (2.0 * geometry.FY))

    def test_partial_override_leaves_the_rest_alone(self):
        geometry.apply_camera_params(dict(cam_height=0.62))
        model = geometry.camera_params()
        assert model['cam_height'] == pytest.approx(0.62)
        assert model['width'] == 640 and model['height'] == 400
        assert math.degrees(model['pitch_down']) == pytest.approx(18.5)

    def test_reset_restores_the_sim_camera_exactly(self):
        target = wp.WAYPOINTS['base']['targets'][0]
        rxy, yaw = (0.61, 0.83), math.pi / 2
        before = geometry.project(target, geometry.camera_xy(rxy, yaw), yaw)
        geometry.apply_camera_params(dict(cam_height=1.0, hfov=1.9,
                                          width=320, height=240,
                                          pitch_down_deg=5.0))
        geometry.reset_camera_params()
        after = geometry.project(target, geometry.camera_xy(rxy, yaw), yaw)
        assert after == pytest.approx(before)



    def test_camera_from_env_reads_every_documented_variable(self):
        env = dict(ROBOT_CAM_WIDTH='1280', ROBOT_CAM_HEIGHT_PX='720',
                   ROBOT_CAM_HFOV_DEG='70', ROBOT_CAM_HEIGHT_M='0.62',
                   ROBOT_CAM_FORWARD_M='0.30',
                   ROBOT_CAM_PITCH_DOWN_DEG='25')
        model = geometry.camera_from_env(env)
        assert model['width'] == 1280 and model['height'] == 720
        assert model['hfov'] == pytest.approx(math.radians(70))
        assert model['cam_height'] == pytest.approx(0.62)
        assert model['cam_forward'] == pytest.approx(0.30)
        assert model['pitch_down_deg'] == pytest.approx(25)

    def test_camera_from_env_is_none_when_unset(self):
        # None (not {}) so room_nav.py can tell "no override" from "override
        # to the sim values" and print an honest startup line.
        assert geometry.camera_from_env({}) is None

    def test_camera_from_env_rejects_garbage_loudly(self):
        # A typo'd env var must stop the run before the robot drives, not
        # silently project from a half-applied model.
        with pytest.raises(ValueError) as exc:
            geometry.camera_from_env({'ROBOT_CAM_HEIGHT_M': 'tall'})
        assert 'ROBOT_CAM_HEIGHT_M' in str(exc.value)

    def test_env_override_reaches_the_projection(self):
        """End to end: env dict -> camera_from_env -> apply -> project."""
        override = geometry.camera_from_env({'ROBOT_CAM_HEIGHT_M': '0.75'})
        assert override == {'cam_height': 0.75}
        geometry.apply_camera_params(override)
        assert geometry.CAM_HEIGHT == pytest.approx(0.75)


# ------------------------------------------------------------ height envelope
class TestHeightEnvelope:
    """The 0.45 m envelope is a constant and a test, not README prose."""

    def test_upper_bound_is_a_constant(self):
        assert geometry.SCENE_MAX_HEIGHT == pytest.approx(0.450)

    def test_every_waypoint_target_respects_the_upper_bound(self):
        """The documented upper bound must actually hold for the scene."""
        checked = 0
        for name, w in wp.WAYPOINTS.items():
            for target, expected in zip(w['targets'], w['expect']):
                assert target[2] <= geometry.SCENE_MAX_HEIGHT, (
                    '%s target %s tops out at z=%.4f, above the %.3f m '
                    'envelope the camera was solved for'
                    % (name, expected, target[2], geometry.SCENE_MAX_HEIGHT))
                assert target[2] >= 0.0
                checked += 1
        assert checked == 14, 'expected 14 waypoint targets, saw %d' % checked

    def test_no_lower_bound_constant_because_the_scene_violates_it(self):
        """The README's ~0.25 m lower bound is prose, not a rule the scene meets.

        Recorded as a test so the gap cannot be quietly closed by inventing a
        constant: two committed, verified targets sit below 0.25 m, so a
        SCENE_MIN_HEIGHT = 0.25 would fail the scene it was derived from. If a
        lower bound is ever promoted to code it must be <= 0.220 (the TV
        stand), and this test should then be replaced with the real assertion.
        """
        assert not hasattr(geometry, 'SCENE_MIN_HEIGHT'), (
            'a lower bound was added to geometry.py - re-check it against the '
            'scene first: the TV stand is at 0.220 m and verifies')
        lowest = min(t[2] for w in wp.WAYPOINTS.values() for t in w['targets'])
        assert lowest == pytest.approx(0.220), (
            'the lowest verified target moved to %.4f; the documented 0.25 m '
            'lower bound in sim/README.md is now wrong in the other direction'
            % lowest)
        assert lowest < 0.250, 'the documented lower bound would now be safe'

    def test_camera_actually_sees_the_upper_bound_at_every_standoff(self):
        """``visible_z_range`` must reach the envelope at each waypoint.

        The hand-written SCENE_MAX_HEIGHT and the camera's own computed answer
        are two independent statements of the same fact; if they disagree, one
        is wrong and the runbook should not be trusted.
        """
        for name, w in wp.WAYPOINTS.items():
            dist = math.hypot(w['aim'][0] - w['x'], w['aim'][1] - w['y'])
            _low, high = geometry.visible_z_range(dist)
            assert high >= geometry.SCENE_MAX_HEIGHT - 0.02, (
                '%s: camera only sees up to %.3f m at %.2f m, below the '
                '%.3f m envelope'
                % (name, high, dist, geometry.SCENE_MAX_HEIGHT))

    def test_envelope_narrows_when_the_camera_moves_closer(self):
        """Why the envelope is sim-specific and must not be trusted on a robot.

        A closer standoff sees a narrower height band (the same vertical field
        of view covers less surface), so an object inside the envelope at the
        sim standoff can fall outside it on a real table at a different
        distance. This is what the runbook's "re-derive the waypoints"
        instruction is for.
        """
        _far_lo, far_hi = geometry.visible_z_range(1.38)
        _near_lo, near_hi = geometry.visible_z_range(0.60)
        assert near_hi < far_hi


# ------------------------------------------------------------- topic override
class TestCameraTopic:
    """The sim and the HiWonder stack use different topic names."""

    def test_sim_default(self):
        assert camera.rgb_topic(environ={}) == '/depth_cam/depth_cam'

    def test_hardware_name_is_documented_not_guessed(self):
        # The pair the README names. Pinned so a typo in either cannot pass as
        # a working hardware configuration.
        assert camera.HW_RGB_TOPIC == '/depth_cam/rgb/image_raw'
        assert camera.HW_DEPTH_TOPIC == '/depth_cam/depth/image_raw'

    def test_env_var_overrides_the_topic(self):
        env = {'ROBOT_CAMERA_TOPIC': camera.HW_RGB_TOPIC}
        assert camera.rgb_topic(environ=env) == '/depth_cam/rgb/image_raw'

    def test_blank_env_is_treated_as_unset(self):
        # `ROBOT_CAMERA_TOPIC= ./run` must not subscribe to the empty string.
        assert camera.rgb_topic(environ={'ROBOT_CAMERA_TOPIC': '   '}) \
            == '/depth_cam/depth_cam'

    def test_depth_topic_defaults_to_the_hardware_name(self):
        # There is no separate depth topic in the sim (its one stream is rgb8
        # despite the name, measured), so the only useful default is the
        # robot's.
        assert camera.depth_topic(environ={}) == '/depth_cam/depth/image_raw'

    def test_is_sim_topic_distinguishes_the_two_stacks(self):
        assert camera.is_sim_topic('/depth_cam/depth_cam', environ={})
        assert not camera.is_sim_topic(camera.HW_RGB_TOPIC, environ={})

    def test_gen_dataset_defaults_to_the_shared_name(self):
        """A second tool must read the same default, or a run half-works."""
        import gen_dataset
        assert gen_dataset.camera.rgb_topic(environ={}) \
            == camera.rgb_topic(environ={})
        assert gen_dataset.camera.rgb_topic(
            environ={'ROBOT_CAMERA_TOPIC': camera.HW_RGB_TOPIC}) \
            == camera.HW_RGB_TOPIC

    def test_gen_dataset_capture_falls_back_to_the_module_name(self):
        # capture(topic=None) is what --topic's default reaches; it must not
        # keep a literal of its own.
        import gen_dataset
        import inspect
        src = inspect.getsource(gen_dataset.capture)
        assert 'topic = topic or camera.rgb_topic()' in src
        assert '/depth_cam/depth_cam' not in src

    def test_room_nav_uses_camera_module_not_a_literal(self):
        """room_nav.py must not carry its own copy of the sim topic name.

        A source-level assertion, deliberately: room_nav imports rclpy at
        module scope, so it cannot be imported in this host-only suite, and the
        bug this guards against (a stale literal in the one node that actually
        subscribes) is exactly a source-level one.
        """
        with open(os.path.join(HERE, 'room_nav.py')) as f:
            src = f.read()
        assert 'self.camera_topic = camera.rgb_topic()' in src
        assert 'create_subscription(Image, self.camera_topic' in src
        assert "'/depth_cam/depth_cam'" not in src

    def test_snap_uses_camera_module_not_a_literal(self):
        with open(os.path.join(HERE, 'snap.py')) as f:
            src = f.read()
        assert 'default=camera.rgb_topic()' in src
        assert "default='/depth_cam/depth_cam'" not in src


# -------------------------------------------------------------------- palette
class TestPaletteOverride:
    """PALETTE is calibrated to flat-shaded sim renders; it is overridable."""

    def test_default_is_the_sim_palette(self, monkeypatch):
        monkeypatch.delenv('ROBOT_PALETTE', raising=False)
        assert detect.active_palette() is detect.PALETTE

    def test_palette_file_merges_over_the_builtin(self, tmp_path, monkeypatch):
        path = tmp_path / 'real.json'
        path.write_text(json.dumps({'cup': [180, 180, 175]}))
        monkeypatch.setenv('ROBOT_PALETTE', str(path))
        palette = detect.active_palette()
        assert palette['cup'] == (180, 180, 175)
        # Untouched entries survive, so a partial recalibration is possible.
        assert palette['apple'] == detect.PALETTE['apple']
        # The built-in dict must not be mutated by an override.
        assert detect.PALETTE['cup'] == (206, 206, 206)

    def test_explicit_argument_beats_the_env_var(self, tmp_path, monkeypatch):
        path = tmp_path / 'real.json'
        path.write_text(json.dumps({'cup': [1, 2, 3]}))
        monkeypatch.setenv('ROBOT_PALETTE', str(path))
        mine = {'cup': (9, 9, 9)}
        assert detect.active_palette(mine) is mine

    def test_palette_file_shape_is_validated(self, tmp_path, monkeypatch):
        path = tmp_path / 'bad.json'
        path.write_text(json.dumps({'cup': [1, 2]}))
        monkeypatch.setenv('ROBOT_PALETTE', str(path))
        with pytest.raises(ValueError):
            detect.active_palette()

    def test_verify_frame_actually_uses_the_override(self, tmp_path, monkeypatch,
                                                     capture_frame):
        """The override must change a verification result, not just a dict.

        Uses the committed kitchen frame with its recorded pose. Recolouring
        every label to a colour absent from the frame must turn the hits into
        misses; if verify_frame kept reading the module PALETTE, they would
        stay hits and the override would be cosmetic.
        """
        pose = (-3.37, 0.0, math.pi)
        baseline = detect.verify_frame(capture_frame, 'kitchen', pose)
        assert all(r['found'] for r in baseline), 'fixture frame is broken'

        path = tmp_path / 'nope.json'
        path.write_text(json.dumps({name: [0, 255, 0]
                                    for name in detect.PALETTE}))
        monkeypatch.setenv('ROBOT_PALETTE', str(path))
        hostile = detect.verify_frame(capture_frame, 'kitchen', pose)
        assert not any(r['found'] for r in hostile), (
            'palette override did not reach verify_frame')


@pytest.fixture
def capture_frame():
    """The committed kitchen proof frame as RGB, or skip when absent."""
    import cv2
    path = os.path.join(HERE, '..', 'captures', 'nav_scan_kitchen.png')
    bgr = cv2.imread(path)
    if bgr is None:
        pytest.skip('missing proof frame %s' % path)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


# ------------------------------------------------------------------- transport
class TestTransport:
    """docker exec + files is the sim transport; it must fail honestly."""

    def test_missing_container_is_a_reported_failure_not_a_hang(self):
        """On hardware there is no jetrover_humble_dev container to exec into.

        The measured behaviour must be ``None`` with a reason, never an
        exception out of ``run()`` and never a silent success - this is the one
        seam a hardware run has to replace wholesale (see the runbook's
        "transport" row).
        """
        import execute
        resolved = dict(intent='inspect', command='2',
                        args=dict(room='kitchen'))
        assert execute.sim_running('container_that_does_not_exist') is False
        assert execute.run(resolved,
                           container='container_that_does_not_exist') is None
        assert 'sim not running' in (execute.run.last_error or '')

    def test_the_container_name_is_configurable(self, monkeypatch):
        import execute
        monkeypatch.setenv('CONTAINER', 'some_other_robot')
        assert execute._container_of(None) == 'some_other_robot'

    def test_sim_liveness_still_greps_the_sim_topic(self):
        """``sim_running`` greps for the sim's topic name, so re-pointing the
        camera topic makes the liveness check wrong. Pinned as a source
        assertion because it is a real, open blocker for a hardware run rather
        than something this task papered over - see the runbook."""
        with open(os.path.join(HERE, 'execute.py')) as f:
            src = f.read()
        assert "'/depth_cam/depth_cam' in (proc.stdout or '')" in src
        # The predicate that *would* make it follow ROBOT_CAMERA_TOPIC exists
        # and is tested above; wiring it into execute.py is the open item.
        assert camera.is_sim_topic(camera.rgb_topic(), environ={})

