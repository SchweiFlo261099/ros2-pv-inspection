"""Standalone offline tests. Run in a separate Python process without ROS or PX4."""

import asyncio
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, MagicMock, patch

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root), str(root / 'pv_navigation')]
for name in ('rclpy', 'rclpy.qos', 'rclpy.time', 'rclpy.clock', 'rclpy.clock_type',
             'rclpy.executors', 'rclpy.action', 'rclpy.task', 'rclpy.node', 'tf2_ros',
             'geometry_msgs.msg', 'nav_msgs.msg', 'pv_interfaces.msg', 'pv_interfaces.srv',
             'pv_interfaces.action', 'sensor_msgs.msg', 'visualization_msgs.msg',
             'px4_msgs.msg', 'diagnostic_msgs.msg', 'std_srvs.srv'):
    sys.modules[name] = MagicMock()
sys.modules['rclpy.node'].Node = object
sys.modules['rclpy.task'].Future = asyncio.Future
sys.modules['sensor_msgs.msg'].PointField.FLOAT32 = 7
sys.modules['pv_interfaces.msg'].MissionContext = Obj(
    SURVEY=0, PLANNING=1, INSPECTION=2, RETURNING=3, FINISHED=4, FAILED=5)
sys.modules['pv_interfaces.msg'].ModuleMeasurement = type(
    'Measurement', (Obj,), dict(VALID_NORMAL=2, VALID_HOTSPOT=3, UNOBSERVED=0))
sys.modules['pv_interfaces.action'].InspectHouse = Obj(
    Feedback=Obj, Result=lambda **kw: Obj(thermal_report=Obj(measurements=[]), **kw))
sys.modules['rclpy.action'].GoalResponse = Obj(ACCEPT=True, REJECT=False)

import mission_action as action
import sitl_follow_survey as flight
from lidar_flight import project_surface
from pv_navigation.survey_route import inset_track, plan_route


class FlightTrace(unittest.TestCase):
    """Exercise deletion and reactivation of the RViz trace without a running simulator."""
    def setUp(self):
        self.node = n = flight.SurveyFlight.__new__(flight.SurveyFlight)
        n.trace = [(0., 0., 0.), (1., 2., 3.)]
        n.trace_enabled = True
        n.trace_publisher = Mock()
        n.command_up = None
        self.empty = Obj(header=Obj(frame_id='map'), poses=[])

    def test_clear_removes_only_flown_trace_until_next_start(self):
        n = self.node
        with patch.object(flight, 'MarkerArray', Obj), patch.object(flight, 'Marker') as marker, \
                patch.object(flight.TakeoffTest, 'draw'):
            n.on_survey_path(self.empty)
            self.assertFalse(n.trace)
            self.assertFalse(n.trace_enabled)
            msg = n.trace_publisher.publish.call_args.args[0]
            line, = msg.markers
            self.assertEqual((line.header.frame_id, line.ns, line.id),
                             ('map', 'sitl_flown_trace', 0))
            self.assertIs(line.action, marker.DELETE)
            self.assertEqual(line.points, [])
            n.draw(Obj(x=1., y=2., z=-3.))
            n.trace_publisher.publish.assert_called_once()
            n.on_survey_path(self.empty)
            self.assertEqual(n.trace_publisher.publish.call_count, 2)
            n.trace_enabled = True
            n.draw(Obj(x=1., y=2., z=-3.))
            n.draw(Obj(x=2., y=2., z=-3.))
            self.assertIs(marker.return_value.action, marker.ADD)
            self.assertEqual(n.trace, [(2., 1., 3.), (2., 2., 3.)])

    def test_confirmed_path_and_foreign_frame_preserve_trace(self):
        n = self.node
        self.empty.header.frame_id = 'odom'
        n.on_survey_path(self.empty)
        pose = Obj(position=Obj(x=1., y=2., z=6.))
        n.on_survey_path(Obj(header=Obj(frame_id='map'), poses=[Obj(pose=pose)]))
        self.assertEqual(len(n.trace), 2)
        self.assertTrue(n.trace_enabled)
        n.trace_publisher.publish.assert_not_called()


class SurveyTurns(unittest.TestCase):
    """Check inward offsets near the roof notch and on short survey segments."""
    def test_house_02_west_turn(self):
        # Approximate GNSS waypoint 12 at the notch in the shared world.
        west, east = -26.79, -19.0
        vertices = [(west, -1.), (east, -1.), (east, 6.), (west, 6.)]
        tracks = [inset_track((west, i - .51), (east, i - .51)) for i in range(7)]
        route, _, connections = plan_route(vertices, tracks)
        self.assertEqual(len(route), 14)
        self.assertAlmostEqual(route[11][0], west + .60)
        self.assertAlmostEqual(route[11][1], 4.49)
        # Even with 30 cm westward tracking error, stay east of the notch.
        self.assertGreater(route[11][0] - .30, -26.91)
        self.assertEqual(len(connections), 6)
        self.assertTrue(all(west + .59 < x < east - .59 for x, _ in route))

    def test_short_and_reversed_swaths(self):
        self.assertEqual(inset_track((1., 3.), (0., 3.)), ((.75, 3.), (.25, 3.)))
        self.assertEqual(inset_track((0., 0.), (2., 0.)), ((.5, 0.), (1.5, 0.)))
        with self.assertRaises(ValueError):
            inset_track((0., 0.), (0., 0.))


class Navigation(unittest.TestCase):
    """Use controlled PX4 and ROS responses to test mission transitions."""
    def setUp(self):
        self.preview = [(0., 0., 0.), (0., 0., 10.), (6., 4., 10.), (8., 5., 10.)]
        self.fields = action.goal_fields(
            'house_01', Obj(latitude_deg=47., longitude_deg=12.), self.preview, 4.)
        self.node = n = Mock()
        n.phase = 'idle'
        n.preview = self.preview
        n.segment = 0
        n.goals = [(4., 6.), (5., 8.)]
        n.hold_reason = None
        n.failure = ''
        n.measured_modules = set()
        n.thermal_measurements = {}
        n.result_measurements = {}
        n.thermal_enabled = True
        n.report_header = None
        n.inspection_ids = [7]
        n.get_clock().now().nanoseconds = 10_000_000_000
        n.mission_context = Obj(mission_id=Obj(uuid=[1]), phase=2)
        n.frozen_map = Obj(revision=3, header=Obj(frame_id='map'), modules=[Obj(id=7)])
        n.prepare.return_value = Obj(success=True)
        self.server = action.MissionAction(n)

    def test_house_selection(self):
        node = Obj(house_id='both', preview=list(self.preview))
        choose = flight.SurveyFlight.selected_house
        self.assertEqual(choose(node), 'house_01')
        node.preview[-1] = (-22., 4., 10.)
        with self.assertRaises(ValueError):
            choose(node)
        node.preview[-2] = (-24., 4., 10.)
        self.assertEqual(choose(node), 'house_02')
        node.house_id = 'house_01'
        self.assertEqual(choose(node), 'house_01')

    def test_goal(self):
        self.assertTrue(action.matches(Obj(**self.fields), self.fields))
        for key, value in [('house_id', 'house_02'), ('target_latitude_deg', 91.),
                           ('target_longitude_deg', float('nan')), ('search_size_east_m', -1.),
                           ('inspection_standoff_m', 1.), ('survey_height_above_home_m', 9.)]:
            self.assertFalse(action.matches(Obj(**{**self.fields, key: value}), self.fields))

    def test_ned_and_return(self):
        self.assertEqual(flight.mission_points(self.preview, (0, 0, 0)),
                         ([(4., 6.), (5., 8.), (0, 0)], 10., 2))
        with self.assertRaises(ValueError):
            flight.mission_points(self.preview, (4, 0, 0))

    def test_preflight_sends_no_command(self):
        import sitl_takeoff_hold_land as base
        from unittest.mock import patch
        n = self.node
        n.survey_xy = [p[:2] for p in self.preview[2:]]
        n.survey_roof_up = 6.
        n.action_fields.return_value = self.fields
        n.map_origin_tracker.origin = Obj(reference_time_us=1, latitude_deg=47., longitude_deg=12.)
        n.latest_fix = Obj(status=Obj(status=0), latitude=47., longitude=12.,
                           header=Obj(stamp=Obj(sec=10, nanosec=0)))
        n.telemetry_topics = (base.STATUS_TOPIC, base.LOCAL_TOPIC, base.GLOBAL_TOPIC, base.LAND_TOPIC)
        data = {
            base.STATUS_TOPIC: Obj(system_id=1, component_id=1, arming_state=base.DISARMED,
                                   pre_flight_checks_pass=True, failsafe=False),
            base.LOCAL_TOPIC: Obj(x=0., y=0., z=0., xy_valid=True, z_valid=True,
                                  xy_global=True, z_global=True, ref_timestamp=1, ref_alt=500.),
            base.GLOBAL_TOPIC: Obj(lat_lon_valid=True, alt_valid=True, alt=500.),
            base.LAND_TOPIC: Obj(landed=True)}
        n.latest.side_effect = data.get
        n.prepare_takeoff = base.TakeoffTest.prepare_takeoff.__get__(n)
        ceiling = Obj(points=[])
        n.lidar.snapshot.return_value = (Obj(points=[]), ceiling, None)

        def ready():
            """Require a recent heartbeat from the PX4 vehicle selected for this flight."""
            return flight.SurveyFlight.prepare(n, Obj(success=False), Obj(**self.fields),
                                               check_only=True).success

        with patch.object(base, 'local_sitl_running', return_value=True):
            self.assertTrue(ready())
            # The original Trigger service must check the full approach, too.
            def trigger_ready():
                return flight.SurveyFlight.prepare(n, Obj(success=False), check_only=True).success

            self.assertTrue(trigger_ready())
            ceiling.points = [(0., 0., 8.)]
            self.assertFalse(trigger_ready())
            self.assertFalse(ready())
            ceiling.points = []
            n.survey_xy = []
            self.assertFalse(ready())
            n.survey_xy = [p[:2] for p in self.preview[2:]]
            data[base.LAND_TOPIC].landed = False
            self.assertFalse(ready())
        n.send.assert_not_called()

    def test_freeze_with_and_without_thermal(self):
        n = self.node
        n.deadline = 20.
        n.frozen_map.frozen = True
        n.frozen_map.mission_id = n.mission_context.mission_id
        n.freeze_future.result.return_value = Obj(success=True, map=n.frozen_map)
        n.thermal_enabled = False
        flight.SurveyFlight.wait_for_map_freeze(n, 12., (4., 7.))
        n.return_after_freeze.assert_called_once_with(12., (4., 7.))
        n.begin_inspection.assert_not_called()
        n.thermal_enabled = True
        flight.SurveyFlight.wait_for_map_freeze(n, 12., (4., 7.))
        n.begin_inspection.assert_called_once()
        n.frozen_map.revision = 0
        flight.SurveyFlight.wait_for_map_freeze(n, 12., (4., 7.))
        n.begin_inspection.assert_called_once()
        self.assertEqual(n.return_after_freeze.call_count, 2)

    def test_result_contains_missing_modules(self):
        n, server = self.node, self.server
        server.handle = Mock(is_cancel_requested=False)
        server.done = Mock()
        server.done.done.return_value = False
        server.mission_id = n.mission_context.mission_id
        n.failure = 'Unvollständig'
        n.frozen_map.modules.append(Obj(id=8))
        n.measured_modules = {7}
        n.result_measurements[7] = Obj(module_id=7, state=3)
        server.complete(n.failure, landed=True)
        result, landed = server.done.set_result.call_args.args[0]
        self.assertTrue(landed)
        self.assertFalse(result.success)
        self.assertEqual([m.state for m in result.thermal_report.measurements], [3, 0])

    def test_reservation(self):
        self.assertTrue(self.server.accept(Obj()))
        self.node.prepare.assert_called_once()
        self.assertTrue(self.node.prepare.call_args.kwargs['check_only'])
        self.assertFalse(self.server.accept(Obj()))
        response = flight.SurveyFlight.start(Obj(action=self.server), None, Obj(success=False))
        self.assertFalse(response.success)

    def test_feedback_never_regresses(self):
        server = self.server
        server.handle, server.done, server.progress = Mock(), Obj(done=lambda: False), 0.
        for phase in (0, 1, 2, 3, 4):
            self.node.mission_context.phase = phase
            server.feedback()
        values = [call.args[0].progress for call in server.handle.publish_feedback.call_args_list]
        self.assertEqual(values, [0., .45, .5, .9, 1.])

    def test_measurement_order_and_identity(self):
        n = self.node
        for sec, revision, uid, mid in [(8, 3, 1, 7), (7, 3, 1, 7), (9, 4, 1, 7),
                                        (9, 3, 2, 7), (9, 3, 1, 8), (11, 3, 1, 7)]:
            stamp = Obj(sec=sec, nanosec=0)
            measurement = Obj(module_id=mid, image_stamp=stamp, state=3, valid_pixel_count=20,
                              mean_temperature_c=41., max_temperature_c=60.)
            report = Obj(header=Obj(frame_id='map', stamp=stamp), module_map_revision=revision,
                         mission_id=Obj(uuid=[uid]), measurements=[measurement])
            flight.SurveyFlight.on_thermal_report(n, report)
        self.assertEqual(n.thermal_measurements, {7: 8_000_000_000})
        n.measurement_arrived_ns = 9_000_000_000
        n.measurement_deadline = 21.
        self.assertFalse(flight.SurveyFlight.wait_for_thermal_measurement(n, 10.))
        self.assertTrue(flight.SurveyFlight.wait_for_thermal_measurement(n, 22.))
        self.assertFalse(n.measured_modules)
        n.measurement_arrived_ns = 8_000_000_000
        self.assertTrue(flight.SurveyFlight.wait_for_thermal_measurement(n, 10.))
        self.assertEqual(n.measured_modules, {7})

    def test_down_cloud(self):
        data = bytearray(65 * 49 * 12)
        cloud = Obj(width=65, height=49, data=data, point_step=12, row_step=780,
                    fields=[Obj(name=k, datatype=7, offset=4*i) for i, k in enumerate('xyz')],
                    is_bigendian=False, header=Obj(stamp=Obj(sec=1, nanosec=0)))
        tf = Obj(rotation=Obj(x=0., y=1., z=0., w=1.), translation=Obj(z=10.))

        def ray(offset, depth):
            struct.pack_into('<fff', data, (24*65 + 32 + offset)*12, depth, 0., 0.)

        for offset in (-65, 65, -1, 1):
            ray(offset, 4.)
        ray(0, float('nan'))
        self.assertAlmostEqual(project_surface(cloud, tf).up, 6.)
        ray(1, 10.)
        self.assertIsNone(project_surface(cloud, tf))
        ray(0, 4.)
        self.assertAlmostEqual(project_surface(cloud, tf).up, 6.)
        cloud.width = 64
        self.assertIsNone(project_surface(cloud, tf))

    def test_action_success_and_cancel(self):
        async def run(cancel, landed):
            s, n = self.server, self.node
            n.failure = ''
            n.phase = 'idle'
            n.thermal_enabled = False
            h = Mock(is_cancel_requested=False)
            self.assertTrue(s.accept(h.request))
            task = asyncio.create_task(s.execute(h))
            await asyncio.sleep(0)
            n.phase = 'route'
            if cancel:
                h.is_cancel_requested = True
                s.poll_cancel()
                n.request_land.assert_called_once()
                self.assertFalse(task.done())
            s.complete('Ende', landed=landed)
            result = await task
            self.assertFalse(s.reserved)
            self.assertEqual(result.success, landed and not cancel)
            self.assertEqual(result.thermal_report.measurements, [])
            if not landed:
                h.abort.assert_called_once()
            elif cancel:
                h.canceled.assert_called_once()
            else:
                h.succeed.assert_called_once()
            n.request_land.reset_mock()

        for case in [(False, True), (True, True), (True, False)]:
            asyncio.run(run(*case))


class RoofTracking(unittest.TestCase):
    """Feed synthetic ranges and panel gaps to the height controller."""
    def setUp(self):
        n = self.n = Obj(roof_reference=6., roof_up=6., roof_stamp=0.,
                         roof_waiting=False, roof_speed_scale=1., command_up=10.,
                         max_up=16., hold_reason=None, deadline=100., get_logger=Mock(),
                         return_after_freeze=Mock(), motion='survey', command_xy=(0., 0.),
                         last_step=0., highest_up=10., segment=0, goals=[(20., 0.)],
                         lidar=Mock(), stream=Mock(return_value=True), draw=Mock())
        for name in ('track_roof', 'change_height', 'hold_position', 'motion_ready',
                     'confirm_roof_step', 'follow'):
            setattr(n, name, getattr(flight.SurveyFlight, name).__get__(n))
        self.now = 0.

    def sample(self, altitude, roof=6., overhead=()):
        """Advance the test clock and apply a single roof observation."""
        self.now += .1
        surface = Obj(up=roof, center_up=roof, stamp=self.now) if roof is not None else None
        return self.n.track_roof((0., 0., altitude), (0., 0.), Obj(points=overhead),
                                 surface, self.now, .1)

    def test_mapping_starts_at_first_settled_waypoint(self):
        n = self.n
        n.motion = 'approach'
        n.goals = [(0., 0.), (2., 0.)]
        n.arrived_since = None
        n.breadcrumbs = []
        n.motion_ready = Mock(return_value=True)
        n.publish_mission_phase = Mock()
        n.set_leg_deadline = Mock()
        n.lidar.snapshot.return_value = (None, None, None)
        local = Obj(x=0., y=0., z=-10., vx=0., vy=0., vz=0.)
        n.follow(local, .1)
        n.publish_mission_phase.assert_not_called()
        n.follow(local, .5)
        n.follow(local, .6)
        n.publish_mission_phase.assert_called_once_with(flight.MissionContext.SURVEY)
        self.assertEqual(n.motion, 'survey')

    def test_noise_does_not_move_vertical_command(self):
        for roof in [6.03, 5.97, 6.02, 6.00] * 20:
            self.assertTrue(self.sample(10., roof))
            self.assertEqual(self.n.command_up, 10.)
            self.assertEqual(self.n.roof_speed_scale, 1.)

    def test_brake_stop_and_resume(self):
        self.assertTrue(self.sample(9.86))
        self.assertAlmostEqual(self.n.roof_speed_scale, .6)
        self.assertFalse(self.sample(9.79))
        self.assertFalse(self.sample(9.82))
        self.assertTrue(self.sample(9.90))
        self.assertTrue(self.sample(10.))
        self.assertEqual(self.n.roof_speed_scale, 1.)

    def test_missing_and_off_roof(self):
        self.assertFalse(self.sample(10., None))
        self.assertFalse(self.sample(10., 0.))
        self.assertFalse(self.sample(10., 7.))
        self.assertEqual(self.n.command_up, 10.)

    def test_obstructed_climb(self):
        self.assertFalse(self.sample(10., 6.15, [(0., 0., 10.5)]))
        self.assertEqual(self.n.command_up, 10.)

    @staticmethod
    def panel_cloud(position, pitch, tick):
        """Ray intersections with three tilted rows above a lower flat roof."""
        from math import pi, tan
        data = bytearray(65 * 49 * 12)
        stamp = Obj(sec=tick // 10, nanosec=(tick % 10)*100000000)
        cloud = Obj(width=65, height=49, data=data, point_step=12, row_step=780,
                    fields=[Obj(name=k, datatype=7, offset=4*i) for i, k in enumerate('xyz')],
                    is_bigendian=False, header=Obj(stamp=stamp))
        tf = Obj(rotation=Obj(x=0., y=1., z=0., w=1.), translation=Obj(z=10.72))
        for row in range(49):
            slope = tan((row-24)*pi/96)
            depth = 10.72 - 6.
            for center in (-pitch, 0., pitch):
                hit = (10.72 - 6.6 - .255*(position-center)) / (1 + .255*slope)
                if abs(position + slope*hit - center) <= .50:
                    depth = min(depth, hit)
            for col in range(65):
                struct.pack_into('<fff', data, (row*65+col)*12, depth,
                                 depth*tan((col-32)*pi/128), depth*slope)
        return cloud, tf

    def test_tilted_rows_and_gaps(self):
        for pitch in (2.30, 2.35):
            self.setUp()
            n = self.n
            n.roof_reference = 6.6
            n.roof_up = None
            n.command_up = 10.72
            commands, centers = [], []
            for tick in range(1, 82):
                pos = (tick-41)*pitch/40
                surface = project_surface(*self.panel_cloud(pos, pitch, tick))
                centers.append(surface.center_up)
                ready = n.track_roof((0., pos, 10.72), (pos, 0.), Obj(points=[]),
                                     surface, tick/10, .1)
                self.assertTrue(ready)
                commands.append(n.command_up)
            self.assertGreater(max(centers) - min(centers), .65)
            self.assertLess(max(commands) - min(commands), .04)

    def test_nearby_panels_do_not_mask_edge(self):
        cloud, tf = self.panel_cloud(0., 2.35, 1)
        struct.pack_into('<fff', cloud.data, (24*65+32)*12, 10.72, 0., 0.)
        surface = project_surface(cloud, tf)
        self.assertGreater(surface.up, 6.5)
        self.assertFalse(self.n.track_roof((0., 0., 10.), (0., 0.), Obj(points=[]),
                                           surface, .1, .1))

    def test_x500_side_returns_during_climb(self):
        cloud, tf = self.panel_cloud(0., 2.35, 1)
        baseline = project_surface(cloud, tf)
        for col in (0, 1, 5, 59, 63, 64):
            for row in (18, 30, 48):
                y = -.14 if col < 6 else .14
                struct.pack_into('<fff', cloud.data, (row*65+col)*12, .145, y, .165)
        self.assertEqual(project_surface(cloud, tf), baseline)
        struct.pack_into('<fff', cloud.data, (24*65+32)*12, .145, 0., 0.)
        self.assertAlmostEqual(project_surface(cloud, tf).center_up, 10.72 - .145)

    def test_stray_and_distant_points(self):
        cloud, tf = self.panel_cloud(0., 2.35, 1)
        for col in (30, 31, 48, 49, 50):
            struct.pack_into('<fff', cloud.data, (24*65+col)*12,
                             2., 0.1 if col < 32 else 2., 0.)
        self.assertLess(project_surface(cloud, tf).up, 6.75)

    def test_slope_with_vertical_lag(self):
        # Ideal horizontal tracking, first-order vertical lag. No PX4 dynamics.
        n = self.n
        up = 10.
        speed_scales = []
        for tick in range(1, 200):
            now = tick * .1
            x = n.command_xy[0]
            roof = 6. + .45 * min(x, max(0., 4. - x))
            cloud = Obj(points=[])
            n.lidar.snapshot.return_value = (cloud, cloud, Obj(up=roof, center_up=roof, stamp=now))
            local = Obj(x=x, y=0., z=-up, vx=.5, vy=0., vz=0.)
            previous = n.command_up
            n.follow(local, now)
            self.assertLessEqual(abs(n.command_up - previous), .040001)
            self.assertGreater(n.command_xy[0], x)
            speed_scales.append(n.roof_speed_scale)
            up += .10 * (n.command_up - up)
            if x > 5.5:
                break
        self.assertGreater(x, 5.5)
        self.assertLess(min(speed_scales), .8)
        self.assertAlmostEqual(up, 10., delta=.07)


if __name__ == '__main__':
    unittest.main()
