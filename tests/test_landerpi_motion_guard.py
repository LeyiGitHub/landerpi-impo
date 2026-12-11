"""Run the real guard/pulse/handler code without loading ROS or opening hardware."""
import importlib.util
import io
import json
import math
from pathlib import Path
import random
import socket
import struct
import sys
import threading
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from deploy.landerpi import scan_guard


ROOT = Path(__file__).resolve().parents[1]


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0., y=0., z=0.)
        self.angular = SimpleNamespace(x=0., y=0., z=0.)


def load_worker():
    # Replace hardware imports only. All tested control methods are the real
    # source, and constructing a ROS Node is deliberately prohibited.
    modules = {name: ModuleType(name) for name in (
        "grasp_geometry", "tabletop_map", "cv2", "numpy", "rclpy", "rclpy.node",
        "geometry_msgs", "geometry_msgs.msg", "ros_robot_controller_msgs",
        "ros_robot_controller_msgs.srv", "ros_robot_controller_msgs.msg",
        "servo_controller_msgs", "servo_controller_msgs.msg", "websocket", "yaml")}
    class Node:
        def __init__(self, *args, **kwargs):
            raise AssertionError("Offline tests must not create hardware nodes")
    modules["rclpy.node"].Node = Node
    modules["geometry_msgs.msg"].Twist = Twist
    for module, names in (
        ("ros_robot_controller_msgs.srv", ("GetBusServoState",)),
        ("ros_robot_controller_msgs.msg", ("GetBusServoCmd",)),
        ("servo_controller_msgs.msg", ("ServosPosition", "ServoPosition")),
    ):
        for name in names:
            setattr(modules[module], name, type(name, (), {}))
    modules["scan_guard"] = scan_guard
    spec = importlib.util.spec_from_file_location("offline_landerpi_worker", ROOT/"deploy/landerpi/motion_worker.py")
    worker = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(worker)
    return worker


m = load_worker()


def scan(ranges=None):
    return {"range_min": .02, "range_max": 8., "angle_min": -math.pi,
            "angle_increment": math.pi/180, "ranges": ranges if ranges is not None else [1.]*360,
            "header": {"frame_id": "lidar_frame", "stamp": {"sec": 100, "nanosec": 250000000}}}


def original_reduction(message):
    """Frozen pre-change policy, to catch accidental changes in allowed motion."""
    front, rear, left, right, around = [], [], [], [], []
    for i, v in enumerate(message["ranges"]):
        if v is None or not message["range_min"] <= v <= message["range_max"]:
            continue
        a = message["angle_min"]+i*message["angle_increment"]
        around.append(v)
        if math.cos(a) > .70: front.append(v)
        if math.cos(a) < -.70: rear.append(v)
        if math.sin(a) > .70: left.append(v)
        if math.sin(a) < -.70: right.append(v)
    return ({"advance": min(front) if len(front)>=8 else 0,
             "rear": min(rear) if rear else 0,
             "left": min(left) if len(left)>=8 else 0,
             "right": min(right) if len(right)>=8 else 0,
             "turn": min(around) if len(around)>=32 else 0}, len(rear))


class Rig(m.Robot):
    def __init__(self):
        self.lock = threading.Lock()
        self.busy = threading.Lock()
        self.cancel = threading.Event()
        self.now = 1.
        self.drive, self.servos = Mock(), Mock()
        self.drive.get_subscription_count.return_value = 1
        self.servos.get_subscription_count.return_value = 1
        self.log = Mock()
        self.stop_reason = "motion_stopped"
        self.optional_wheels = False
        self.wheel_guard_tripped = False
        self.expires = 0
        self.direction = ""
        self.requested_velocity = {"linear_x": 0., "linear_y": 0., "angular_z": 0.}
        self.last_guard_stop = None
        self.target = [313, 350]
        self.apply_scan(scan())

    def get_logger(self):
        return self.log

    def apply_scan(self, message):
        self.scan_analysis = scan_guard.analyze_scan(message)
        self.clearance = self.scan_analysis["clearance_m"]
        self.rear_returns = self.scan_analysis["valid_returns"]["rear"]
        self.scan_at = self.now

    def wait(self, seconds, client, end):
        self.now += seconds
        self.scan_at = self.now


class ScanEvidenceTests(unittest.TestCase):
    def test_original_decisions_match_for_sparse_invalid_and_dense_scans(self):
        rng = random.Random(42)
        for _ in range(150):
            values = [rng.choice([None, float('nan'), float('inf'), -.01, .01, 8.1, rng.uniform(.02, 8)])
                      for i in range(rng.randint(0, 720))]
            message = scan(values)
            message["angle_min"] = rng.uniform(-math.pi, math.pi)
            message["angle_increment"] = rng.choice([-1, 1])*rng.uniform(.001, .03)
            self.assertEqual(m.scan_clearances(message), original_reduction(message))

    def test_single_close_beam_and_neighbors_are_retained(self):
        message = scan()
        message["ranges"][90] = .034  # right (-90 / 270 degrees)
        message["ranges"][89] = None
        message["intensities"] = [12.]*360
        result = scan_guard.analyze_scan(message)
        closest = result["nearest_returns"]["turn"]
        self.assertEqual(closest["angle_deg"], 270.)
        self.assertEqual(closest["index"], 90)
        self.assertEqual(closest["intensity"], 12.)
        self.assertEqual(closest["distance_m"], .034)
        self.assertIsNone(closest["neighbors"][1]["distance_m"])
        self.assertEqual(result["clearance_m"]["turn"], .034)

    def test_few_returns_are_distinguished_from_a_clear_sector(self):
        message = scan([None]*360)
        message["ranges"][90] = .034
        result = scan_guard.analyze_scan(message)
        self.assertEqual(result["clearance_m"]["right"], 0)
        self.assertEqual(result["valid_returns"]["right"], 1)
        self.assertEqual(result["nearest_returns"]["right"]["distance_m"], .034)
        self.assertEqual(result["clearance_m"]["turn"], 0)

    def test_evidence_does_not_change_when_new_scan_and_velocity_arrive(self):
        message = scan()
        message["ranges"][90] = .034
        analysis = scan_guard.analyze_scan(message)
        velocity = {"angular_z": -.45}
        event = scan_guard.stop_evidence("turn", analysis["clearance_m"], 1., 1.1,
                                         analysis, m.STOP_DISTANCES_M, velocity)
        analysis["clearance_m"]["turn"] = .7
        message["header"]["stamp"]["sec"] = 999
        velocity["angular_z"] = 0
        self.assertEqual(event["clearance_m"]["turn"], .034)
        self.assertEqual(event["scan_analysis"]["scan"]["stamp"]["sec"], 100)
        self.assertEqual(event["requested_velocity"]["angular_z"], -.45)
        self.assertFalse(event["source_verified"])

    def test_stale_scan_has_priority_over_close_return(self):
        event = scan_guard.stop_evidence("turn", {"turn": .034}, 1., 2., None,
                                         m.STOP_DISTANCES_M, {})
        self.assertEqual(event["cause"], "scan_stale")

    def test_invalid_ranges_and_intensities_produce_strict_json(self):
        message = scan([None, float('nan'), float('inf'), .03])
        message["intensities"] = [0, 1, 2, float('inf')]
        result = scan_guard.analyze_scan(message)
        self.assertIsNone(result["nearest_returns"]["turn"]["intensity"])
        json.dumps(result, allow_nan=False)

    def test_raw_topic_label_is_preserved_for_comparison(self):
        self.assertEqual(scan_guard.analyze_scan(scan(), topic="/scan_raw")["scan"]["topic"], "/scan_raw")


class MotionGuardTests(unittest.TestCase):
    def setUp(self):
        self.rig = Rig()
        self.clock = patch.object(m, "CLOCK", lambda: self.rig.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        client, peer = socket.socketpair()
        self.client = client
        self.addCleanup(client.close)
        self.addCleanup(peer.close)

    def near_scan(self):
        message = scan()
        message["ranges"][90] = .034
        self.rig.apply_scan(message)

    def test_block_before_motion_records_attempt_and_sends_only_zero(self):
        self.near_scan()
        with self.assertRaises(m.MotionGuardBlocked) as caught:
            self.rig.move({"direction": "turn_right", "angle_deg": 90}, self.client, 30)
        event = caught.exception.evidence
        self.assertEqual(event["cause"], "near_return")
        self.assertEqual(event["requested_velocity"]["angular_z"], -.45)
        self.assertEqual(event["scan_analysis"]["nearest_returns"]["turn"]["angle_deg"], 270)
        self.assertTrue(self.rig.drive.publish.called)
        self.assertTrue(all(c.args[0].angular.z == 0 for c in self.rig.drive.publish.call_args_list))

    def test_scan_loop_commits_only_fresh_filtered_scan_and_matching_evidence(self):
        valid = scan()
        valid["ranges"][90] = .034
        wrong_frame, stale = scan(), scan()
        wrong_frame["header"]["frame_id"] = "camera_frame"
        stale["header"]["stamp"]["sec"] = 97
        ws = Mock()
        ws.recv.side_effect = [json.dumps({"topic": topic, "msg": message}) for topic, message in (
            ("/scan", wrong_frame), ("/scan_raw", scan()), ("/scan", stale), ("/scan", valid))]
        with patch.object(m.rclpy, "ok", side_effect=[True]*5+[False, False], create=True), \
             patch.object(m.websocket, "create_connection", return_value=ws, create=True), \
             patch.object(m.time, "time", return_value=100.5):
            self.rig.scan_loop()
        self.assertEqual(self.rig.clearance["turn"], .034)
        self.assertEqual(self.rig.scan_analysis["nearest_returns"]["turn"]["distance_m"], .034)
        self.assertEqual(self.rig.scan_at, self.rig.now)
        self.assertEqual(ws.recv.call_count, 4)
        ws.close.assert_called_once()

    def test_defaults_and_explicit_angle_keep_their_full_pulse(self):
        for params, expected_duration in (
            ({"direction": "forward"}, .12/.075),
            ({"direction": "backward"}, .06/.075),
            ({"direction": "strafe_left"}, .12/.055),
            ({"direction": "turn_left"}, math.radians(45)/.45),
            ({"direction": "turn_right", "angle_deg": 90}, math.radians(90)/.45),
        ):
            with self.subTest(params=params), patch.object(self.rig, "pulse") as pulse:
                self.rig.move(params, self.client, 30)
                pulse.assert_called_once()
                self.assertAlmostEqual(pulse.call_args.args[2], expected_duration)

    def test_all_six_axes_send_expected_velocity_then_stop(self):
        for direction, expected in (
            ("forward", (.075, 0, 0)), ("backward", (-.075, 0, 0)),
            ("strafe_left", (0, .055, 0)), ("strafe_right", (0, -.055, 0)),
            ("turn_left", (0, 0, .45)), ("turn_right", (0, 0, -.45)),
        ):
            with self.subTest(direction=direction):
                self.rig.drive.publish.reset_mock()
                self.rig.move({"direction": direction}, self.client, 100)
                velocities = [(c.args[0].linear.x, c.args[0].linear.y, c.args[0].angular.z)
                              for c in self.rig.drive.publish.call_args_list]
                self.assertEqual(set(velocities[:-1]), {expected})
                self.assertEqual(velocities[-1], (0, 0, 0))

    def test_existing_rear_limits_and_sparse_near_return_still_apply(self):
        message = scan([None if math.cos(-math.pi+i*math.pi/180)<-.7 else 1. for i in range(360)])
        self.rig.apply_scan(message)
        self.rig.move({"direction": "backward"}, self.client, 30)
        with self.assertRaisesRegex(ValueError, "no_return_reverse_max_6_cm"):
            self.rig.move({"direction": "backward", "distance_cm": 7}, self.client, 30)
        message["ranges"][0] = .035
        self.rig.apply_scan(message)
        with self.assertRaises(m.MotionGuardBlocked):
            self.rig.move({"direction": "backward"}, self.client, 30)

    def test_watchdog_sends_zero_before_recording_and_freezes_stop_scan(self):
        self.near_scan()
        self.rig.direction = "turn"
        self.rig.requested_velocity["angular_z"] = -.45
        self.rig.expires = self.rig.now+.14
        real_record = self.rig.record_guard_stop_locked
        def record(direction):
            self.assertEqual(self.rig.drive.publish.call_args.args[0].angular.z, 0)
            self.assertTrue(self.rig.cancel.is_set())
            real_record(direction)
        self.rig.record_guard_stop_locked = record
        self.rig.watchdog()
        self.rig.apply_scan(scan())
        with self.assertRaises(m.MotionGuardBlocked) as caught:
            self.rig.check(self.client, 30)
        self.assertEqual(caught.exception.evidence["clearance_m"]["turn"], .034)
        self.assertEqual(self.rig.clearance["turn"], 1.)

    def test_new_close_return_interrupts_a_full_turn(self):
        def wait(seconds, client, end):
            self.rig.now += seconds
            self.near_scan()
            self.rig.watchdog()
            self.rig.check(client, end)
        self.rig.wait = wait
        with self.assertRaises(m.MotionGuardBlocked):
            self.rig.move({"direction": "turn_right", "angle_deg": 90}, self.client, 30)
        messages = [c.args[0] for c in self.rig.drive.publish.call_args_list]
        self.assertTrue(any(msg.angular.z < 0 for msg in messages))
        self.assertEqual(messages[-1].angular.z, 0)
        self.assertLess(self.rig.now, 1.2)

    def test_expired_scan_and_missing_scan_are_distinguished(self):
        for missing in (True, False):
            self.rig.apply_scan(scan([None]*360) if missing else scan())
            if not missing: self.rig.scan_at = -2
            with self.assertRaises(m.MotionGuardBlocked) as caught:
                self.rig.move({"direction": "forward"}, self.client, 30)
            self.assertEqual(caught.exception.evidence["cause"],
                             "insufficient_scan_returns" if missing else "scan_stale")

    def test_optional_wheels_stop_without_cancelling_arm_sequence(self):
        self.near_scan()
        self.assertFalse(self.rig.pulse(0., -.45, .2, self.client, 30, optional=True))
        self.assertFalse(self.rig.cancel.is_set())
        self.assertTrue(self.rig.wheel_guard_tripped)
        self.assertEqual(self.rig.last_guard_stop["cause"], "near_return")

    def test_diagnostic_or_logger_failure_does_not_allow_motion(self):
        self.near_scan()
        self.rig.log.warning.side_effect = RuntimeError("logger unavailable")
        with patch.object(scan_guard, "stop_evidence", side_effect=RuntimeError("diagnostics unavailable")):
            with self.assertRaises(m.MotionGuardBlocked) as caught:
                self.rig.move({"direction": "turn_right"}, self.client, 30)
        self.assertEqual(caught.exception.evidence["cause"], "evidence_unavailable")
        self.assertTrue(all(c.args[0].angular.z == 0 for c in self.rig.drive.publish.call_args_list))

    def test_watchdog_diagnostic_failure_still_latches_stop(self):
        self.near_scan()
        self.rig.direction = "turn"
        self.rig.expires = self.rig.now+.14
        self.rig.log.warning.side_effect = RuntimeError("logger unavailable")
        with patch.object(scan_guard, "stop_evidence", side_effect=RuntimeError("diagnostics unavailable")):
            self.rig.watchdog()
        self.rig.apply_scan(scan())
        with self.assertRaises(m.MotionGuardBlocked):
            self.rig.check(self.client, 30)
        self.assertEqual(self.rig.expires, 0)
        self.assertTrue(self.rig.cancel.is_set())
        self.assertEqual(self.rig.drive.publish.call_args.args[0].angular.z, 0)

    def test_user_stop_has_no_unrelated_historical_guard_evidence(self):
        self.near_scan()
        with self.assertRaises(m.MotionGuardBlocked):
            self.rig.move({"direction": "turn_right"}, self.client, 30)
        self.rig.halt()
        with self.assertRaisesRegex(ValueError, "motion_stopped") as caught:
            self.rig.check(self.client, 30)
        self.assertNotIsInstance(caught.exception, m.MotionGuardBlocked)

    def test_motion_status_returns_an_independent_historical_snapshot(self):
        self.near_scan()
        with self.assertRaises(m.MotionGuardBlocked):
            self.rig.move({"direction": "turn_right"}, self.client, 30)
        status = self.rig.motion_status()
        status["last_guard_stop"]["clearance_m"]["turn"] = 99
        status["clearance_m"]["turn"] = 99
        self.assertEqual(self.rig.last_guard_stop["clearance_m"]["turn"], .034)
        self.assertEqual(self.rig.clearance["turn"], .034)

    def test_handler_keeps_invocation_evidence_even_if_status_is_newer_or_fails(self):
        for status_fails in (False, True):
            self.near_scan()
            self.rig.cancel.clear()
            with self.assertRaises(m.MotionGuardBlocked) as caught:
                self.rig.move({"direction": "turn_right"}, self.client, 30)
            error = caught.exception
            self.rig.apply_scan(scan())
            robot = Mock()
            robot.execute.side_effect = [error, RuntimeError("status unavailable") if status_fails else self.rig.motion_status()]
            robot.get_logger.return_value.info.side_effect = [None, RuntimeError("result logger unavailable")]
            handler = object.__new__(m.Handler)
            handler.server = SimpleNamespace(robot=robot, client_uid=1000)
            handler.request = Mock()
            handler.request.getsockopt.return_value = struct.pack("3i", 123, 1000, 1000)
            handler.rfile = io.BytesIO((json.dumps({"command": "motion.move", "params": {"direction": "turn_right"}, "deadline": 30})+'\n').encode())
            handler.wfile = io.BytesIO()
            # SO_PEERCRED is Linux-only; the request itself is a fake socket.
            with patch.object(socket, "SO_PEERCRED", 17, create=True):
                handler.handle()
            result = json.loads(handler.wfile.getvalue())
            self.assertFalse(result["ok"])
            self.assertEqual(result["error"], "obstacle_or_scan_unavailable")
            self.assertEqual(result["guard_stop"]["clearance_m"]["turn"], .034)
            self.assertEqual(robot.execute.call_count, 2)
            self.assertEqual(robot.execute.call_args_list[1].args[0], "motion.status")
            if status_fails:
                self.assertEqual(result["motion_status_error"], "status unavailable")
            else:
                self.assertEqual(result["motion_status_after_stop"]["clearance_m"]["turn"], 1.)


if __name__ == "__main__":
    unittest.main()
