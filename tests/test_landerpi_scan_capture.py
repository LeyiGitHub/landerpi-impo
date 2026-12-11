import json
import math
import unittest

from deploy.landerpi import capture_scans


def message(topic, missing_near=False):
    ranges = [1.]*360
    ranges[90] = None if missing_near else .034
    return json.dumps({"topic": topic, "msg": {
        "header": {"frame_id": "lidar_frame", "stamp": {"sec": 100, "nanosec": 10}},
        "ranges": ranges, "range_min": .02, "range_max": 8.,
        "angle_min": -math.pi, "angle_increment": math.pi/180}})


class CaptureTests(unittest.TestCase):
    def capture(self, responses, **kwargs):
        now = [0.]
        sent = []
        pending = iter(responses)
        def receive():
            now[0] += .2
            try:
                return next(pending)
            except StopIteration:
                raise TimeoutError
        result = capture_scans.collect_scans(sent.append, receive, 1., clock=lambda: now[0], wall_time=lambda: 100., **kwargs)
        return sent, result

    def test_only_subscribes_and_keeps_raw_filtered_pair_and_velocity(self):
        cmd = json.dumps({"topic": "/controller/cmd_vel", "msg": {"linear": {"x": 0}, "angular": {"z": 0}}})
        sent, result = self.capture([message("/scan_raw"), message("/scan", True), cmd])
        self.assertTrue(result["read_only"])
        self.assertFalse(result["motion_commands_sent"])
        self.assertEqual(result["matched_scan_stamps"], 1)
        self.assertEqual(result["missing_scan_topics"], [])
        self.assertTrue(all(json.loads(s)["op"] == "subscribe" for s in sent))
        raw, filtered = result["events"][:2]
        self.assertEqual(raw["analysis"]["scan"]["topic"], "/scan_raw")
        self.assertEqual(raw["analysis"]["clearance_m"]["turn"], .034)
        self.assertEqual(filtered["analysis"]["clearance_m"]["turn"], 1.)
        self.assertEqual(result["topic_counts"]["/controller/cmd_vel"], 1)

    def test_missing_streams_timeouts_and_invalid_messages_remain_explicit(self):
        _, result = self.capture(["invalid json", "[]", json.dumps({"topic": "/unrelated", "msg": {}}), message("/scan")])
        self.assertEqual(result["missing_scan_topics"], ["/scan_raw"])
        self.assertEqual(result["decode_errors"], 1)
        self.assertEqual(result["matched_scan_stamps"], 0)

    def test_invalid_duration_sends_nothing(self):
        for duration in (0, 31, float('nan'), float('inf')):
            sent = []
            with self.assertRaises(ValueError):
                capture_scans.collect_scans(sent.append, lambda: "", duration)
            self.assertEqual(sent, [])

    def test_nonfinite_sensor_values_remain_valid_json(self):
        result = capture_scans.finite_json({"ranges": [float('nan'), float('inf'), .034]})
        self.assertEqual(result["ranges"], [None, None, .034])
        json.dumps(result, allow_nan=False)

    def test_same_stamp_with_different_coordinate_frame_is_not_a_pair(self):
        other = json.loads(message("/scan"))
        other["msg"]["header"]["frame_id"] = "other_frame"
        _, result = self.capture([message("/scan_raw"), json.dumps(other)])
        self.assertEqual(result["matched_scan_stamps"], 0)

    def test_closed_connection_is_reported_as_failure(self):
        with self.assertRaisesRegex(ConnectionError, "rosbridge_closed"):
            self.capture([""])

    def test_motion_details_records_requested_motor_and_sensor_streams_without_publishing(self):
        motor = {"data": [{"id": 1, "rps": .31}, {"id": 2, "rps": .31}]}
        imu = {"angular_velocity": {"x": 0, "y": 0, "z": .02}}
        sent, result = self.capture([
            json.dumps({"topic": "/ros_robot_controller/set_motor", "msg": motor}),
            json.dumps({"topic": "/imu", "msg": imu}), message("/scan_raw"), message("/scan")
        ], motion_details=True)
        requests = [json.loads(s) for s in sent]
        self.assertEqual({q["topic"] for q in requests}, set(capture_scans.MOTION_TOPICS))
        self.assertTrue(all(q["op"] == "subscribe" and q["throttle_rate"] == 50 for q in requests))
        self.assertEqual(result["capture_profile"], "motion_details")
        self.assertEqual(result["events"][0]["message"], motor)
        self.assertEqual(result["events"][1]["message"], imu)
        self.assertIn("/odom_raw", result["missing_telemetry_topics"])
        self.assertFalse(result["motion_commands_sent"])

    def test_default_profile_ignores_extra_motor_stream_and_retains_original_rate(self):
        sent, result = self.capture([json.dumps({"topic": "/ros_robot_controller/set_motor", "msg": {"data": []}})])
        self.assertEqual({json.loads(s)["topic"] for s in sent}, set(capture_scans.TOPICS))
        self.assertTrue(all(json.loads(s)["throttle_rate"] == 100 for s in sent))
        self.assertEqual(result["events"], [])


if __name__ == "__main__":
    unittest.main()
