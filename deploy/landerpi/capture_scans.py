"""Read-only rosbridge capture; subscribes to scans and motion telemetry only."""
import argparse
from contextlib import closing
import json
import math
import sys
import time

if __package__:
    from .scan_guard import analyze_scan
else:
    from scan_guard import analyze_scan


TOPICS = ("/scan_raw", "/scan", "/odom", "/controller/cmd_vel")
MOTION_TOPICS = TOPICS + ("/odom_raw", "/odom_rf2o", "/imu",
                         "/ros_robot_controller/imu_raw", "/ros_robot_controller/set_motor",
                         "/ros_robot_controller/battery")
MAX_EVENTS = 8192


def finite_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite_json(v) for k, v in value.items()}
    if isinstance(value, list):
        return [finite_json(v) for v in value]
    return value


def collect_scans(send, receive, seconds, *, clock=time.monotonic, wall_time=time.time, motion_details=False):
    if not math.isfinite(seconds) or not .5 <= seconds <= 30:
        raise ValueError("capture_seconds_must_be_0.5_to_30")
    topics = MOTION_TOPICS if motion_details else TOPICS
    for topic in topics:
        send(json.dumps({"op": "subscribe", "topic": topic, "throttle_rate": 50 if motion_details else 100, "queue_length": 1}))
    started = clock()
    counts = {topic: 0 for topic in topics}
    stamps = {topic: set() for topic in TOPICS[:2]}
    events = []
    decode_errors = 0
    while clock()-started < seconds and len(events) < MAX_EVENTS:
        try:
            raw = receive()
            if not raw:
                raise ConnectionError("rosbridge_closed_during_capture")
            event = json.loads(raw)
        except TimeoutError:
            continue
        except ValueError:
            decode_errors += 1
            continue
        if not isinstance(event, dict) or event.get("topic") not in topics or not isinstance(event.get("msg"), dict):
            continue
        topic = event["topic"]
        message = finite_json(event["msg"])
        sample = {"topic": topic, "received_at_unix_s": wall_time(), "message": message}
        if topic in stamps:
            if "ranges" not in message:
                continue
            sample["analysis"] = analyze_scan(message, topic=topic)
            stamp = message.get("header", {}).get("stamp", {})
            if "sec" in stamp and "nanosec" in stamp:
                stamps[topic].add((message.get("header", {}).get("frame_id"), stamp["sec"], stamp["nanosec"]))
        counts[topic] += 1
        events.append(sample)
    return {"schema_version": 1, "read_only": True, "motion_commands_sent": False,
            "capture_profile": "motion_details" if motion_details else "scan",
            "duration_s": round(clock()-started, 3), "topic_counts": counts,
            "missing_scan_topics": [topic for topic in stamps if not counts[topic]],
            "missing_telemetry_topics": [topic for topic in topics if topic not in stamps and not counts[topic]],
            "matched_scan_stamps": len(stamps["/scan"] & stamps["/scan_raw"]),
            "decode_errors": decode_errors, "truncated": len(events) >= MAX_EVENTS,
            "events": events}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=8.)
    parser.add_argument("--motion-details", action="store_true",
                        help="Also record motor targets, command-integrated odom, IMU, laser odom and battery; never publishes motion")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not .5 <= args.seconds <= 30:
        parser.error("--seconds must be between 0.5 and 30")
    # websocket-client is already installed in the robot container. Keeping
    # this import here allows --help and offline tests to run on a Mac.
    import websocket
    with closing(websocket.create_connection("ws://127.0.0.1:9090", timeout=2)) as ws:
        ws.settimeout(.5)
        def receive():
            try:
                return ws.recv()
            except websocket.WebSocketTimeoutException as error:
                raise TimeoutError from error
        result = collect_scans(ws.send, receive, args.seconds, motion_details=args.motion_details)
    json.dump(result, sys.stdout, ensure_ascii=False, allow_nan=False)
    sys.stdout.write("\n")
    return 2 if result["missing_scan_topics"] or result["truncated"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
