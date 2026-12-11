"""Onboard, bounded motion for the four-wheel LanderPi. Runs inside MentorPi ROS."""
import grasp_geometry as geometry
import tabletop_map
import scan_guard
import copy
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import socketserver
import sqlite3
import struct
import threading
import time
import urllib.request

import cv2
import numpy as np
import rclpy
import websocket
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd
from servo_controller_msgs.msg import ServosPosition, ServoPosition

SOCKET = "\0impo-landerpi-motion"
PHOTO = "http://127.0.0.1:8080/snapshot?topic=/ascamera/camera_publisher/rgb0/image"
GROUPS = Path("/home/ubuntu/software/arm_pc/ActionGroups")
HOLD = Path("/home/ubuntu/shared/impo-motion-state/grip-pending")
CLOCK = time.monotonic
PICK_APPROACH_X = .155
PICK_MAX_SECONDS = 90
PICK_GRASP_RESERVE_SECONDS = 25
PICK_ADVANCE_LIMIT_M = .50
MOVE_DEFAULT_DISTANCE_CM = 12
MOVE_DEFAULT_ANGLE_DEG = 45
# Distances are measured from the lidar origin, not the chassis boundary.
STOP_DISTANCES_M = {"advance": .19, "rear": .27, "left": .18, "right": .18, "turn": .18}


def pick_forward_step(x, advanced):
    """Use fresh 3-D range to shorten the next step as the cube gets close."""
    limit, speed = (.10, .09) if x >= .30 else ((.06, .08) if x >= .24 else (.025, .065))
    distance = min(limit, x-(PICK_APPROACH_X-.005), PICK_ADVANCE_LIMIT_M-advanced)
    if distance <= 0:
        raise ValueError("approach_distance_limit")
    return speed, distance/speed

COLORS = {"red": [(0, 11), (169, 179)], "green": [(37, 91)], "blue": [(92, 133)]}


class BlockViewUnavailable(ValueError):
    def __init__(self, reason, box=None):
        super().__init__(reason)
        self.box = box


class MotionGuardBlocked(ValueError):
    def __init__(self, reason, evidence):
        super().__init__(reason)
        self.evidence = evidence


def camera_frame():
    with urllib.request.urlopen(PHOTO, timeout=2) as response:
        raw = response.read(1024 * 1024)
    frame = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    if frame is None or frame.shape[:2] != (400, 640):
        raise ValueError("camera_frame_unavailable")
    return frame


def locate(color):
    return detect(camera_frame(), color)


def block_boxes(frame, color):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = np.zeros(frame.shape[:2], np.uint8)
    for lo, hi in COLORS[color]:
        mask |= cv2.inRange(hsv, (lo, 90, 35), (hi, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    boxes = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        short, long = sorted(cv2.minAreaRect(contour)[1])
        compact = short > .48*long and area >= .55*short*long
        if compact and 140 <= area <= 18000 and 0.52 <= w/h <= 1.75 and area >= 0.50*w*h:
            boxes.append((x+w//2, y+h//2, w, h))
    return boxes


def detect(frame, color):
    boxes = block_boxes(frame,color)
    if len(boxes) > 1:
        raise ValueError("multiple_matching_blocks")
    return boxes[0] if boxes else None


def scan_clearances(m):
    analysis = scan_guard.analyze_scan(m)
    return analysis["clearance_m"], analysis["valid_returns"]["rear"]


class Robot(Node):
    def __init__(self):
        super().__init__("impo_landerpi_motion")
        self.camera = geometry.NativeRGBD(self)
        geometry.RGBD_PROVIDER = self.camera.capture
        self.drive = self.create_publisher(Twist, "/controller/cmd_vel", 1)
        self.servos = self.create_publisher(ServosPosition, "/servo_controller", 1)
        self.feedback = self.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
        self.busy = threading.Lock()
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.stop_reason = "motion_stopped"
        self.optional_wheels = False
        self.wheel_guard_tripped = False
        self.expires = 0
        self.rear_returns = 0
        self.scan_at = 0
        self.clearance = {}
        self.scan_analysis = None
        self.last_guard_stop = None
        self.requested_velocity = {"linear_x": 0., "linear_y": 0., "angular_z": 0.}
        self.direction = ""
        self.create_timer(0.04, self.watchdog)
        threading.Thread(target=self.scan_loop, daemon=True).start()
        cfg = Path("/home/ubuntu/ros2_ws/src/large_models_examples/config/automatic_pick_roi.yaml")
        self.target = yaml.safe_load(cfg.read_text())["/**"]["ros__parameters"]["pick_stop_pixel_coordinate"]
        if len(self.target) != 2 or not (0 < self.target[0] < 640 and 0 < self.target[1] < 400):
            raise ValueError("invalid_pick_calibration")

    def scan_loop(self):
        while rclpy.ok():
            try:
                ws = websocket.create_connection("ws://127.0.0.1:9090", timeout=3)
                try:
                    ws.send(json.dumps({"op":"subscribe","topic":"/scan","throttle_rate":120,"queue_length":1}))
                    while rclpy.ok():
                        event = json.loads(ws.recv())
                        if event.get("topic") != "/scan":
                            continue
                        m = event.get("msg", {})
                        if "ranges" not in m or m["header"]["frame_id"].split("/")[-1] != "lidar_frame":
                            continue
                        stamp = m["header"]["stamp"]
                        if abs(time.time()-stamp["sec"]-stamp["nanosec"]/1e9) > 1.0:
                            continue
                        analysis = scan_guard.analyze_scan(m)
                        with self.lock:
                            self.rear_returns = analysis["valid_returns"]["rear"]
                            self.clearance = analysis["clearance_m"]
                            self.scan_analysis = analysis
                            self.scan_at = CLOCK()
                finally:
                    ws.close()
            except (OSError, ValueError, websocket.WebSocketException):
                time.sleep(0.4)

    def clear(self, direction):
        if CLOCK()-self.scan_at >= .8:
            return False
        if direction=="rear" and self.rear_returns==0:
            return True
        limit = STOP_DISTANCES_M.get(direction, .18)
        return self.clearance.get(direction,0)>limit

    def stop_locked(self):
        self.drive.publish(Twist())
        self.expires = 0

    def record_guard_stop_locked(self, direction):
        # Evidence and logging failures must not prevent the guard from stopping.
        try:
            self.last_guard_stop = scan_guard.stop_evidence(
                direction, self.clearance, self.scan_at, CLOCK(), self.scan_analysis,
                STOP_DISTANCES_M, self.requested_velocity)
        except Exception as error:
            self.last_guard_stop = {"direction": direction, "cause": "evidence_unavailable",
                                    "diagnostic_error": type(error).__name__, "source_verified": False}
        try:
            self.get_logger().warning("motion_guard_stop " + json.dumps(self.last_guard_stop, allow_nan=False))
        except Exception:
            pass

    def motion_status(self):
        with self.lock:
            return {"scan_fresh": CLOCK()-self.scan_at<0.8,"clearance_m":dict(self.clearance),
                    "scan_age_s":round(CLOCK()-self.scan_at,3),
                    "last_guard_stop":copy.deepcopy(self.last_guard_stop),
                    "motion_allowed":{d:self.clear(d) for d in STOP_DISTANCES_M},
                    "stop_distances_m":dict(STOP_DISTANCES_M),
                    "motion_defaults":{"distance_cm":MOVE_DEFAULT_DISTANCE_CM,
                                       "backward_distance_cm":6,"angle_deg":MOVE_DEFAULT_ANGLE_DEG},
                    "base_subscribers":self.drive.get_subscription_count(),"arm_subscribers":self.servos.get_subscription_count(),
                    "rear_valid_returns":self.rear_returns,"rear_observed":self.rear_returns>0,
                    "rear_motion_allowed":self.clear("rear"),"rear_stop_distance_m":STOP_DISTANCES_M["rear"],
                    "distance_reference":"lidar_origin","no_return_reverse_max_cm":6,
                    "rear_policy":"allow_no_return_short_reverse","busy":self.busy.locked(),"grip_pending":HOLD.exists(),"pick_pixel":self.target}

    def watchdog(self):
        with self.lock:
            if not self.expires:
                return
            blocked = not self.clear(self.direction)
            if CLOCK() >= self.expires or blocked or self.cancel.is_set():
                if blocked:
                    reason = "scan_stale" if CLOCK()-self.scan_at >= .8 else "obstacle_or_scan_unavailable"
                    if self.optional_wheels:
                        self.wheel_guard_tripped = True
                    else:
                        self.stop_reason = reason
                        self.cancel.set()
                # Publish zero before building or logging any diagnostics.
                self.stop_locked()
                if blocked:
                    self.record_guard_stop_locked(self.direction)

    def halt(self):
        with self.lock:
            self.stop_reason = "motion_stopped"
            self.cancel.set()
            self.stop_locked()

    def check(self, client, end):
        with self.lock:
            if self.cancel.is_set():
                if self.stop_reason in ("obstacle_or_scan_unavailable", "scan_stale"):
                    raise MotionGuardBlocked(self.stop_reason, self.last_guard_stop)
                raise ValueError(self.stop_reason)
        if CLOCK() >= end or select.select([client], [], [], 0)[0]:
            raise ValueError("stopped_or_deadline")

    def wait(self, seconds, client, end):
        until = CLOCK()+seconds
        while CLOCK()<until:
            self.check(client, end)
            time.sleep(min(0.035,max(0,until-CLOCK())))

    def pulse(self, linear, angular, duration, client, end, lateral=0.0, *, optional=False):
        direction = "advance" if linear else "turn"
        if linear < 0:
            direction = "rear"
        if lateral:
            direction = "left" if lateral > 0 else "right"
        if self.drive.get_subscription_count()<1:
            raise ValueError("base_controller_offline")
        until = CLOCK()+duration
        with self.lock:
            self.optional_wheels = optional
            self.wheel_guard_tripped = False
            self.requested_velocity = {"linear_x": linear, "linear_y": lateral, "angular_z": angular}
        try:
            while CLOCK()<until:
                self.check(client, end)
                with self.lock:
                    if direction=="rear" and self.rear_returns==0 and abs(linear)*duration>.0601:
                        raise ValueError("no_return_reverse_max_6_cm")
                    if self.cancel.is_set():
                        if self.stop_reason in ("obstacle_or_scan_unavailable", "scan_stale"):
                            raise MotionGuardBlocked(self.stop_reason, self.last_guard_stop)
                        raise ValueError(self.stop_reason)
                    if self.wheel_guard_tripped or not self.clear(direction):
                        if not self.wheel_guard_tripped:
                            self.stop_locked()
                            self.record_guard_stop_locked(direction)
                        if optional:
                            self.wheel_guard_tripped = True
                            break
                        raise MotionGuardBlocked("obstacle_or_scan_unavailable", self.last_guard_stop)
                    msg = Twist()
                    msg.linear.x, msg.linear.y, msg.angular.z = linear, lateral, angular
                    self.direction = direction
                    self.expires = min(until,CLOCK()+0.14)
                    self.drive.publish(msg)
                self.wait(min(0.07,max(0,until-CLOCK())), client, end)
        finally:
            with self.lock:
                self.stop_locked()
                self.optional_wheels = False
                completed = not self.wheel_guard_tripped
        self.wait(max(0, until-CLOCK()) + .22, client, end)
        return completed

    def move(self, params, client, end):
        direction = params.get("direction")
        if direction in ("turn_left","turn_right"):
            if params.keys() - {"direction","angle_deg"}:
                raise ValueError("turn_requires_angle_deg")
            angle = params.get("angle_deg", MOVE_DEFAULT_ANGLE_DEG)
            if type(angle) is not int or not 1 <= angle <= 90:
                raise ValueError("angle_deg_must_be_1_to_90")
            angular = .45 if direction=="turn_left" else -.45
            self.pulse(0., angular, math.radians(angle)/abs(angular), client, end)
            return {"status":"motion_pulse_finished","direction":direction,"requested_angle_deg":angle}
        axes = {"forward":(1,0),"backward":(-1,0),"strafe_left":(0,1),"strafe_right":(0,-1)}
        if direction not in axes or params.keys() - {"direction","distance_cm","rear_path_confirmed"}:
            raise ValueError("invalid_translation_arguments")
        # An unobserved rear retains the existing six-centimetre bound.
        default_distance = 6 if direction == "backward" else MOVE_DEFAULT_DISTANCE_CM
        distance = params.get("distance_cm", default_distance)
        if type(distance) is not int or not 1 <= distance <= 30:
            raise ValueError("distance_cm_must_be_1_to_30")
        confirmed = params.get("rear_path_confirmed",False)
        if "rear_path_confirmed" in params and (direction!="backward" or type(confirmed) is not bool):
            raise ValueError("rear_confirmation_only_for_backward")
        x,y = axes[direction]
        speed = .055 if y else .075
        self.pulse(x*speed, 0., distance/(100*speed), client, end, lateral=y*speed)
        return {"status":"motion_pulse_finished","direction":direction,"requested_distance_cm":distance,"rear_policy":"allow_no_return_short_reverse" if direction=="backward" else None}

    def arm(self, name, client, end, *, preserve_grip=False):
        if self.servos.get_subscription_count()<1:
            raise ValueError("arm_controller_offline")
        with sqlite3.connect((GROUPS/(name+".d6a")).as_uri()+"?mode=ro",uri=True) as db:
            steps = db.execute("SELECT * FROM ActionGroup ORDER BY 1").fetchall()
        if not steps or any(len(r)!=8 or not 0<r[1]<=5000 or any(not 0<=p<=1000 for p in r[2:]) for r in steps):
            raise ValueError("invalid_factory_action")
        if CLOCK()+sum(r[1] for r in steps)/1000+0.2>=end:
            raise ValueError("insufficient_time_for_action")
        for row in steps:
            self.check(client,end)
            msg = ServosPosition()
            msg.duration = row[1]/1000
            msg.position_unit = "pulse"
            msg.position = [ServoPosition(id=i,position=float(v)) for i,v in zip((1,2,3,4,5,10),row[2:])
                            if not (preserve_grip and i==10)]
            self.servos.publish(msg)
            self.wait(msg.duration,client,end)
        return list(steps[-1][2:])

    def reset_arm(self, client, end, *, preserve_grip=True):
        # Homing changes the arm posture, never the existing jaw opening/hold.
        preserve_grip = True
        expected = self.arm("init", client, end, preserve_grip=preserve_grip)
        self.wait(.20, client, end)
        axes = (1,2,3,4,5) if preserve_grip else (1,2,3,4,5,10)
        actual = self.confirmed_pose(expected[:len(axes)], "arm_reset_unconfirmed", client, end, axes)
        return {"status":"arm_reset_completed", "factory_action":"init", "arm_pose_verified":True,
                "servo_ids":list(axes), "measured_pulses":actual, "gripper_preserved":preserve_grip}

    def read_joints(self, client, end, ids=(1,2,3,4,5,10)):
        req = GetBusServoState.Request(cmd=[GetBusServoCmd(id=i, get_position=1) for i in ids])
        if not self.feedback.service_is_ready():
            raise ValueError("joint_feedback_offline")
        future = self.feedback.call_async(req)
        try:
            limit = min(end, CLOCK()+2.5)
            while not future.done():
                self.wait(.035, client, limit)
            result = future.result()
            if not result.success or len(result.state) != len(ids) or any(len(s.position)!=1 for s in result.state):
                raise ValueError("joint_feedback_unavailable")
            return [s.position[0] for s in result.state]
        finally:
            if not future.done():
                future.cancel()

    def send_joints(self, ids, positions, seconds, client, end):
        self.check(client, end)
        msg = ServosPosition(duration=seconds, position_unit="pulse")
        msg.position = [ServoPosition(id=i, position=float(v)) for i,v in zip(ids, positions)]
        self.servos.publish(msg)

    def pose(self, joints, grip, seconds, client, end):
        self.send_joints((1,2,3,4,5,10), [*joints, grip], seconds, client, end)
        self.wait(seconds+.20, client, end)

    def confirmed_pose(self, expected, stage, client, end, ids=(1,2,3,4,5,10)):
        # Allow the bus servos to settle without resending a motion command.
        until = min(end, CLOCK()+.5)
        while True:
            try:
                actual = self.read_joints(client, end, ids)
            except ValueError as exc:
                # A bus read can omit one servo while the arm is settling.
                # Retry only feedback, and never replay the motion.
                if str(exc) != "joint_feedback_unavailable" or CLOCK() >= until:
                    raise
            else:
                if max(abs(a-b) for a,b in zip(actual,expected)) <= 25:
                    self.get_logger().info(f"pose feedback {stage} commanded={expected} measured={actual}")
                    return actual
                if CLOCK() >= until:
                    self.get_logger().warning(f"{stage}: commanded={expected} measured={actual}")
                    raise ValueError(stage)
            self.wait(.09, client, end)

    def measure(self, color, client, end):
        self.get_logger().info(f"pick measurement {color}: reading joint feedback and RGB-D")
        joints = self.read_joints(client, end)[:5]
        try:
            bgr, depth, k = geometry.rgbd()
        except ValueError as error:
            if str(error) not in ("no_fresh_rgbd_pair", "rgbd_acquisition_timeout"):
                raise
            self.check(client,end)
            self.get_logger().warning(f"pick measurement reacquiring fresh RGB-D: {error}")
            bgr, depth, k = geometry.rgbd()
        self.check(client,end)
        self.get_logger().info(f"pick measurement {color}: synchronized RGB-D received")
        boxes = block_boxes(bgr,color)
        if not boxes:
            raise BlockViewUnavailable("target_lost")
        candidates = []
        failures = []
        for box in boxes:
            try:
                center,distance = geometry.top_center(bgr,depth,k,box,COLORS[color],joints)
            except ValueError as error:
                failures.append(error)
                continue
            candidates.append((center,distance,box))
        if len(candidates)>1:
            raise ValueError("multiple_matching_blocks")
        if not candidates:
            error = failures[0]
            if str(error) in ("insufficient_block_depth","depth_shape_inconsistent_with_kit_block"):
                raise BlockViewUnavailable(str(error),boxes[0]) from error
            raise error
        center,distance,box = candidates[0]
        self.get_logger().info("localized block " + json.dumps({"color":color,"base_mm":np.rint(center*1000).tolist(),"image_boxes":len(boxes)}))
        return center, distance, joints, box

    def select_block(self, client, end):
        # Evaluate all colors in the same exposure and arm reference frame.
        joints = self.read_joints(client, end)[:5]
        frame, depth, intrinsics = geometry.rgbd()
        candidates = []
        skipped = {}
        for color in COLORS:
            self.check(client,end)
            try:
                box = detect(frame, color)
                if box is None:
                    continue
                center, _ = geometry.top_center(frame, depth, intrinsics, box, COLORS[color], joints)
            except ValueError as error:
                skipped[color] = str(error)
                continue
            x,y,_ = center
            if x <= .128:
                skipped[color] = "too_close_or_behind_arm"
                continue
            candidates.append({"color":color, "center_size":box,
                               "in_pick_window":bool(x <= PICK_APPROACH_X and abs(y) <= .026),
                               "planar_distance_mm":round(math.hypot(x,y)*1000),
                               "base_xyz_mm":np.rint(center*1000).astype(int).tolist(),
                               "next_action":"block.pick"})
        candidates.sort(key=lambda c:(not c["in_pick_window"], c["planar_distance_mm"], c["color"]))
        return {"status":"selected" if candidates else "no_selectable_block",
                "selected_color":candidates[0]["color"] if candidates else None,
                "next_action":"block.pick" if candidates and not HOLD.exists() else "inspect",
                "candidates":candidates,"skipped":skipped,"grip_pending":HOLD.exists()}

    def measure_for_pick(self, color, client, end, views, hint):
        # Called only with an open gripper, before approaching with the arm.
        while True:
            self.check(client, end)
            try:
                return self.measure(color, client, end)
            except BlockViewUnavailable as error:
                if len(views) >= 2 or end-CLOCK() < 5:
                    raise
                candidate = error.box or (hint if not views else None)
                if candidate:
                    current_yaw = self.read_joints(client, end)[0]
                    # Positive image x points right; smaller servo pulses pan right.
                    yaw = int(np.clip(current_yaw - (candidate[0]-320)*.44, 390, 610))
                else:
                    yaw = 410 if not views else (590 if views[-1]["pan_pulse"] <= 500 else 410)
                # Raise and retract the arm while keeping the jaw open. The
                # second view uses a different pitch even if the block is centered.
                pose = [yaw, 750, 15, 190 if not views else 218, 500]
                views.append({"reason": str(error), "pan_pulse": yaw, "wrist_pulse": pose[3]})
                self.get_logger().info("grasp view " + json.dumps(views[-1]))
                self.pose(pose, 200, .8, client, end)
                actual = self.read_joints(client, end)
                if max(abs(a-b) for a,b in zip(actual[:5], pose)) > 25:
                    raise ValueError("observation_pose_not_reached")

    def grip_patch(self, color):
        try:
            return geometry.held_block(camera_frame(), COLORS[color])
        except (OSError, ValueError):
            return None

    def align_jaws(self, color, target, above, down, client, end):
        position = target.copy()
        initial = target.copy()
        track = {}
        diagnostics = Path("/home/ubuntu/shared/impo-motion-state/last-alignment")
        diagnostics.mkdir(exist_ok=True)
        reobserved = False
        try:
            for attempt in range(4):
                self.pose(down,200,.85,client,end)
                actual = self.confirmed_pose(down,"grasp_pose_not_reached",client,end)
                try:
                    frame = camera_frame()
                    cv2.imwrite(str(diagnostics/f"{attempt}-down.jpg"),frame)
                    delta = geometry.jaw_offset(frame,COLORS[color],actual[:5],track)
                except ValueError as error:
                    if str(error)!="target_not_resolved_at_jaws" or reobserved or end-CLOCK()<7:
                        raise
                    # Look from directly above this same landing point. Use the
                    # observed size at the new height to predict scale at contact.
                    reobserved = True
                    peek = geometry.solve(position+[0.,0.,.020],actual[:5])
                    self.pose(peek,200,.65,client,end)
                    self.confirmed_pose(peek,"observation_pose_not_reached",client,end)
                    # At this height a clipped top corner can have two short
                    # edges and no complete side. Reproject the last measured
                    # side length for this view instead of dropping the scale.
                    prior = track.get("side")
                    peek_side = prior / (1+.020*prior/(422*.030)) if prior else None
                    frame = camera_frame()
                    cv2.imwrite(str(diagnostics/f"{attempt}-peek.jpg"),frame)
                    _,side = geometry.jaw_target(frame,COLORS[color],peek_side)
                    if "side" not in track:
                        # 30 mm kit block, wrist camera focal length about 422 px.
                        track["side"] = side/(1-min(.35, .020*side/(422*.030)))
                    self.pose(down,200,.65,client,end)
                    actual = self.confirmed_pose(down,"grasp_pose_not_reached",client,end)
                    delta = geometry.jaw_offset(camera_frame(),COLORS[color],actual[:5],track)
                self.get_logger().info("jaw offset mm " + str(np.rint(delta*1000).tolist()))
                if np.linalg.norm(delta) <= .006:
                    return position, above, down
                if attempt == 3:
                    raise ValueError("block_not_centered_between_jaws")
                position[:2] += delta * min(1., .029/np.linalg.norm(delta))
                if np.linalg.norm(position[:2]-initial[:2]) > .055:
                    raise ValueError("jaw_correction_outside_workspace")
                self.get_logger().info("corrected target base mm " + str(np.rint(position*1000).tolist()))
                # Retract vertically before translating above the surface.
                revised_above = geometry.solve(position+[0.,0.,.045],above)
                revised_down = geometry.solve(position,revised_above)
                self.pose(above,200,.7,client,end)
                self.pose(revised_above,200,.8,client,end)
                above, down = revised_above, revised_down
        except ValueError:
            if not self.cancel.is_set() and CLOCK()+1.3 < end:
                self.pose(above,200,.8,client,end)
            raise

    def depth_pick(self, color, client, end, views, hint, *, stationary=False):
        # Re-measure after each stopped chassis step. Only operate on a kit cube.
        advance = 0.
        for _ in range(18):
            center, distance, joints, box = self.measure_for_pick(color, client, end, views, hint)
            hint = box
            x,y,z = center
            lateral_tolerance = .045 if x > .23 else .026
            if stationary:
                break
            if (abs(y) > lateral_tolerance or x > PICK_APPROACH_X) and end-CLOCK() < PICK_GRASP_RESERVE_SECONDS:
                raise ValueError("insufficient_time_for_grasp")
            if abs(y) > lateral_tolerance:
                shift = min(.035, max(.030, abs(y)-.008))
                self.get_logger().info(f"pick approach lateral_mm={shift*1000:.0f} remaining_s={end-CLOCK():.1f}")
                self.pulse(0.,0.,shift/.055,client,end,lateral=math.copysign(.055,y))
            elif x > PICK_APPROACH_X:
                speed, seconds = pick_forward_step(x, advance)
                self.get_logger().info(f"pick approach forward_mm={speed*seconds*1000:.0f} target_x_mm={x*1000:.0f} remaining_s={end-CLOCK():.1f}")
                self.pulse(speed,0.,seconds,client,end)
                advance += speed*seconds
            else:
                break
        else:
            raise ValueError("alignment_limit")
        if not .128 < x <= .181 or abs(y) > .027:
            raise ValueError("block_outside_reachable_window")
        second, distance, joints, box = self.measure_for_pick(color, client, end, views, hint)
        if np.linalg.norm(center-second) > .008:
            raise ValueError("unstable_block_depth")
        target = (center+second)/2
        self.get_logger().info("grasp target base mm " + str(np.rint(target*1000).tolist()))
        hover = target + [0.,0.,.045]
        above = geometry.solve(hover,joints)
        down = geometry.solve(target,above)
        if CLOCK()+PICK_GRASP_RESERVE_SECONDS > end:
            raise ValueError("insufficient_time_for_grasp")
        self.get_logger().info(f"pick grasp starting remaining_s={end-CLOCK():.1f}")
        self.pose(above,200,1.1,client,end)
        actual = self.read_joints(client,end)
        if max(abs(a-b) for a,b in zip(actual[:5],above)) > 25:
            raise ValueError("hover_pose_not_reached")
        position, above, down = self.align_jaws(color,target,above,down,client,end)
        if CLOCK()+4.1 >= end:
            self.pose(above,200,.8,client,end)
            raise ValueError("insufficient_time_to_lift")
        HOLD.touch(exist_ok=False)
        self.pose(down,500,.5,client,end)
        closed_joints = self.read_joints(client,end)
        closed = closed_joints[-1]
        before_lift = self.grip_patch(color)
        self.pose(above,500,.85,client,end)
        self.pose([500,750,15,210,500],500,1.2,client,end)
        carry_joints = self.read_joints(client,end)
        lifted = carry_joints[-1]
        verified = geometry.lift_confirmed(before_lift,self.grip_patch(color),closed_joints,carry_joints)
        outcome = {"status":"grip_resistance_after_lift" if max(closed,lifted)<475 else "grip_unconfirmed",
                   "lift_verified":False, "jaw_pulse_after_close_and_lift":[closed,lifted],
                   "target_base_mm":np.rint(target*1000).astype(int).tolist(),
                   "aligned_jaw_base_mm":np.rint(position*1000).astype(int).tolist(),
                   "depth_mm":round(distance*1000),"color":color,"center_size":box}
        if verified:
            outcome.update(status="block_lift_verified", lift_verified=True)
            self.get_logger().info(json.dumps(outcome))
            return outcome
        # A block still measured on the support surface after the arm returns
        # to its raised pose is positive evidence of a miss.
        try:
            after, after_range, _, _ = self.measure(color,client,end)
        except (ValueError, OSError, websocket.WebSocketException):
            pass
        else:
            outcome["after_lift_base_mm"] = np.rint(after*1000).astype(int).tolist()
            outcome["after_lift_depth_mm"] = round(after_range*1000)
            if (after_range>.15 and abs(after[2]-target[2])<.015 and
                    np.linalg.norm(after[:2]-target[:2])<.06 and abs(lifted-500)<12):
                outcome["status"] = "block_remains_on_surface"
                HOLD.unlink()
        self.get_logger().info(json.dumps(outcome))
        return outcome

    def dance(self, client, end):
        if not self.drive.get_subscription_count() or not self.servos.get_subscription_count():
            raise ValueError("dance_controller_offline")
        started = CLOCK()
        if end - started < 19:
            raise ValueError("insufficient_time_for_dance")
        # Leave gripper servo 10 under its existing hold command.
        axes = (1, 2, 3, 4, 5)
        rest = self.read_joints(client, end, axes)
        # Forward kinematics puts the tip 0.431 m and 0.342 m above the
        # base at these shoulder, elbow and wrist-pitch positions.
        overhead = (550, 430, 450)
        dip = (650, 280, 300)
        raised = [rest[0], *overhead, rest[4]]
        self.send_joints(axes, raised, 1.65, client, end)
        self.wait(1.85, client, end)
        self.confirmed_pose(raised, "dance_raise_unconfirmed", client, end, axes)
        wheel_beats = 0
        wheels_available = True
        # Four phrases: open, sweep in unison, counter-rotate, and settle.
        # Each tuple holds yaw and wrist offsets in servo pulses.
        phrases = (
            ((55, -65), (-55, 65), (75, -85), (-75, 85)),
            ((85, 95), (0, 115), (-85, -95), (0, -115)),
            ((95, -120), (45, 75), (-95, 120), (-45, -75)),
            ((85, 100), (-85, -100), (60, -80), (0, 0)),
        )
        moves = [offsets for phrase in phrases for offsets in phrase]
        for index, offsets in enumerate(moves):
            self.check(client, end)
            beat_start = CLOCK()
            direction = (1, -1, -1, 1)[index % 4]
            yaw = max(0, min(1000, rest[0] + offsets[0]))
            wrist = max(0, min(1000, rest[4] + offsets[1]))
            bounce = dip if index % 2 == 0 else overhead
            beat = [yaw, *bounce, wrist]
            self.send_joints(axes, beat, .72, client, end)
            if wheels_available:
                wheels_available = self.pulse(0., direction * .23, .38, client, end, optional=True)
                wheel_beats += int(wheels_available)
            self.wait(max(0., beat_start + .85 - CLOCK()), client, end)
            self.confirmed_pose(beat, "dance_beat_unconfirmed", client, end, axes)
        reset = self.reset_arm(client, end, preserve_grip=True)
        return {"status": "dance_completed" if wheels_available else "dance_completed_with_wheels_limited",
                "beats": len(moves), "duration_s": round(CLOCK()-started, 2),
                "completed_wheel_beats": wheel_beats, "arm_pose_verified": True,
                "return_pose":"factory_init", "gripper_preserved":reset["gripper_preserved"]}

    def execute(self, cmd, params, client, end):
        if cmd=="tabletop.map":
            return tabletop_map.load_map()
        if cmd=="transport.plan":
            return tabletop_map.transport_plan(tabletop_map.load_map(),params["source"],params["destination"],params["color"])
        if cmd=="motion.status":
            return self.motion_status()
        if cmd=="motion.stop":
            self.halt()
            return {"status":"base_stop_sent_and_further_arm_steps_cancelled"}
        if not self.busy.acquire(blocking=False):
            raise ValueError("motion_busy")
        try:
            self.cancel.clear()
            self.check(client,end)
            if cmd=="arm.reset":
                if params:
                    raise ValueError("invalid_arm_reset_arguments")
                return self.reset_arm(client,end)
            if cmd=="motion.dance":
                if params:
                    raise ValueError("invalid_dance_arguments")
                return self.dance(client,end)
            if cmd=="motion.move":
                return self.move(params,client,end)
            if cmd=="block.select":
                return self.select_block(client,end)
            if cmd=="motion.observe":
                direction=params["direction"]
                if direction=="forward":
                    self.pulse(0.075,0.0,0.80,client,end)
                elif direction in ("left","right"):
                    self.pulse(0.0,0.45 if direction=="left" else -0.45,0.75,client,end)
                else:
                    raise ValueError("invalid_direction")
                return {"status":"motion_pulse_finished","direction":direction}
            if cmd=="arm.place":
                if not HOLD.exists():
                    raise ValueError("no_pending_grip")
                self.arm("navigation_place_ai",client,end)
                HOLD.unlink()
                return {"status":"place_sequence_finished","placement_verified":False}
            color=params["color"]
            if color not in COLORS:
                raise ValueError("unsupported_color")
            if cmd=="block.find":
                box=locate(color)
                if box is None and not HOLD.exists():
                    # Failed picks return to a nearby hover. Restore the
                    # observation pose before deciding the target is absent.
                    self.arm("navigation_pick_init_ai",client,end)
                    self.wait(.30,client,end)
                    box=locate(color)
                turns=0
                while box is None and turns<8:
                    self.pulse(0.0,0.45,0.78,client,end)
                    turns+=1
                    box=locate(color)
                return {"status":"found_candidate" if box else "not_found_in_survey","color":color,"center_size":box,"turn_steps":turns}
            stationary = params.get("stationary") is True
            if cmd!="block.pick":
                raise ValueError("unknown_command")
            if HOLD.exists():
                raise ValueError("grip_already_pending")
            try:
                hint = locate(color)
            except ValueError as error:
                if str(error)!="multiple_matching_blocks":
                    raise
                # RGB alone can include wrist reflections. Resolve candidates
                # against the support plane before moving toward any of them.
                hint = None
            self.arm("navigation_pick_init_ai",client,end)
            self.wait(0.30,client,end)
            views = []
            try:
                outcome = self.depth_pick(color, client, end, views, hint, stationary=stationary)
            except geometry.JawTargetUnavailable as error:
                outcome = {"status":"alignment_stopped_before_close","reason":str(error),
                           "grip_attempted":False,"color":color}
            except BlockViewUnavailable as error:
                outcome = {"status":"not_localized_before_grasp", "reason":str(error),
                           "grip_attempted":False, "color":color}
            except Exception as error:
                if not HOLD.exists():
                    raise
                # A command/feedback failure after closing must never restart a pick.
                outcome = {"status":"grip_unconfirmed", "reason":str(error)[:140],
                           "grip_attempted":True, "lift_verified":False, "color":color}
            else:
                outcome["grip_attempted"] = True
            outcome["recovery_views"] = views
            return outcome
        finally:
            self.busy.release()


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        robot=self.server.robot
        _,uid,_=struct.unpack("3i",self.request.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
        if uid not in (0,self.server.client_uid):
            return
        try:
            self.request.settimeout(2)
            req=json.loads(self.rfile.readline(2048))
            started = CLOCK()
            maximum = PICK_MAX_SECONDS if req["command"]=="block.pick" else 45
            end=min(float(req["deadline"]),started+maximum)
            if not math.isfinite(end) or end<=CLOCK():
                raise ValueError("expired")
            robot.get_logger().info(f"command {req['command']} starting budget_s={end-started:.1f}")
            result={"ok":True,"payload":robot.execute(req["command"],req["params"],self.request,end)}
            if req["command"]=="block.pick":
                result["payload"]["elapsed_s"] = round(CLOCK()-started,2)
        except Exception as err:
            result={"ok":False,"error":str(err)[:160]}
            if isinstance(err, MotionGuardBlocked):
                result["guard_stop"] = err.evidence
            if str(err) in ("obstacle_or_scan_unavailable", "scan_stale"):
                # A fresh reading after stopping helps distinguish direction
                # and scan health. It is not a measurement of the stop instant.
                try:
                    result["motion_status_after_stop"] = robot.execute("motion.status", {}, self.request, end)
                except Exception as status_error:
                    result["motion_status_error"] = str(status_error)[:160]
        try:
            robot.get_logger().info("command result " + json.dumps({k:v for k,v in result.items() if k!="payload"}))
        except Exception:
            pass
        self.wfile.write(json.dumps(result).encode()+b"\n")


class Server(socketserver.ThreadingMixIn,socketserver.UnixStreamServer):
    daemon_threads=True


if __name__=="__main__":
    rclpy.init()
    robot=Robot()
    with Server(SOCKET, Handler) as server:
        server.robot=robot
        server.client_uid=int(os.environ["IMPO_CLIENT_UID"])
        threading.Thread(target=server.serve_forever,daemon=True).start()
        try:
            rclpy.spin(robot)
        finally:
            robot.halt()
