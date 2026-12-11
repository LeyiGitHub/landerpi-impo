"""RGB-D geometry for the LanderPi wrist camera and the 30 mm kit blocks."""
import base64
from contextlib import closing
from collections import deque
import json
import socket
import time
import threading

import cv2
import numpy as np
import websocket
from kinematics import transform
from kinematics.forward_kinematics import ForwardKinematics
from kinematics.inverse_kinematics import get_ik
from scipy.spatial.transform import Rotation

CAM = "/ascamera/camera_publisher/"
RGB, DEPTH, INFO = (CAM + suffix for suffix in ("rgb0/image", "depth0/image_raw", "depth0/camera_info"))
FK = ForwardKinematics(debug=False)
RGBD_PROVIDER = None


class NativeRGBD:
    """Receive camera frames locally; avoid JSON image serialization queues."""
    def __init__(self, node):
        from sensor_msgs.msg import Image, CameraInfo
        from rclpy.qos import qos_profile_sensor_data
        self.condition = threading.Condition()
        self.frames = {RGB:deque(maxlen=8), DEPTH:deque(maxlen=8)}
        self.info = None
        self.subscriptions = [node.create_subscription(kind,topic,
            lambda msg,t=topic:self.receive(t,msg),qos_profile_sensor_data)
            for topic,kind in ((RGB,Image),(DEPTH,Image),(INFO,CameraInfo))]

    def receive(self, topic, msg):
        with self.condition:
            if topic==INFO:self.info=msg
            else:self.frames[topic].append(msg)
            self.condition.notify_all()

    def capture(self):
        requested=time.time();end=time.monotonic()+3
        def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        with self.condition:
            while True:
                pairs=[(r,d) for r in self.frames[RGB] for d in self.frames[DEPTH]
                    if abs(stamp(r)-stamp(d))<.025
                    and max(requested-.05,time.time()-.5)<min(stamp(r),stamp(d))
                    and max(stamp(r),stamp(d))<=time.time()+.1]
                if pairs and self.info is not None:
                    r,d=max(pairs,key=lambda pair:stamp(pair[1]));info=self.info;break
                remaining=end-time.monotonic()
                if remaining<=0:raise ValueError("no_fresh_rgbd_pair")
                self.condition.wait(min(.1,remaining))
        if any((m.width,m.height)!=(640,400) for m in (r,d,info)):
            raise ValueError("unexpected_rgbd_dimensions")
        if r.encoding not in ("bgr8","rgb8") or d.encoding not in ("mono16","16UC1"):
            raise ValueError("unexpected_rgbd_encoding")
        bgr=np.frombuffer(r.data,np.uint8).reshape(400,r.step)[:,:1920].reshape(400,640,3)
        if r.encoding=="rgb8":bgr=bgr[:,:,::-1]
        depth=np.frombuffer(d.data,">u2" if d.is_bigendian else "<u2").reshape(400,d.step//2)[:,:640]
        return bgr,depth,list(info.k)


def timestamp(message):
    stamp = message["header"]["stamp"]
    return stamp["sec"] + stamp["nanosec"] * 1e-9


def rgbd():
    if RGBD_PROVIDER is not None:
        return RGBD_PROVIDER()
    requested = time.time()
    frames = {}
    history = {RGB: deque(maxlen=8), DEPTH: deque(maxlen=8)}
    end = time.monotonic() + 3
    with closing(websocket.create_connection("ws://127.0.0.1:9090", timeout=2)) as ws:
        for topic in (INFO, RGB, DEPTH):
            kind = "sensor_msgs/msg/CameraInfo" if topic==INFO else "sensor_msgs/msg/Image"
            ws.send(json.dumps(dict(op="subscribe", topic=topic, type=kind, throttle_rate=100, queue_length=2)))
        while time.monotonic() < end:
            try:
                event = json.loads(ws.recv())
            except (websocket.WebSocketTimeoutException, socket.timeout) as error:
                raise ValueError("rgbd_acquisition_timeout") from error
            if event.get("op")=="status" and event.get("level")=="error":
                raise ValueError("rgbd_subscription_failed")
            if event.get("topic") not in (RGB, DEPTH, INFO):
                continue
            topic = event["topic"]
            frames[topic] = event["msg"]
            if topic in history:
                history[topic].append(event["msg"])
            if len(frames) == 3:
                pairs = [(r,d) for r in history[RGB] for d in history[DEPTH]
                         if abs(timestamp(r)-timestamp(d)) < .025
                         and max(requested-.20,time.time()-.8) < min(timestamp(r),timestamp(d))
                         and max(timestamp(r),timestamp(d)) <= time.time()+.1]
                if pairs:
                    r,d = max(pairs,key=lambda pair:timestamp(pair[1]))
                    break
        else:
            raise ValueError("no_fresh_rgbd_pair")
    if any((m["width"], m["height"]) != (640, 400) for m in (r, d, frames[INFO])):
        raise ValueError("unexpected_rgbd_dimensions")
    if r["encoding"] not in ("rgb8", "bgr8") or d["encoding"] not in ("16UC1", "mono16"):
        raise ValueError("unexpected_rgbd_encoding")
    rgb = np.frombuffer(base64.b64decode(r["data"]), np.uint8).reshape(400, r["step"])[:, :1920].reshape(400, 640, 3)
    bgr = rgb[:, :, ::-1] if r["encoding"] == "rgb8" else rgb
    depth = np.frombuffer(base64.b64decode(d["data"]), ">u2" if d["is_bigendian"] else "<u2").reshape(400, d["step"] // 2)[:, :640]
    return bgr, depth, frames[INFO]["k"]


def top_center(bgr, depth, k, box, ranges, joints):
    x, y, w, h = box
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros((400, 640), np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, (lo, 90, 35), (hi, 255, 255))
    mask = cv2.erode(mask, np.ones((5, 5), np.uint8))
    v, u = np.nonzero(mask)
    inside = (abs(u-x)<w/2) & (abs(v-y)<h/2)
    u, v = u[inside], v[inside]
    z = depth[v, u] * 0.001
    valid = (z > 0.12) & (z < 0.65)
    if valid.sum() < max(80, w*h*0.21):
        raise ValueError("insufficient_block_depth")
    z, u, v = z[valid], u[valid], v[valid]
    # Vendor wrist-camera extrinsic transform in track_and_grab.py.
    hand = np.column_stack((z-.101, -(u-k[2])*z/k[0], .037-(v-k[5])*z/k[4]))
    p, q = FK.get_fk(transform.pulse2angle(joints))
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    cloud = rotation.apply(hand) + p
    top = np.percentile(cloud[:, 2], 85)
    face = cloud[np.abs(cloud[:, 2]-top) < .004]
    if len(face) < 70 or not .016 < top < .08:
        raise ValueError("block_top_outside_calibrated_floor")
    extents = np.percentile(face, 95, axis=0) - np.percentile(face, 5, axis=0)
    if not all(.012 < extent < .054 for extent in extents[:2]):
        raise ValueError("depth_shape_inconsistent_with_kit_block")
    center = np.median(face, axis=0)
    center[2] = max(.015, top-.015)
    return center, float(np.median(z))


def solve(position, previous):
    x, y, z = position
    if not (.12 <= x <= .21 and abs(y) < .055 and .014 <= z <= .15):
        raise ValueError("target_outside_grasp_workspace")
    options = []
    for angles, _ in get_ik(list(map(float, position)), 80, [55, 85], 1):
        for pulses in transform.angle2pulse(angles, True):
            if all(0 <= pulse <= 1000 for pulse in pulses):
                solution = FK.get_fk(transform.pulse2angle(pulses))
                if solution and np.linalg.norm(np.asarray(solution[0])-position) < .003:
                    options.append(list(map(int, pulses)))
    if not options:
        raise ValueError("no_reachable_grasp_pose")
    return min(options, key=lambda p: sum(abs(a-b) for a,b in zip(p, previous)))


class JawTargetUnavailable(ValueError):
    pass


def clipped_square(contour, bottom, previous_side):
    """Recover the center from two visible edges of the kit cube's top face."""
    hull = cv2.convexHull(contour)
    estimates = []
    x,y,w,h = cv2.boundingRect(contour)
    for epsilon in (.028,.045):
        polygon = cv2.approxPolyDP(hull, epsilon*cv2.arcLength(hull,True),True)
        points = polygon.reshape(-1,2).astype(float)
        for i,corner in enumerate(points):
            if corner[1] > bottom-12:
                continue
            # Rounded corners can insert a short chamfer between real face edges.
            for left in (1,2):
                for right in (1,2):
                    if left+right>=len(points):
                        continue
                    ends = points[[(i-left)%len(points),(i+right)%len(points)]]
                    edges = ends-corner
                    lengths = np.linalg.norm(edges,axis=1)
                    if min(lengths)<12:
                        continue
                    unit = edges/lengths[:,None]
                    if abs(np.dot(*unit))>.26:
                        continue
                    intact = lengths[ends[:,1]<bottom-4]
                    sides = [float(np.mean(intact))] if len(intact) else []
                    if previous_side:
                        sides.append(previous_side)
                    for side in sides:
                        if not 68<side<280 or min(lengths)<.18*side or max(lengths)>1.22*side:
                            continue
                        if previous_side and not .75*previous_side<side<1.32*previous_side:
                            continue
                        center = corner + .5*side*unit.sum(axis=0)
                        square = np.array([corner,corner+unit[0]*side,2*center-corner,corner+unit[1]*side])
                        left_x = int(min(x,np.floor(square[:,0].min())))
                        right_x = int(max(x+w,np.ceil(square[:,0].max())+1))
                        top = int(min(y,np.floor(square[:,1].min())))
                        expected = np.zeros((bottom+1-top,right_x-left_x),np.uint8)
                        actual = np.zeros_like(expected)
                        origin = np.array([left_x,top])
                        cv2.fillConvexPoly(expected,np.rint(square-origin).astype(np.int32),1)
                        cv2.drawContours(actual,[contour-origin.astype(np.int32)],-1,1,-1)
                        visible = int(expected.sum())
                        score = np.count_nonzero(actual & expected)/max(1,np.count_nonzero(actual | expected))
                        if visible>=.23*side**2 and score>=.80:
                            estimates.append((score,center,side))
    if not estimates:
        return None
    score,center,side = max(estimates,key=lambda item:item[0])
    if any(s>score-.025 and np.linalg.norm(c-center)>.18*side for s,c,_ in estimates):
        return None
    return center,side


def jaw_target(frame, ranges, previous_side=None):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = np.zeros(frame.shape[:2], np.uint8)
    for low, high in ranges:
        mask |= cv2.inRange(hsv, (low, 90, 35), (high, 255, 255))
    candidates = []
    bottom = frame.shape[0]-1
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x,y,w,h = cv2.boundingRect(contour)
        if not (60<x<495 and y>55 and 45<w<285):
            continue
        if y+h >= bottom:
            fit = clipped_square(contour,bottom,previous_side)
            if fit is not None:
                center,side = fit
                candidates.append((center,side))
                continue
        else:
            center, sides, _ = cv2.minAreaRect(contour)
            short, long = sorted(sides)
            if (68 < short <= long < 280 and short > .76*long and
                    cv2.contourArea(contour) > .78*short*long):
                candidates.append((np.array(center),float(np.mean(sides))))
                continue
        # Preserve the established fit for broad, axis-aligned color patches.
        if w>80 and .30*w<h<1.55*w and cv2.contourArea(contour)>.55*w*h:
            clipped = y+h>=bottom
            if clipped and previous_side and not .76*previous_side<w<1.32*previous_side:
                continue
            center = np.array([x+w*.5,y+(w if clipped else h)*.5])
            side = w if clipped else float(np.mean(cv2.minAreaRect(contour)[1]))
            candidates.append((center,side))
    if not candidates:
        raise JawTargetUnavailable("target_not_resolved_at_jaws")
    if len(candidates)>1:
        raise JawTargetUnavailable("multiple_matching_blocks_at_jaws")
    return candidates[0]


def jaw_offset(frame, ranges, joints, track=None):
    """Planar correction using the observed target, its scale and both fingertips."""
    prior_side = track.get("side") if track is not None else None
    (u,v),w = jaw_target(frame,ranges,prior_side)
    if track is not None:
        track["side"] = w
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    dark = cv2.inRange(hsv, (0, 0, 0), (179, 255, 70))
    tips = []
    for lo, hi in ((130,275),(455,635)):
        rows, cols = np.nonzero(dark[305:,lo:hi])
        if len(rows)<80:
            raise ValueError("open_fingertips_not_visible")
        top = np.percentile(rows, 3)
        near = cols[rows<=top+4]
        tips.append((float(np.median(near))+lo, top+305))
    center_u = (tips[0][0]+tips[1][0])*.5
    center_v = max(t[1] for t in tips) + .29*w
    _, quat = FK.get_fk(transform.pulse2angle(joints))
    rotation = Rotation.from_quat([quat.x,quat.y,quat.z,quat.w]).as_matrix()
    # Rotate the optical right/down axes into the horizontal work surface.
    basis = np.array([-rotation[:2,1], -rotation[:2,2]])
    if abs(np.linalg.det(basis)) < .70:
        raise ValueError("wrist_angle_outside_visual_calibration")
    return np.linalg.solve(basis, np.array([u-center_u, v-center_v])*(.030/w))


def held_block(frame, ranges):
    """Return the color patch visible directly between the closed fingers."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = np.zeros(frame.shape[:2], np.uint8)
    for low, high in ranges:
        mask |= cv2.inRange(hsv, (low, 80, 25), (high, 255, 255))
    patches = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x,y,w,h = cv2.boundingRect(contour)
        if (120 <= w <= 270 and 265 <= y <= 365 and y+h >= 394 and
                abs(x+w/2-375)<45 and cv2.contourArea(contour) > .48*w*h):
            patches.append(np.array([x+w/2,y,w]))
    return patches[0] if len(patches)==1 else None


def lift_confirmed(before, after, down, raised):
    if before is None or after is None:
        return False
    start = FK.get_fk(transform.pulse2angle(down[:5]))
    end = FK.get_fk(transform.pulse2angle(raised[:5]))
    return bool(start and end and end[0][2]-start[0][2]>.035 and max(down[-1],raised[-1])<475
                and abs(down[-1]-raised[-1])<15 and abs(before[0]-after[0])<=20
                and abs(before[1]-after[1])<=40 and .80<=after[2]/before[2]<=1.20)
