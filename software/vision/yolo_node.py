#!/usr/bin/env python3
"""YOLO on the camera, into ROS.

The camera stays on the host (libcamera is native there):
  rpicam-vid -t 0 -n --width 640 --height 480 --framerate 15 --codec yuv420 --listen -o tcp://127.0.0.1:9000
This node reads those raw I420 frames, keeps only the newest, and publishes
  ~/detections   vision_msgs/Detection2DArray
  ~/mask         sensor_msgs/Image mono8, class id + 1 per pixel, 0 = nothing (segmentation models),
                 at mask_scale of the frame (0.25: 160x120 from 640x480)
  ~/detections_3d  vision_msgs/Detection3DArray, the boxes the nose ToF (tof_front) has a distance
                 for: centre in frame nose_tof (x forward, y left, z up); the distance also goes
                 on the stream's labels
  ~/debug/compressed  annotated JPEG at debug_rate, for Foxglove
  ~/overlay      std_msgs/String, JSON for the operator page to draw over the video: frame size and
                 per object id, class, score, box, ToF distance, and the mask as a small PNG (alpha)
                 over the box; with the AI camera also its networks, the one running and whether it's loading
  ~/set_network  std_msgs/String in: switch the AI camera to another of its networks (camera_control)
With stream set (e.g. rtsp://127.0.0.1:8554/yolo) every frame also goes out as H.264 to MediaMTX,
which serves it as RTSP (VLC) and WebRTC (a browser, port 8889): the camera's own frames, drawn
over by the page, or with stream_overlay the annotated ones (the Pi then converts and draws every
frame, which costs about a third of the frame rate at 1920x960).
With the AI camera running a network on the sensor (software/host/imx500_camera.py), its detections
arrive on UDP (sensor, 127.0.0.1:9001) and stand in for the model while they keep coming, with the
object masks (soft, scaled up here) when the sensor runs a segmentation network, else the mask is
the boxes filled in.
Without them the ONNX model runs on the CPU.
Parameters: model (an Ultralytics ONNX export, see yolo_onnx.py), rate, source, sensor, stream, stream_kbps,
stream_overlay.
No PyTorch here: ONNX Runtime and NumPy only.
"""
import base64
import json
import math
import socket
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, Detection3D, Detection3DArray, ObjectHypothesisWithPose

from fusion import box_distance, box_point
from track import Tracker
from yolo_onnx import Yolo, draw


class Camera(threading.Thread):
    """Raw I420 frames over TCP; the newest one wins."""

    def __init__(self, host, port, width, height):
        super().__init__(daemon=True)
        self.addr, self.w, self.h = (host, port), width, height
        self.size = width * height * 3 // 2
        self.lock = threading.Lock()
        self.frame, self.stamp, self.count = None, 0.0, 0

    def run(self):
        while True:
            try:
                s = socket.create_connection(self.addr, timeout=5)
            except OSError:
                time.sleep(1)
                continue
            buf = bytearray()
            while True:
                try:
                    chunk = s.recv(1 << 20)
                except OSError:  # 5 s without a frame: the camera service restarted, connect again
                    break
                if not chunk:
                    break
                buf += chunk
                while len(buf) >= self.size:
                    raw = bytes(buf[:self.size])
                    del buf[:self.size]
                    with self.lock:
                        self.frame, self.stamp = raw, time.monotonic()
                        self.count += 1
            s.close()

    def latest(self):
        """The newest I420 frame (bytes) and when it came, once; (None, 0) when there's no new one."""
        with self.lock:
            raw, stamp = self.frame, self.stamp
            self.frame = None
        return (raw, stamp) if raw is not None else (None, 0.0)

    def bgr(self, raw):
        return cv2.cvtColor(np.frombuffer(raw, np.uint8).reshape(self.h * 3 // 2, self.w), cv2.COLOR_YUV2BGR_I420)


class SensorDetections(threading.Thread):
    """Detections the camera's own network sends per frame; the newest wins."""

    def __init__(self, host, port):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.lock = threading.Lock()
        self.msg, self.stamp = None, 0.0

    def run(self):
        while True:
            try:
                msg = json.loads(self.sock.recv(65536))
            except (ValueError, OSError):  # one bad datagram mustn't end the camera's detections
                continue
            with self.lock:
                self.msg, self.stamp = msg, time.monotonic()

    def latest(self, max_age=0.5):
        """The newest message (dets, maybe mask), or None when the camera hasn't sent any lately."""
        with self.lock:
            return self.msg if time.monotonic() - self.stamp < max_age else None


class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo')
        model = self.declare_parameter('model', 'yolo26n-seg-320.onnx').value
        sensor = self.declare_parameter('sensor', '127.0.0.1:9001').value
        chost, cport = self.declare_parameter('camera_control', '127.0.0.1:9002').value.split(':')
        self.camera_control, self.control_sock = (chost, int(cport)), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        conf = self.declare_parameter('conf', 0.35).value
        rate = self.declare_parameter('rate', 15.0).value
        self.debug_rate = self.declare_parameter('debug_rate', 2.0).value
        host, port = self.declare_parameter('source', '127.0.0.1:9000').value.split(':')
        self.stream = self.declare_parameter('stream', '').value
        self.stream_kbps = self.declare_parameter('stream_kbps', 2500).value
        self.stream_overlay = self.declare_parameter('stream_overlay', False).value
        self.encoder = None
        self.rate = rate
        w = self.declare_parameter('width', 640).value
        h = self.declare_parameter('height', 480).value
        # Pi AI Camera (IMX500, 4.74 mm) across the sensor's full width; the frame is a centred band of
        # it, so the vertical angle follows from the frame's shape. The VL53L8CX sees 45 x 45 deg.
        self.cam_hfov = math.radians(self.declare_parameter('cam_hfov_deg', 66.0).value)
        self.tof_fov = math.radians(self.declare_parameter('tof_fov_deg', 45.0).value)
        self.depth, self.depth_t = None, 0.0
        self.mask_scale = self.declare_parameter('mask_scale', 0.25).value

        self.model = Yolo(model, conf=conf)
        self.seg = self.model.task == 'segment'
        self.names = dict(self.model.names)  # sensor labels the model doesn't know get new ids
        self.ids = {n: i for i, n in self.names.items()}
        self.sensor = None
        if sensor:
            shost, sport = sensor.split(':')
            self.sensor = SensorDetections(shost, int(sport))
            self.sensor.start()
        self.on_sensor, self.result, self.steady = False, None, None
        self.tracker = Tracker()  # steady boxes, no one-frame flukes, short dropouts bridged
        self.cam = Camera(host, int(port), w, h)
        self.cam.start()
        self.det_pub = self.create_publisher(Detection2DArray, '~/detections', 10)
        self.mask_pub = self.create_publisher(Image, '~/mask', 10)
        self.dbg_pub = self.create_publisher(CompressedImage, '~/debug/compressed', 2)
        self.det3_pub = self.create_publisher(Detection3DArray, '~/detections_3d', 10)
        self.overlay_pub = self.create_publisher(String, '~/overlay', 2)
        self.create_subscription(String, '~/set_network', self.on_set_network, 2)
        self.create_subscription(Image, '/nose/tof/depth', self.on_depth, qos_profile_sensor_data)
        self.stats = {'n': 0, 'infer': 0.0, 'lat': 0.0, 't0': time.monotonic(), 'cam0': 0}
        self.last_dbg = 0.0
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'{model} ({self.model.task}) at {self.model.size} px, up to {rate} Hz')

    def on_set_network(self, msg):
        self.get_logger().info(f'asking the camera for network {msg.data}')
        self.control_sock.sendto(json.dumps({'net': msg.data}).encode(), self.camera_control)

    def fov(self, w, h):
        """(horizontal, vertical) view of a w x h frame, square pixels."""
        return self.cam_hfov, 2 * math.atan(math.tan(self.cam_hfov / 2) * h / w)

    def on_depth(self, msg):
        if msg.encoding == '32FC1' and msg.height == msg.width:
            self.depth = np.frombuffer(bytes(msg.data), np.float32).reshape(msg.height, msg.width)
            self.depth_t = time.monotonic()

    def distances(self, w, h, boxes):
        if self.depth is None or time.monotonic() - self.depth_t > 0.3:
            return [None] * len(boxes)
        return [box_distance(b, w, h, self.depth, *self.fov(w, h), self.tof_fov) for b in boxes.tolist()]

    def tick(self):
        raw, stamp = self.cam.latest()
        if raw is None:
            return
        w, h = self.cam.w, self.cam.h
        img = None  # BGR, only made when something needs it: the CPU model, drawing on the Pi
        t = time.monotonic()
        dets = self.sensor.latest() if self.sensor else None
        key = None if dets is None else (dets.get('net'), dets.get('result'))
        repeat = key is not None and key == self.result and self.on_sensor  # no new result since: not another sighting
        self.result = key
        if repeat:
            pass
        elif dets is not None:
            boxes, scores, classes, masks = self.from_sensor(dets, (h, w))
        else:
            img = self.cam.bgr(raw)
            boxes, scores, classes, masks = self.model(img)
        if (dets is not None) != self.on_sensor:
            self.on_sensor = dets is not None
            self.tracker = Tracker()
            self.get_logger().info("detections from the camera's network" if self.on_sensor else
                                   f'detections from {self.model.task} model on the CPU')
        if not repeat:
            self.steady = self.tracker.update(boxes, scores, classes, masks)
        boxes, scores, classes, masks, ids = self.steady
        done = time.monotonic()
        header = self.get_clock().now().to_msg()
        header = type(Detection2DArray().header)(stamp=header, frame_id='camera')

        arr = Detection2DArray(header=header)
        for (x1, y1, x2, y2), c, conf, tid in zip(boxes.tolist(), classes.tolist(), scores.tolist(), ids):
            d = Detection2D(header=header, id=str(tid))
            d.bbox.center.position.x, d.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
            d.bbox.size_x, d.bbox.size_y = x2 - x1, y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = self.names[int(c)], float(conf)
            d.results.append(hyp)
            arr.detections.append(d)
        self.det_pub.publish(arr)

        dists = self.distances(w, h, boxes)
        arr3 = Detection3DArray(header=type(header)(stamp=header.stamp, frame_id='nose_tof'))
        for d2, box, dist in zip(arr.detections, boxes.tolist(), dists):
            if dist is None:
                continue
            d3 = Detection3D(header=arr3.header, results=d2.results)
            p = d3.bbox.center.position
            p.x, p.y, p.z = box_point(box, w, h, *self.fov(w, h), dist)
            arr3.detections.append(d3)
        if arr3.detections:
            self.det3_pub.publish(arr3)

        if masks is not None or self.on_sensor:
            mask = np.zeros((h, w), np.uint8)
            if masks is not None:
                for m, c in zip(masks, classes.tolist()):
                    mask[m] = int(c) + 1
            else:  # boxes filled in: their bottom edge is where the object meets the ground
                for (x1, y1, x2, y2), c in zip(boxes.astype(int).tolist(), classes.tolist()):
                    mask[max(y1, 0):y2, max(x1, 0):x2] = int(c) + 1
            if self.mask_scale != 1.0:
                mask = cv2.resize(mask, None, fx=self.mask_scale, fy=self.mask_scale, interpolation=cv2.INTER_NEAREST)
            self.mask_pub.publish(Image(header=header, height=mask.shape[0], width=mask.shape[1],
                                        encoding='mono8', step=mask.shape[1], data=mask.tobytes()))

        ov = self.overlay(w, h, boxes, scores, classes, masks, ids, dists)
        if dets is not None:
            ov.update({k: dets[k] for k in ('net', 'nets', 'loading') if k in dets})
        self.overlay_pub.publish(String(data=json.dumps(ov)))

        annotated = None
        if self.stream and self.stream_overlay:
            img = self.cam.bgr(raw) if img is None else img
            annotated = draw(img, boxes, scores, classes, masks, self.names, dists)
            self.send(annotated.tobytes(), 'bgr24', w, h)
        elif self.stream:
            self.send(raw, 'yuv420p', w, h)

        if done - self.last_dbg > 1.0 / self.debug_rate:
            self.last_dbg = done
            if annotated is None:
                img = self.cam.bgr(raw) if img is None else img
                annotated = draw(img, boxes, scores, classes, masks, self.names, dists)
            ok, jpg = cv2.imencode('.jpg', annotated, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                self.dbg_pub.publish(CompressedImage(header=header, format='jpeg', data=jpg.tobytes()))

        s = self.stats
        s['n'] += 1
        s['infer'] += done - t
        s['lat'] += done - stamp
        if done - s['t0'] > 5:
            cam_fps = (self.cam.count - s['cam0']) / (done - s['t0'])
            self.get_logger().info(
                f'{s["n"] / (done - s["t0"]):.1f} fps, inference {1000 * s["infer"] / s["n"]:.0f} ms, '
                f'frame to result {1000 * s["lat"] / s["n"]:.0f} ms, camera {cam_fps:.1f} fps, {len(arr.detections)} objects')
            self.stats = {'n': 0, 'infer': 0.0, 'lat': 0.0, 't0': done, 'cam0': self.cam.count}

    def overlay(self, w, h, boxes, scores, classes, masks, ids, dists, cols=96):
        """What the page draws: masks cropped to their box, at most cols wide, as PNG with the mask as alpha."""
        objs = []
        rows = zip(boxes.tolist(), scores.tolist(), classes.tolist(), ids, dists)
        for i, ((x1, y1, x2, y2), s, c, tid, d) in enumerate(rows):
            o = {'id': tid, 'cls': self.names[int(c)], 'score': round(s, 2),
                 'box': [round(x1), round(y1), round(x2), round(y2)], 'dist': None if d is None else round(d, 2)}
            bx1, by1, bx2, by2 = max(int(x1), 0), max(int(y1), 0), min(int(np.ceil(x2)), w), min(int(np.ceil(y2)), h)
            if masks is not None and bx2 > bx1 and by2 > by1:
                crop = masks[i, by1:by2, bx1:bx2].astype(np.uint8) * 255
                k = min(1.0, cols / crop.shape[1])
                if k < 1:  # area averaging keeps the edge soft for the browser to smooth
                    crop = cv2.resize(crop, (max(1, round(crop.shape[1] * k)), max(1, round(crop.shape[0] * k))),
                                      interpolation=cv2.INTER_AREA)
                rgba = np.dstack([np.full_like(crop, 255)] * 3 + [crop])
                ok, png = cv2.imencode('.png', rgba)
                if ok:
                    o['mask'] = [bx1, by1, bx2 - bx1, by2 - by1, base64.b64encode(png.tobytes()).decode()]
            objs.append(o)
        return {'w': w, 'h': h, 't': round(time.time(), 3), 'objs': objs}

    def from_sensor(self, msg, shape):
        dets = msg['dets']
        for d in dets:
            if d[5] not in self.ids:
                self.ids[d[5]] = len(self.names)
                self.names[len(self.names)] = d[5]
        boxes = np.array([d[:4] for d in dets], float).reshape(-1, 4)
        scores = np.array([d[4] for d in dets], float)
        classes = np.array([self.ids[d[5]] for d in dets], int)
        masks = None
        if 'masks' in msg:
            masks = self.sensor_masks(msg['masks'], boxes, shape[:2])
        return boxes, scores, classes, masks

    @staticmethod
    def sensor_masks(m, boxes, shape):
        """Per-object frame masks from the camera's soft masks: scaled up around each box, then thresholded."""
        x, y, w, h = m['rect']
        mh, mw = m['shape']
        sx, sy = mw / w, mh / h  # grid cells per frame pixel
        masks = np.zeros((len(boxes), *shape), bool)
        for i, ((x1, y1, x2, y2), (cx1, cy1, cx2, cy2, data)) in enumerate(zip(boxes, m['objs'])):
            soft = np.frombuffer(base64.b64decode(data), np.uint8).reshape(cy2 - cy1, cx2 - cx1)
            ox, oy = x + round(cx1 / sx), y + round(cy1 / sy)
            pw, ph = round((cx2 - cx1) / sx), round((cy2 - cy1) / sy)
            if pw <= 0 or ph <= 0:
                continue
            up = cv2.resize(soft, (pw, ph), interpolation=cv2.INTER_LINEAR) > 127
            fx1, fy1 = max(int(x1), ox, 0), max(int(y1), oy, 0)
            fx2, fy2 = min(int(np.ceil(x2)), ox + pw, shape[1]), min(int(np.ceil(y2)), oy + ph, shape[0])
            if fx2 > fx1 and fy2 > fy1:
                masks[i, fy1:fy2, fx1:fx2] = up[fy1 - oy:fy2 - oy, fx1 - ox:fx2 - ox]
        return masks

    def send(self, frame, pix_fmt, w, h):
        """Frames to ffmpeg -> H.264 baseline (what browsers' WebRTC takes) -> RTSP."""
        if self.encoder is None or self.encoder.poll() is not None:
            self.encoder = subprocess.Popen(
                ['ffmpeg', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', pix_fmt, '-s', f'{w}x{h}',
                 '-r', str(int(self.rate)), '-i', '-', '-c:v', 'libx264', '-preset', 'ultrafast', '-tune', 'zerolatency',
                 '-profile:v', 'baseline', '-pix_fmt', 'yuv420p', '-g', str(int(self.rate)),
                 '-b:v', f'{self.stream_kbps}k', '-maxrate', f'{self.stream_kbps}k', '-bufsize', f'{self.stream_kbps}k',
                 '-f', 'rtsp', '-rtsp_transport', 'tcp', self.stream], stdin=subprocess.PIPE)
        try:
            self.encoder.stdin.write(frame)
        except (BrokenPipeError, OSError):
            self.encoder = None  # MediaMTX restarted: reconnect with the next frame


def main():
    rclpy.init()
    rclpy.spin(YoloNode())


if __name__ == '__main__':
    main()
