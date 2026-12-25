#!/usr/bin/env python3
"""The Pi AI Camera with a network running on the IMX500, in place of rpicam-vid.

  imx500_camera.py NETWORK [--nets boxes=a.rpk,masks=b.rpk] [--width 1920] [--height 960] [--fps 15]
                  [--port 9000] [--dets 127.0.0.1:9001] [--control 127.0.0.1:9002]

NETWORK is an .rpk, or a name from /usr/share/imx500-models (ssd_mobilenetv2_fpnlite_320x320_pp).
Two kinds work: SSD-style detectors with post-processing (_pp), and Ultralytics YOLO exports
(format=imx, packaged with imx500-package), detection or segmentation, with their labels.txt next
to the .rpk as <name>.txt.

Serves raw I420 frames on tcp://127.0.0.1:PORT to one reader at a time, like
`rpicam-vid --codec yuv420 --listen`, and before each frame sends what the sensor found in it as
one UDP datagram of JSON:
  {"seq": n, "w": W, "h": H, "result": n, "net": name, "nets": [names], "loading": bool,
   "dets": [[x1, y1, x2, y2, score, label], ...],
   "masks": {"rect": [x, y, w, h], "shape": [mh, mw], "objs": [[cx1, cy1, cx2, cy2, base64], ...]}}
in frame pixels. "result" counts the network's results: a frame without a new one repeats the last,
for up to STALE_S. "masks" (segmentation only) holds each object's soft mask (probability x 255,
uint8) on the network's prototype grid (mh x mw over rect in the frame), cropped to the cells
around its box, in the order of dets: the reader scales it up and thresholds it at full size, so
the outline stays smooth. Masks stop where the datagram would pass MAX_MASK_BYTES; those objects
keep their boxes. The Pi's CPU only copies frames and works out the masks. Loading a network onto the sensor
takes 1-2 minutes the first time, a few seconds after that.

With --nets the operator page can switch networks, or to "off" (video only, no detections):
{"net": name} on the control port stops the camera, loads that network and starts again, in
seconds once the camera has it cached ("loading" is true until its first result). The choice is
kept in --state for the next start, once the camera has given a frame with it; a network that won't
load leaves the video on without one. The IMX500 takes inputs up to 640 wide: a 768 or 960 wide
network loads and then gives no results (logged after 10 minutes).

The frame's shape picks a band of the sensor, centred, as wide as it can be (all 4056 columns for
anything wider than 4:3): the stream shows that band and the network sees the same band, so a 2:1
frame with a 2:1 network (640x320) gives the full horizontal view without distortion and the
vertical view the band allows (36 deg of 52 at 2:1).
"""
import argparse
import base64
import json
import os
import socket
import threading
import time

import numpy as np
from picamera2 import Picamera2
from picamera2.devices import IMX500

MODELS = '/usr/share/imx500-models'
OFF = 'off'  # the switch's choice of no network
STALE_S = 0.5  # s without a network result before its detections go
LOAD_S, FRAME_S = 600, 10  # s without a frame before giving up: while a network loads, and after
SENSOR = (4056, 3040)  # full resolution, the inference ROI's coordinates
MAX_MASK_BYTES = 48000  # base64 of all masks: a UDP datagram holds 65507 bytes


class Server(threading.Thread):
    """One TCP reader at a time; a new one replaces the old."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.srv = socket.create_server(('127.0.0.1', port), reuse_port=True)
        self.client = None

    def run(self):
        while True:
            c, _ = self.srv.accept()
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c.settimeout(1.0)
            old, self.client = self.client, c
            if old:
                old.close()

    def send(self, data):
        c = self.client
        if c is None:
            return
        try:
            c.sendall(data)
        except OSError:
            if self.client is c:
                self.client = None
            c.close()


def resolve(network):
    if os.path.exists(network):
        return network
    return os.path.join(MODELS, f'imx500_network_{network}.rpk')


def yolo_masks(boxes, mc, proto, size, budget=MAX_MASK_BYTES):
    """Soft masks from YOLO-seg outputs: [[cx1, cy1, cx2, cy2, base64 of uint8 probability x 255], ...].

    boxes are xyxy in input pixels, size is the input (width, height). Each mask covers its box on
    the prototype grid plus a cell all round, so scaling up has the neighbours it needs.
    """
    nm, mh, mw = proto.shape
    sx, sy = mw / size[0], mh / size[1]
    objs, used = [], 0
    for (x1, y1, x2, y2), coef in zip(boxes, mc):
        cx1, cy1 = max(int(x1 * sx) - 1, 0), max(int(y1 * sy) - 1, 0)
        cx2, cy2 = min(int(np.ceil(x2 * sx)) + 1, mw), min(int(np.ceil(y2 * sy)) + 1, mh)
        p = 0.5 + 0.5 * np.tanh(0.5 * np.tensordot(coef, proto[:, cy1:cy2, cx1:cx2], 1))  # sigmoid, no overflow
        data = base64.b64encode(np.round(p * 255).astype(np.uint8).tobytes()).decode()
        used += len(data)
        if used > budget:
            break
        objs.append([cx1, cy1, cx2, cy2, data])
    return objs


def band(width, height):
    """The centred band of the sensor with the frame's aspect: (x, y, w, h) in full-resolution pixels."""
    w, h = SENSOR
    if width / height >= w / h:
        h = round(w * height / width) // 2 * 2
    else:
        w = round(h * width / height) // 2 * 2
    return (SENSOR[0] - w) // 2, (SENSOR[1] - h) // 2, w, h


def i420(buf, width, height, stride):
    """The frame as tight I420: rows padded to the stride lose their padding."""
    if stride == width:
        return buf
    a = np.frombuffer(buf, np.uint8)
    ys, cs = stride * height, stride // 2 * height // 2
    y = a[:ys].reshape(height, stride)[:, :width]
    u = a[ys:ys + cs].reshape(height // 2, stride // 2)[:, :width // 2]
    v = a[ys + cs:ys + 2 * cs].reshape(height // 2, stride // 2)[:, :width // 2]
    return b''.join(p.tobytes() for p in (y, u, v))


class Control(threading.Thread):
    """Switch requests, one UDP datagram each: {"net": name}."""

    def __init__(self, addr, nets):
        super().__init__(daemon=True)
        host, port = addr.split(':')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, int(port)))
        self.nets, self.want = nets, None

    def run(self):
        while True:
            try:
                name = json.loads(self.sock.recv(1024)).get('net')
            except (ValueError, AttributeError):
                continue
            if name in self.nets:
                self.want = name


def next_request(cam, timeout):
    """The next frame. A camera that stops sending would hang here for good: end, systemd starts us again."""
    try:
        return cam.capture_request(wait=False).get_result(timeout=timeout)
    except TimeoutError:
        print(f'no frame from the camera for {timeout:.0f} s: restarting', flush=True)
        os._exit(1)


def save_choice(path, name):
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write(name + '\n')
    except OSError:
        pass


def run_network(a, name, nets, server, udp, dest, control):
    """Load nets[name] onto the sensor and serve frames and detections until another network is asked for."""
    rpk = nets[name]
    roi = band(a.width, a.height)
    imx, labels, yolo = None, [], False
    if rpk:  # OFF: the camera alone, no detections
        imx = IMX500(rpk)  # uploads the network to the sensor (minutes the first time, then cached on the camera)
        yolo = imx.network_intrinsics is None  # Ultralytics exports carry none; Sony's zoo networks do
        labels = (imx.network_intrinsics.labels if not yolo else None) or []
        txt = os.path.splitext(rpk)[0] + '.txt'
        if not labels and os.path.exists(txt):
            labels = [ln.strip() for ln in open(txt) if ln.strip()]
        size = np.array(imx.get_input_size(), float)  # (width, height)
        imx.set_inference_roi_abs(roi)  # the network sees the band the stream shows
    cam = Picamera2(imx.camera_num if imx else 0)
    ox, oy = cam.camera_properties['ScalerCropMaximum'][:2]  # ScalerCrop counts from the active area's corner
    crop = (ox + roi[0], oy + roi[1], roi[2], roi[3])
    cam.configure(cam.create_video_configuration(main={'size': (a.width, a.height), 'format': 'YUV420'},
                                                 controls={'FrameRate': a.fps, 'ScalerCrop': crop}, buffer_count=6))
    stride = cam.camera_configuration()['main']['stride']
    cam.start()
    print(f'{name} ({rpk}): {a.width}x{a.height} at {a.fps} fps, sensor band {roi}', flush=True)

    def to_frame(nx, ny, sc):
        """Network coordinates (0..1 over the band) to frame pixels, through the crop the ISP really used."""
        sx, sy = ox + roi[0] + np.asarray(nx) * roi[2], oy + roi[1] + np.asarray(ny) * roi[3]
        return (sx - sc[0]) * a.width / sc[2], (sy - sc[1]) * a.height / sc[3]

    seq, dets, mask, results, result_t = 0, [], None, 0, 0.0
    t0, first, warned = time.monotonic(), imx is None, False
    try:
        while control is None or control.want in (None, name):
            # the first frame waits for the network to be uploaded
            req = next_request(cam, FRAME_S if seq else LOAD_S)
            try:
                md = req.get_metadata()
                sc = md['ScalerCrop']
                out = imx.get_outputs(md, add_batch=True) if imx else None
                if out is not None and not first:
                    first = True
                    print(f'first network result after {time.monotonic() - t0:.0f} s', flush=True)
                elif out is None and not first and not warned and time.monotonic() - t0 > 600:
                    warned = True  # a network the sensor won't run (too big) loads and then stays silent
                    print('no network result in 10 minutes: is the network too big for the sensor?', flush=True)
                if out is None and dets and time.monotonic() - result_t > STALE_S:
                    dets, mask, results = [], None, results + 1
                if out is not None:  # no new result for this frame: the last one still stands
                    dets, mask, results, result_t = [], None, results + 1, time.monotonic()
                    if len(out) == 5:  # YOLO seg: boxes xyxy in input pixels, scores, labels, coefficients, protos
                        keep = out[1][0] >= a.conf
                        boxes, scores, classes = out[0][0][keep], out[1][0][keep], out[2][0][keep]
                        order = np.argsort(-scores)
                        boxes, scores, classes = boxes[order], scores[order], classes[order]
                        proto = out[4][0]
                        (x1, x2), (y1, y2) = to_frame([0, 1], [0, 1], sc)
                        x, y = round(float(x1)), round(float(y1))
                        mask = {'rect': [x, y, round(float(x2)) - x, round(float(y2)) - y],
                                'shape': list(proto.shape[1:]),
                                'objs': yolo_masks(boxes, out[3][0][keep][order], proto, size)}
                        norm = boxes[:, [1, 0, 3, 2]] / size[[1, 0, 1, 0]]  # to (y0, x0, y1, x1) relative
                    elif yolo:  # YOLO detect: xyxy in input pixels, scores, labels, count
                        keep = out[1][0] >= a.conf
                        norm = out[0][0][keep][:, [1, 0, 3, 2]] / size[[1, 0, 1, 0]]
                        scores, classes = out[1][0][keep], out[2][0][keep]
                    else:  # SSD-style: (y0, x0, y1, x1) relative
                        keep = out[1][0] >= a.conf
                        norm, scores, classes = out[0][0][keep], out[1][0][keep], out[2][0][keep]
                    fx, fy = to_frame(np.clip(norm[:, [1, 3]], 0, 1), np.clip(norm[:, [0, 2]], 0, 1), sc)
                    for (x1, x2), (y1, y2), s, c in zip(fx, fy, scores, classes):
                        c = int(c)
                        dets.append([round(float(x1), 1), round(float(y1), 1), round(float(x2), 1),
                                     round(float(y2), 1), round(float(s), 3), labels[c] if c < len(labels) else str(c)])
                msg = {'seq': seq, 'w': a.width, 'h': a.height, 'dets': dets, 'result': results,
                       'net': name, 'nets': list(nets), 'loading': not first}
                if mask:
                    msg['masks'] = mask
                udp.sendto(json.dumps(msg).encode(), dest)
                frame = i420(req.make_buffer('main'), a.width, a.height, stride)
            finally:
                req.release()
            server.send(frame)
            seq += 1
            if seq == 1:
                save_choice(a.state, name)
    finally:
        cam.stop()
        cam.close()
    return control.want


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('network', help='an .rpk, a name from /usr/share/imx500-models, or a name from --nets')
    ap.add_argument('--nets', default='', help='name=network,... the operator page can switch between')
    ap.add_argument('--width', type=int, default=1920)
    ap.add_argument('--height', type=int, default=960)
    ap.add_argument('--fps', type=float, default=15)
    ap.add_argument('--port', type=int, default=9000)
    ap.add_argument('--dets', default='127.0.0.1:9001')
    ap.add_argument('--control', default='127.0.0.1:9002')
    ap.add_argument('--state', default=os.path.expanduser('~/.local/state/vector/camera_net'),
                    help='remembers the network last switched to')
    ap.add_argument('--conf', type=float, default=0.35)
    a = ap.parse_args()

    nets = dict(n.split('=', 1) for n in a.nets.split(',') if '=' in n)
    nets = {k: resolve(v) for k, v in nets.items()}
    if nets:
        nets[OFF] = None
    name = a.network if a.network in nets else None
    if name is None:  # a network outside the list: on its own, named after its file
        name = os.path.splitext(os.path.basename(a.network))[0]
        nets.setdefault(name, resolve(a.network))
    try:
        saved = open(a.state).read().strip()
        name = saved if saved in nets else name
    except OSError:
        pass

    host, port = a.dets.split(':')
    udp, dest = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port))
    server = Server(a.port)
    server.start()
    control = Control(a.control, nets)
    control.start()
    print(f'frames on :{a.port}, detections to {a.dets}, switching on {a.control} between {", ".join(nets)}',
          flush=True)
    while True:
        try:
            name = run_network(a, name, nets, server, udp, dest, control)
        except Exception as e:
            if name == OFF:  # the camera itself: systemd tries again
                raise
            print(f'{name} failed: {e!r}', flush=True)
            nets.setdefault(OFF, None)
            name = control.want if control.want not in (None, name) else OFF
        control.want = None
        print(f'switching to {name}', flush=True)


if __name__ == '__main__':
    main()
