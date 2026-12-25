#!/usr/bin/env python3
"""The operator page: http://<robot>:8080 on a phone or laptop, over Wi-Fi, LTE or Tailscale.

Video (MediaMTX WebRTC), battery, links, gait mode, a map with the GNSS position where
tapping sets waypoints, a joystick, and Sit / Wake / E-stop. While the page is open it
sends operator/heartbeat, so the link manager knows someone is watching.

JSON API (all POST bodies JSON; with the token parameter set, every request needs ?key=):
  GET  /api/state                   everything the page shows
  GET  /api/pose                    joint angles, walking speed, gait mode and the obstacles
                                    around the robot, for the top-down drawing (polled at 10 Hz)
  GET  /api/robot                   the leg geometry (legs.yaml) and the parts' outlines from the CAD
                                    model (silhouette.json, from tools/cad_urdf.py), once; gzip
  GET  /api/robot3d                 the simplified CAD model for the 3D view (robot3d.json), gzip
  POST /api/cmd {vx, vy, wz, sid, seq}   -1..1 each, scaled by max_v / max_w, to cmd_vel/teleop; one that
                                    arrives after a later seq from the same page (sid) is dropped
  POST /api/heartbeat
  POST /api/mission {points: [[lat, lon], ...]}    POST /api/cancel
  POST /api/home {lat, lon}         the home point link_manager walks back to on a total link loss
  POST /api/sentinel  /api/wake  /api/estop {on}
  POST /api/gait {name}             tripod, ripple or wave (only while standing)
  POST /api/height {step}           body height up (+1) or down (-1) by 5 mm, gait_node body_z, within its
                                    height_min..height_max
  POST /api/beep                    two beeps from the carrier's buzzer, to find the robot
  POST /api/blackbox                save the black box now (blackbox.py); state.blackbox names the last bag
  POST /api/calibrate {leg, joint, mode}   sweep a leg's servos over CAN (leg_config.py's calibration), only
                                    with the legs off (sitting); progress and results in state.cal
  POST /api/calibrate/save          store that leg's new calibration in its flash
  POST /api/lte {on}                the LTE module's supply, through the IO MCU
  POST /api/camera_net {name}       switch the AI camera's network (names from the overlay's nets)
  GET  /api/snapshot                the latest annotated camera frame, JPEG
  GET  /api/overlay                 server-sent events: yolo_node's overlay (boxes, masks) as it comes,
                                    for the page to draw over the video
The icons and manifest.webmanifest need no key (the manifest's start_url carries the key it
was asked with, when that key is right, so the home screen shortcut opens the page).
"""
import gzip
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, quote, urlparse

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geographic_msgs.msg import GeoPath, GeoPoint, GeoPoseStamped
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CompressedImage, Imu, JointState, NavSatFix
from std_msgs.msg import Bool, Empty, Float32MultiArray, String, UInt8MultiArray
from std_srvs.srv import SetBool, Trigger

try:
    from vision_msgs.msg import Detection2DArray, Detection3DArray
except ImportError:  # the page works without the vision messages, just without detections
    Detection2DArray = Detection3DArray = None

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
HEIGHT_STEP = 0.005
MAX_BODY = 64 * 1024
# how long the page shows a value after its last message, s; older means whoever sent it is gone
FRESH = {'battery': 3.0, 'fix': 5.0, 'attitude': 2.0, 'heading': 3.0, 'objects': 2.0}
# latched topics come once, so there it's the publisher that has to be alive
LATCHED_FROM = {'mode': 'gait_node/mode', 'active': 'links/active', 'mission': 'mission/status',
                'estop_line': 'power/estop', 'estop_gait': 'gait_node/estopped'}
# what the page shows from the IO MCU's diagnostics (io_bridge.py), parsed
IO_NUM = ('vbat', 'v5', 'temp', 'uptime_s', 'lora_rssi', 'lora_snr')
IO_INT = ('sats', 'fix_quality', 'beacons')
IO_BOOL = ('lte_en', 'lte_status', 'crsf', 'lidar', 'gnss', 'fix', 'lora', 'host')



def finite(v):
    """NaN and infinities -> None, all the way down: the browser's JSON.parse refuses them."""
    if isinstance(v, float):
        return v if math.isfinite(v) else None
    if isinstance(v, dict):
        return {k: finite(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [finite(x) for x in v]
    return v

class Operator(Node):
    def __init__(self):
        super().__init__('operator_page')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.port = p('port', 8080)
        self.token = p('token', '')
        self.can_interface = p('can_interface', 'can0')  # for the calibration wizard
        self.cal_lock = threading.Lock()
        self.max_v, self.max_w = p('max_v', 0.10), p('max_w', 0.5)
        self.video = p('video', ':8889/yolo')  # MediaMTX WebRTC, relative to the page's host
        self.lock = threading.Lock()
        self.s = {'battery': None, 'mode': None, 'active': None, 'mission': None, 'estop': None,
                  'fix': None, 'heading': None, 'diag': {}, 'io': None, 'lora_rx': None, 'attitude': None,
                  'home': None, 'blackbox': None, 'cal': None, 'estop_line': None, 'estop_gait': None}
        self.put_t = {}
        self.seq = {}  # page (sid) -> its last drive command
        self.height_range = (-0.005, 0.03)  # gait_node's, once it has answered
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel/teleop', 10)
        self.home_pub = self.create_publisher(GeoPoint, 'home/set', 10)
        self.hb_pub = self.create_publisher(Empty, 'operator/heartbeat', 10)
        self.net_pub = self.create_publisher(String, 'yolo/set_network', 2)
        self.mission_pub = self.create_publisher(GeoPath, 'mission', 10)
        self.sentinel = self.create_client(Trigger, 'gait_node/sentinel')
        self.wake = self.create_client(Trigger, 'gait_node/wake')
        self.estop = self.create_client(SetBool, 'gait_node/estop')
        self.cancel = self.create_client(Trigger, 'mission/cancel')
        self.beep = self.create_client(Trigger, 'io/beep')
        self.blackbox = self.create_client(Trigger, 'blackbox/save')
        self.lte = self.create_client(SetBool, 'io/lte_power')
        self.sub(UInt8MultiArray, 'lora/rx', self.on_lora)
        self.sub(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.sub(BatteryState, 'battery', self.on_battery)
        self.sub(String, 'gait_node/mode', lambda m: self.put('mode', m.data), LATCHED)
        self.sub(String, 'links/active', lambda m: self.put('active', m.data), LATCHED)
        self.sub(String, 'mission/status', lambda m: self.put('mission', m.data), LATCHED)
        # where link_manager walks the robot back to when every link is gone
        self.sub(GeoPoint, 'home', lambda m: self.put('home', [m.latitude, m.longitude]), LATCHED)
        self.sub(String, 'blackbox/saved', lambda m: self.put('blackbox', {'name': m.data, 't': time.time()}))
        self.sub(Bool, 'power/estop', lambda m: self.put('estop_line', m.data), LATCHED)
        self.sub(Bool, 'gait_node/estopped', lambda m: self.put('estop_gait', m.data), LATCHED)
        self.sub(NavSatFix, 'gnss/fix', self.on_fix)
        self.sub(Odometry, 'odometry/global', self.on_odom)
        self.sub(DiagnosticArray, '/diagnostics', self.on_diag)
        self.pose = {'joints': {}, 'motion': [0.0, 0.0, 0.0], 'sectors': None}
        self.sub(JointState, 'joint_states', self.on_joints)
        self.sub(Odometry, 'odom/legs', self.on_legs)
        self.sub(Float32MultiArray, 'obstacles/sectors', self.on_sectors)
        config = os.path.join(get_package_share_directory('vector_description'), 'config')
        try:
            with open(os.path.join(config, 'legs.yaml')) as f:
                g = yaml.safe_load(f)
            self.robot = {k: g[k] for k in ('coxa', 'femur', 'tibia', 'body', 'mounts', 'stand')}
        except (OSError, KeyError, yaml.YAMLError):
            self.robot = None
        if self.robot is not None:
            try:  # the page falls back to plain lines without it
                with open(os.path.join(config, 'silhouette.json')) as f:
                    self.robot['shape'] = json.load(f)
            except (OSError, ValueError):
                pass
        self.robot_gz = gzip.compress(json.dumps(self.robot or {}).encode())
        try:  # loaded by the page only when the 3D view is opened
            with open(os.path.join(config, 'robot3d.json'), 'rb') as f:
                self.robot3d_gz = gzip.compress(f.read())
        except OSError:
            self.robot3d_gz = None
        self.last_cmd = 0.0
        self.create_timer(0.1, self.cmd_watchdog)
        self.set_params = self.create_client(SetParameters, 'gait_node/set_parameters')
        self.get_params = self.create_client(GetParameters, 'gait_node/get_parameters')
        self.jpeg = None
        self.sub(CompressedImage, 'yolo/debug/compressed', lambda m: setattr(self, 'jpeg', bytes(m.data)))
        self.overlay, self.overlay_seq, self.overlay_cv = None, 0, threading.Condition()
        self.sub(String, 'yolo/overlay', self.on_overlay, 2)
        self.s['objects'] = []
        self.dists = {}
        if Detection2DArray is not None:
            self.sub(Detection2DArray, 'yolo/detections', self.on_detections)
            self.sub(Detection3DArray, 'yolo/detections_3d', self.on_detections_3d)
        self.s['gait'] = self.s['body_z'] = None
        self.create_timer(2.0, self.refresh_params)

    def sub(self, t, topic, cb, qos=10):
        self.create_subscription(t, topic, cb, qos)

    def put(self, key, value):
        with self.lock:
            self.s[key] = value
            self.put_t[key] = time.monotonic()

    def on_battery(self, m):
        # time left: the charge in the pack over the discharge current averaged over a minute
        # or so, so a step or a pause doesn't swing it
        now, draw = time.monotonic(), max(0.0, -m.current)
        last = getattr(self, 'draw_t', None)
        k = 1.0 if last is None else min(1.0, (now - last) / BATTERY_TAU)
        self.draw = draw if last is None else self.draw + k * (draw - self.draw)
        self.draw_t = now
        left = None
        if (math.isfinite(m.capacity) and m.capacity > 0 and m.percentage >= 0 and self.draw > 0.3
                and m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING):
            left = round(m.capacity * m.percentage / self.draw * 3600 / 60) * 60
        self.put('battery', {'voltage': round(m.voltage, 2), 'current': round(m.current, 2),
                             'percent': round(m.percentage * 100), 'status': m.power_supply_status,
                             'remaining_s': left})

    def on_fix(self, m):
        known = bool(m.position_covariance_type > 0 and m.position_covariance[0] >= 0)
        # with no fix nmea_navsat_driver sends NaN, which the page's JSON.parse refuses
        ok = math.isfinite(m.latitude) and math.isfinite(m.longitude)
        self.put('fix', {'lat': m.latitude if ok else None, 'lon': m.longitude if ok else None,
                         'status': m.status.status if ok else -1, 't': time.time(),
                         'alt': round(m.altitude, 1) if math.isfinite(m.altitude) else None,
                         'acc': round(math.sqrt(float(m.position_covariance[0])), 1) if known else None})

    def on_imu(self, m):
        q = m.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.put('attitude', {'roll': round(math.degrees(roll), 1), 'pitch': round(math.degrees(pitch), 1),
                              'heading': round((90 - math.degrees(yaw)) % 360),  # ENU yaw -> compass
                              'absolute': bool(m.orientation_covariance[8] < 1.0), 't': time.time()})

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.put('heading', round((90 - math.degrees(yaw)) % 360))  # ENU yaw -> compass

    def on_overlay(self, m):
        with self.overlay_cv:
            self.overlay, self.overlay_seq = m.data, self.overlay_seq + 1
            self.overlay_cv.notify_all()

    def overlay_events(self, write, keepalive=5.0):
        """Each new overlay as an event until the browser goes; a comment now and then finds out when."""
        seq = self.overlay_seq
        while True:
            with self.overlay_cv:
                fresh = self.overlay_cv.wait_for(lambda: self.overlay_seq != seq, timeout=keepalive)
                seq, data = self.overlay_seq, self.overlay
            write(f'data: {data}\n\n'.encode() if fresh and data else b': idle\n\n')

    def on_detections(self, m):
        now = time.time()
        objs = {}
        for d in m.detections:
            if d.results:
                c = d.results[0].hypothesis.class_id
                objs[c] = objs.get(c, 0) + 1
        out = []
        for c, n in sorted(objs.items(), key=lambda kv: -kv[1]):
            dist = self.dists.get(c)
            out.append({'cls': c, 'n': n, 'dist': round(dist[0], 1) if dist and now - dist[1] < 1.0 else None})
        self.put('objects', out)

    def on_detections_3d(self, m):
        now = time.time()
        for d in m.detections:
            if d.results:
                p = d.bbox.center.position
                dist, c = math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z), d.results[0].hypothesis.class_id
                if c not in self.dists or now - self.dists[c][1] > 0.2 or dist < self.dists[c][0]:
                    self.dists[c] = (dist, now)

    def refresh_params(self):
        """The gait and body height as gait_node has them, for the page."""
        if not self.get_params.service_is_ready():
            self.put('gait', None)
            self.put('body_z', None)
            return
        fut = self.get_params.call_async(GetParameters.Request(names=['gait', 'body_z', 'height_min', 'height_max']))

        def done(f):
            r = f.result()
            if r and len(r.values) == 4:
                self.put('gait', r.values[0].string_value or None)
                self.put('body_z', round(r.values[1].double_value, 3))
                if r.values[2].type == r.values[3].type == ParameterType.PARAMETER_DOUBLE:
                    self.height_range = (r.values[2].double_value, r.values[3].double_value)
        fut.add_done_callback(done)

    def set_param(self, name, value):
        """(ok, reason); waits for gait_node, called from an HTTP thread while the node spins."""
        if not self.set_params.service_is_ready():
            return False, 'gait_node not available'
        v = ParameterValue()
        if isinstance(value, str):
            v.type, v.string_value = ParameterType.PARAMETER_STRING, value
        else:
            v.type, v.double_value = ParameterType.PARAMETER_DOUBLE, float(value)
        done = threading.Event()
        fut = self.set_params.call_async(SetParameters.Request(parameters=[Parameter(name=name, value=v)]))
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(2.0) or not fut.result() or not fut.result().results:
            return False, 'no answer'
        r = fut.result().results[0]
        if r.successful:
            self.put({'gait': 'gait', 'body_z': 'body_z'}[name], value)
        return r.successful, r.reason

    def height(self, step):
        z = self.s.get('body_z') or 0.0
        low, high = self.height_range
        z = max(low, min(high, z + (HEIGHT_STEP if step > 0 else -HEIGHT_STEP)))
        return self.set_param('body_z', round(z, 3))

    def on_joints(self, m):
        with self.lock:
            self.pose['joints'] = {n: round(p, 3) for n, p in zip(m.name, m.position)}
            self.pose['joints_t'] = time.time()

    def on_legs(self, m):
        t = m.twist.twist
        with self.lock:
            self.pose['motion'] = [round(t.linear.x, 3), round(t.linear.y, 3), round(t.angular.z, 3)]

    def on_sectors(self, m):
        with self.lock:
            self.pose['sectors'] = [None if not math.isfinite(v) else round(v, 2) for v in m.data]
            self.pose['sectors_t'] = time.time()

    def pose_state(self):
        with self.lock:
            p = dict(self.pose)
            p['mode'] = self.s['mode']
        if p.get('sectors_t') and time.time() - p['sectors_t'] > 1.0:
            p['sectors'] = None  # stale: no HUD rather than an old one
        if p.get('joints_t') and time.time() - p['joints_t'] > 1.0:
            p['joints'], p['motion'] = {}, [0.0, 0.0, 0.0]
        return p

    def on_lora(self, m):
        data = bytes(m.data)
        text = data.decode('utf-8', 'replace') if all(32 <= b < 127 for b in data) else data.hex(' ')
        self.put('lora_rx', {'text': text[:80], 't': time.time()})

    def on_diag(self, m):
        with self.lock:
            for st in m.status:
                if st.name.startswith(('links: ', 'power: ', 'io: ', 'imu: ')):
                    self.s['diag'][st.name] = {'level': int.from_bytes(st.level, 'little') if isinstance(st.level, bytes)
                                               else int(st.level), 'message': st.message, 't': time.time(),
                                               'values': {kv.key: kv.value for kv in st.values[:24]}}
                if st.name == 'io: mcu':
                    self.s['io'] = self.io_values(st.values)

    @staticmethod
    def io_values(values):
        v = {kv.key: kv.value for kv in values}
        out = {}
        for k in IO_NUM:
            try:
                out[k] = float(v[k])
            except (KeyError, ValueError):
                out[k] = None
        for k in IO_INT:
            out[k] = int(v[k]) if v.get(k, '').isdigit() else None
        for k in IO_BOOL:
            out[k] = v.get(k) == 'True'
        out['version'] = v.get('version')
        return out

    def state(self):
        with self.lock:
            s = json.loads(json.dumps(self.s))
            mono = time.monotonic()
            old = [k for k, limit in FRESH.items() if mono - self.put_t.get(k, -1e9) > limit]
        old += [k for k, topic in LATCHED_FROM.items() if not self.count_publishers(topic)]
        for k in old:
            s[k] = [] if k == 'objects' else None
        # the wire (power board) or ros (gait_node), whichever knows
        known = [v for v in (s.pop('estop_line'), s.pop('estop_gait')) if v is not None]
        s['estop'] = any(known) if known else None
        now = time.time()
        # everything reports at least every second; anything older means it's gone
        stale = [k for k, d in s['diag'].items() if now - d.pop('t') > 5.0]
        for k in stale:
            del s['diag'][k]
        if 'io: mcu' not in s['diag']:
            s['io'] = None  # the bridge went quiet: show nothing rather than old numbers
        s['video'] = self.video
        s['max_v'], s['max_w'] = self.max_v, self.max_w
        return s

    def late(self, sid, seq):
        """True for a drive command overtaken by a later one from the same page: a slow link can
        hold one back and deliver it after the stop."""
        if not isinstance(sid, str) or not isinstance(seq, int):
            return False
        with self.lock:
            if seq <= self.seq.get(sid[:32], -1):
                return True
            self.seq.pop(sid[:32], None)
            self.seq[sid[:32]] = seq
            while len(self.seq) > 32:
                del self.seq[next(iter(self.seq))]
        return False

    def drive(self, vx, vy, wz):
        def clamp(v):
            try:
                v = float(v)
            except (TypeError, ValueError):
                return 0.0
            return max(-1.0, min(1.0, v)) if math.isfinite(v) else 0.0
        t = Twist()
        t.linear.x, t.linear.y = clamp(vx) * self.max_v, clamp(vy) * self.max_v
        t.angular.z = clamp(wz) * self.max_w
        self.cmd_pub.publish(t)
        self.hb_pub.publish(Empty())
        self.last_cmd = time.monotonic()

    def cmd_watchdog(self):
        # the page sends at 10 Hz while the stick is held; a dropped phone mustn't leave it walking
        if self.last_cmd and time.monotonic() - self.last_cmd > 0.4:
            self.cmd_pub.publish(Twist())
            self.last_cmd = 0.0

    def mission(self, points):
        path = GeoPath()
        path.header.stamp = self.get_clock().now().to_msg()
        for lat, lon in points:
            g = GeoPoseStamped()
            g.pose.position.latitude, g.pose.position.longitude = float(lat), float(lon)
            path.poses.append(g)
        self.mission_pub.publish(path)

    # ---- the calibration wizard: leg_config.py's calibration over CAN, in a thread ----
    @staticmethod
    def leg_config():
        import importlib.util
        from ament_index_python.packages import get_package_prefix
        path = os.path.join(get_package_prefix('vector_hw'), 'lib', 'vector_hw', 'leg_config.py')
        spec = importlib.util.spec_from_file_location('leg_config', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    def start_calibration(self, leg, joint, mode):
        """None if started, else why not."""
        with self.lock:
            sitting = self.s['mode'] in ('sentinel', 'halted')
            running = self.s['cal'] and self.s['cal']['phase'] == 'running'
        if not sitting:
            return 'sit the robot down first (Sentinel): the legs have to be off'
        if running or not self.cal_lock.acquire(blocking=False):
            return 'a calibration is already running'
        self.put('cal', {'leg': leg, 'joint': joint, 'mode': mode, 'phase': 'running', 't': time.time(),
                         'results': {}, 'failed': {}, 'message': '', 'saved': False})
        threading.Thread(target=self.run_calibration, args=(leg, joint, mode), daemon=True).start()
        return None

    def run_calibration(self, leg, joint, mode):
        cal = dict(self.s['cal'])
        bus = None
        try:
            lc = self.leg_config()
            bus = lc.Bus(self.can_interface)
            results, failed = lc.calibrate(bus, leg, joint, mode)
            cal['results'] = {lc.JOINTS[j]: {'mid_mv': round(r['mid_mv'], 1), 'slope': round(r['slope'], 4),
                                             'fit_err_mv': round(r['fit_err_mv'], 1)} for j, r in results.items()}
            cal['failed'] = {lc.JOINTS[j]: round(e, 1) for j, e in failed.items()}
            cal['phase'] = 'failed' if failed else 'done'
        except Exception as e:  # noqa: BLE001: whatever it is, the page should say it
            cal['phase'], cal['message'] = 'error', str(e) or type(e).__name__
        finally:
            if bus is not None:
                bus.bus.shutdown()
            self.put('cal', cal)
            self.cal_lock.release()

    def save_calibration(self):
        with self.lock:
            cal = self.s['cal']
        if not cal or cal['phase'] != 'done':
            return 'nothing to save: calibrate first, without failures'
        bus = None
        try:
            lc = self.leg_config()
            bus = lc.Bus(self.can_interface)
            status, _ = bus.request(lc.LEGS[cal['leg']], 0, 0, 0, lc.OP_SAVE)
            if status != lc.ST_OK:
                return f'the leg refused ({lc.STATUS_NAMES[status]})'
        except Exception as e:  # noqa: BLE001
            return str(e) or type(e).__name__
        finally:
            if bus is not None:
                bus.bus.shutdown()
        self.put('cal', dict(cal, saved=True))
        return None

    def call(self, client, req):
        if not client.service_is_ready():
            return False
        client.call_async(req)
        return True


BATTERY_TAU = 60.0  # s, averaging time of the current behind the time-left estimate
ICONS = {'/icon.svg': 'image/svg+xml', '/icon-192.png': 'image/png', '/icon-512.png': 'image/png',
         '/apple-touch-icon.png': 'image/png'}


def manifest(key):
    return {'name': 'V.E.C.T.O.R.', 'short_name': 'VECTOR', 'display': 'fullscreen', 'orientation': 'landscape',
            'background_color': '#0a0d12', 'theme_color': '#0a0d12', 'start_url': '/' + (f'?key={quote(key, safe="")}' if key else ''),
            'icons': [{'src': '/icon-192.png', 'sizes': '192x192', 'type': 'image/png'},
                      {'src': '/icon-512.png', 'sizes': '512x512', 'type': 'image/png'},
                      {'src': '/icon.svg', 'sizes': 'any', 'type': 'image/svg+xml'}]}


def handler(node, page, icons):
    class Handler(BaseHTTPRequestHandler):
        timeout = 15  # s, or a phone that went away keeps its thread for good

        def log_message(self, *args):
            pass

        def allowed(self):
            q = parse_qs(urlparse(self.path).query)
            return not node.token or q.get('key', [''])[0] == node.token

        def reply(self, code, body, ctype='application/json', encoding=None, cache='no-store'):
            data = body if isinstance(body, bytes) else json.dumps(finite(body)).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            if encoding:
                self.send_header('Content-Encoding', encoding)
            self.send_header('Cache-Control', cache)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = urlparse(self.path).path
            if path in icons:
                return self.reply(200, icons[path], ICONS[path], cache='max-age=86400')
            if path == '/manifest.webmanifest':
                key = parse_qs(urlparse(self.path).query).get('key', [''])[0] if self.allowed() else ''
                return self.reply(200, manifest(key if node.token else ''), 'application/manifest+json')
            if not self.allowed():
                return self.reply(403, {'error': 'key'})
            if path in ('/', '/index.html'):
                return self.reply(200, page, 'text/html; charset=utf-8')
            if path == '/api/state':
                return self.reply(200, node.state())
            if path == '/api/pose':
                return self.reply(200, node.pose_state())
            if path == '/api/robot':
                if 'gzip' in self.headers.get('Accept-Encoding', ''):
                    return self.reply(200, node.robot_gz, encoding='gzip')
                return self.reply(200, node.robot or {})
            if path == '/api/robot3d':
                if node.robot3d_gz is None:
                    return self.reply(404, {'error': 'no robot3d.json'})
                if 'gzip' in self.headers.get('Accept-Encoding', ''):
                    return self.reply(200, node.robot3d_gz, encoding='gzip', cache='max-age=3600')
                return self.reply(200, gzip.decompress(node.robot3d_gz), cache='max-age=3600')
            if path == '/api/overlay':
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()

                def write(data):
                    self.wfile.write(data)
                    self.wfile.flush()
                try:
                    node.overlay_events(write)
                except OSError:  # the page went away
                    pass
                return
            if path == '/api/snapshot':
                if node.jpeg is None:
                    return self.reply(404, {'error': 'no camera frame yet'})
                return self.reply(200, node.jpeg, 'image/jpeg')
            self.reply(404, {'error': 'not found'})

        def same_page(self):
            """Another website open in the same browser can post here too, but not as JSON without
            asking first, and it can't hide its Origin."""
            origin = self.headers.get('Origin')
            return (self.headers.get('Content-Type', '').split(';')[0].strip().lower() == 'application/json'
                    and (not origin or urlparse(origin).netloc == self.headers.get('Host')))

        def do_POST(self):
            if not self.allowed():
                return self.reply(403, {'error': 'key'})
            if not self.same_page():
                return self.reply(403, {'error': 'JSON from this page only'})
            try:
                self.post()
            except (TypeError, ValueError, OverflowError):
                self.reply(400, {'error': 'bad value'})

        def post(self):
            try:
                n = int(self.headers.get('Content-Length') or 0)
                if not 0 <= n <= MAX_BODY:
                    return self.reply(413, {'error': 'too long'})
                body = json.loads(self.rfile.read(n) or b'{}')
            except (ValueError, json.JSONDecodeError):
                return self.reply(400, {'error': 'bad json'})
            if not isinstance(body, dict):
                return self.reply(400, {'error': 'bad json'})
            path = urlparse(self.path).path
            ok = True
            if path == '/api/cmd':
                if node.late(body.get('sid'), body.get('seq')):
                    return self.reply(200, {'ok': True, 'late': True})
                node.drive(body.get('vx', 0), body.get('vy', 0), body.get('wz', 0))
            elif path == '/api/heartbeat':
                node.hb_pub.publish(Empty())
            elif path == '/api/mission':
                pts = body.get('points', [])
                if not all(len(p) == 2 and -90 <= p[0] <= 90 and -180 <= p[1] <= 180 for p in pts):
                    return self.reply(400, {'error': 'points are [lat, lon]'})
                node.mission(pts)
            elif path == '/api/home':
                lat, lon = body.get('lat'), body.get('lon')
                if not (isinstance(lat, (int, float)) and isinstance(lon, (int, float)) and -90 <= lat <= 90
                        and -180 <= lon <= 180):
                    return self.reply(400, {'error': 'lat, lon'})
                node.home_pub.publish(GeoPoint(latitude=float(lat), longitude=float(lon)))
            elif path == '/api/cancel':
                ok = node.call(node.cancel, Trigger.Request())
            elif path == '/api/sentinel':
                ok = node.call(node.sentinel, Trigger.Request())
            elif path == '/api/wake':
                ok = node.call(node.wake, Trigger.Request())
            elif path == '/api/beep':
                ok = node.call(node.beep, Trigger.Request())
            elif path == '/api/blackbox':
                ok = node.call(node.blackbox, Trigger.Request())
            elif path == '/api/calibrate':
                if body.get('leg') not in ('L1', 'L2', 'L3', 'R1', 'R2', 'R3') or \
                        body.get('joint', 'all') not in ('all', 'coxa', 'femur', 'tibia') or \
                        body.get('mode', 'full') not in ('full', 'limits'):
                    return self.reply(400, {'error': 'leg L1..R3, joint all/coxa/femur/tibia, mode full/limits'})
                why = node.start_calibration(body['leg'], body.get('joint', 'all'), body.get('mode', 'full'))
                if why:
                    return self.reply(409, {'error': why})
            elif path == '/api/calibrate/save':
                why = node.save_calibration()
                if why:
                    return self.reply(409, {'error': why})
            elif path == '/api/camera_net':
                name = str(body.get('name', ''))
                if not name:
                    return self.reply(400, {'error': 'name'})
                node.net_pub.publish(String(data=name))
                ok = True
            elif path == '/api/lte':
                ok = node.call(node.lte, SetBool.Request(data=bool(body.get('on', False))))
            elif path == '/api/estop':
                ok = node.call(node.estop, SetBool.Request(data=bool(body.get('on', True))))
            elif path in ('/api/gait', '/api/height'):
                if path == '/api/gait':
                    if body.get('name') not in ('tripod', 'ripple', 'wave'):
                        return self.reply(400, {'error': 'tripod, ripple or wave'})
                    ok, reason = node.set_param('gait', body['name'])
                else:
                    ok, reason = node.height(float(body.get('step', 1)))
                return self.reply(200 if ok else 409, {'ok': ok, 'reason': reason})
            else:
                return self.reply(404, {'error': 'not found'})
            self.reply(200 if ok else 503, {'ok': ok})
    return Handler


def main():
    rclpy.init()
    node = Operator()
    web = os.path.join(get_package_share_directory('vector_link'), 'web')
    page = open(os.path.join(web, 'index.html'), 'rb').read()
    icons = {}
    for path in ICONS:
        try:
            with open(os.path.join(web, path[1:]), 'rb') as f:
                icons[path] = f.read()
        except OSError:
            pass
    server = ThreadingHTTPServer(('0.0.0.0', node.port), handler(node, page, icons))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'operator page on http://0.0.0.0:{node.port}' + (' (key required)' if node.token else ''))
    try:
        rclpy.spin(node)
    finally:
        server.shutdown()


if __name__ == '__main__':
    main()
