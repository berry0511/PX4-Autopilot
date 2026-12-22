"""Gazebo Harmonic X500 measurements <-> PX4 HIL over a single USB CDC link."""
import math
import queue
import random
import signal
import struct
import sys
import time

import serial
import gz.transport13 as gz
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.magnetometer_pb2 import Magnetometer
from gz.msgs10.fluid_pressure_pb2 import FluidPressure
from gz.msgs10.navsat_pb2 import NavSat
from gz.msgs10.actuators_pb2 import Actuators
import kty_mav as mav

HIL = mav.MAV_MODE_FLAG_HIL_ENABLED
ARMED = mav.MAV_MODE_FLAG_SAFETY_ARMED
SOURCE = 242  # also the PX4 MAVLink GPS device address
EXPECTED = {"SYS_HITL": 1, "SYS_AUTOSTART": 1001, "IMU_INTEG_RATE": 250,
            "IMU_GYRO_RATEMAX": 250, "HIL_ACT_REV": 0,
            **{f"HIL_ACT_FUNC{i}": 100+i for i in range(1, 5)}}


def integer(param):
    # PX4 transports integer params as raw bytes in a MAVLink float slot.
    if param.param_type != mav.MAV_PARAM_TYPE_INT32:
        raise ValueError("Expected integer: " + param.param_id)
    return struct.unpack("<i", struct.pack("<f", param.param_value))[0]


def speeds(msg):
    u = msg.controls[:4]
    if (msg.mode & (HIL | ARMED)) != HIL | ARMED or len(u) != 4 or not all(0 <= x <= 1 for x in u) or not any(u):
        return [0.] * 4
    # 4001_gz_x500: non-reversible normalized motor command -> rad/s.
    return [150. + 850. * x for x in u]


def timestamp(message):
    stamp = message.header.stamp
    return stamp.sec * 1000000 + stamp.nsec // 1000


class Sensors:
    def __init__(self, tx):
        self.tx = tx
        self.noise = [0.] * 6
        self.rng = random.Random(1001)
        self.stamps = {}
        self.fresh = {}
        self.mag = self.baro = None
        self.sent = 0

    def accept(self, kind, msg, now):
        stamp = timestamp(msg)
        if stamp <= self.stamps.get(kind, 0):
            return
        self.stamps[kind] = stamp
        if kind == "mag":
            b = msg.field_tesla
            # Same Harmonic handedness and units as GZBridge::magnetometerCallback.
            self.mag = (-b.y, -b.x, b.z)
            if not all(map(math.isfinite, self.mag)):
                raise ValueError("invalid magnetic measurement")
        elif kind == "baro":
            if not 0 < msg.pressure < 200000:
                raise ValueError("invalid air pressure")
            self.baro = msg.pressure / 100.
        elif kind == "gps":
            self.gps(stamp, msg)
        elif kind == "imu":
            a, w = msg.linear_acceleration, msg.angular_velocity
            values = (a.x, -a.y, -a.z, w.x, -w.y, -w.z)  # FLU -> FRD
            if not all(map(math.isfinite, values)):
                raise ValueError("invalid IMU")
            flags = 0x3f | (0x1c0 if self.mag else 0) | (0x1a00 if self.baro else 0)
            self.tx.hil_sensor_send(stamp, *values, *(self.mag or (0., 0., 0.)),
                                    self.baro or 0., 0., 0., 15., flags)
            self.mag = self.baro = None
            self.sent += 1
        self.fresh[kind] = now

    def gps(self, stamp, g):
        # Native NavSat is ideal on X500. Apply GZBridge::addGpsNoise's
        # correlated F9P model BEFORE creating any HIL_GPS measurement.
        n = self.noise
        for i in range(6):
            n[i] = (.93 if i < 3 else .85) * n[i] + self.rng.gauss(0., (.008, .008, .012, .01, .01, .012)[i])
        lat = g.latitude_deg + math.degrees(n[0] / 6371000.)
        lon = g.longitude_deg + math.degrees(n[1] / 6371000.)
        alt = g.altitude + n[2]
        vn, ve, vd = g.velocity_north+n[3], g.velocity_east+n[4], -g.velocity_up+n[5]
        if not (abs(lat) <= 90 and abs(lon) <= 180 and abs(alt) < 2e6 and max(map(abs, (vn, ve, vd))) < 327):
            raise ValueError("invalid GNSS")
        self.tx.hil_gps_send(stamp, 3, round(lat*1e7), round(lon*1e7), round(alt*1000),
                             90, 178, round(math.hypot(vn, ve)*100), round(vn*100),
                             round(ve*100), round(vd*100), 65535, 10)


class Link:
    def __init__(self, port, publish):
        self.port, self.publish = port, publish
        self.codec = mav.MAVLink(port, srcSystem=SOURCE, srcComponent=mav.MAV_COMP_ID_PERIPHERAL)
        self.codec.robust_parsing = True
        self.system = None
        self.pending = dict(EXPECTED)
        self.last_heartbeat = self.last_motor = self.last_stamp = 0
        self.motor_count = 0
        self.active = False
        self.requested = 0
        self.last_kty = self.armed_since = self.diag_stamp = 0
        self.diag = None

    @property
    def confirmed(self):
        return self.system and not self.pending and self.last_kty

    def zero(self):
        self.publish([0.] * 4)
        self.active = False

    def receive(self, msg, now):
        if msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
            return
        source = msg.get_srcSystem()
        if self.system and self.system != source:
            raise RuntimeError("multiple autopilots on link")
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if not source or msg.autopilot != mav.MAV_AUTOPILOT_PX4 or not msg.base_mode & HIL:
                raise RuntimeError("not a PX4 HIL board")
            if not self.confirmed and msg.base_mode & ARMED:
                raise RuntimeError("disarm before connecting")
            self.system, self.last_heartbeat = source, now
            if not msg.base_mode & ARMED:
                self.armed_since = 0
                self.zero()
            elif not self.armed_since:
                self.armed_since = now
        elif self.system and kind == "DEBUG_FLOAT_ARRAY" and msg.name == "KTY_HITL" and msg.array_id == 743:
            if msg.time_usec <= self.diag_stamp:
                return
            if msg.data[21] != 1.:
                raise RuntimeError("KTY HITL configuration invalid")
            self.last_kty, self.diag_stamp, self.diag = now, msg.time_usec, msg.data
        elif self.system and kind == "PARAM_VALUE" and msg.param_id in EXPECTED:
            if integer(msg) != EXPECTED[msg.param_id]:
                raise RuntimeError("not X500 HITL: " + msg.param_id)
            self.pending.pop(msg.param_id, None)
        elif self.confirmed and kind == "HIL_ACTUATOR_CONTROLS":
            if msg.time_usec <= self.last_stamp:
                return
            self.last_stamp = msg.time_usec
            self.last_motor = now
            self.motor_count += 1
            output = speeds(msg)
            self.active = any(output)
            self.publish(output)

    def tick(self, now):
        if self.system and now - self.last_heartbeat > 3:
            raise RuntimeError("PX4 heartbeat lost")
        if self.last_kty and now - self.last_kty > 4:
            raise RuntimeError("KTY controller diagnostic lost")
        if self.armed_since and now - self.armed_since > 1 and self.last_motor < self.armed_since:
            raise RuntimeError("no HIL actuator frame after arming")
        if (self.active or (self.armed_since and self.last_motor >= self.armed_since)) and now - self.last_motor > .1:
            self.zero()
            raise RuntimeError("HIL output stream lost")
        if self.system and self.pending and now >= self.requested:
            self.codec.param_request_read_send(self.system, 1, next(iter(self.pending)).encode(), -1)
            self.requested = now + .1
        if self.port.in_waiting:
            for msg in self.codec.parse_buffer(self.port.read(self.port.in_waiting)) or ():
                self.receive(msg, now)


def run(port, world, model):
    node = gz.Node()
    pub = node.advertise(f"/{model}/command/motor_speed", Actuators)
    link = Link(port, lambda values: pub.publish(Actuators(velocity=values)))
    sensors = Sensors(link.codec)
    inbox = queue.Queue(maxsize=32)
    overflow = False

    def subscribe(kind, cls, topic):
        def callback(msg):
            nonlocal overflow
            try:
                inbox.put_nowait((kind, msg, time.monotonic()))
            except queue.Full:
                overflow = True
        prefix = f"/world/{world}/model/{model}/link/base_link/sensor/"
        if not node.subscribe(cls, prefix + topic, callback):
            raise RuntimeError("subscription failed: " + topic)

    subscribe("imu", IMU, "imu_sensor/imu")
    subscribe("mag", Magnetometer, "magnetometer_sensor/magnetometer")
    subscribe("baro", FluidPressure, "air_pressure_sensor/air_pressure")
    subscribe("gps", NavSat, "navsat_sensor/navsat")
    print("Waiting for disarmed PX4 HITL on", port.port)
    begin = report = time.monotonic()
    ready = None
    try:
        while True:
            now = time.monotonic()
            link.tick(now)
            if not link.confirmed:
                if now - begin > 18:
                    raise RuntimeError(f"missing disarmed KTY_HITL status or parameters: {list(link.pending)}")
            elif not ready:
                ready = now
                print("HITL 1001 confirmed. KTY running; waiting for X500 measurements, not flight readiness.")
            if overflow:
                raise RuntimeError("sensor backlog")
            try:
                kind, msg, arrival = inbox.get(timeout=.001)
            except queue.Empty:
                pass
            else:
                if ready and arrival >= ready:
                    if time.monotonic() - arrival > .008:
                        raise RuntimeError("stale sensor backlog")
                    sensors.accept(kind, msg, arrival)
            if ready and now - ready > 8:
                for key, age in (("imu", .1), ("baro", .5), ("mag", .5), ("gps", 1.)):
                    if now - sensors.fresh.get(key, 0.) > age:
                        raise RuntimeError("missing Gazebo measurement: " + key)
            if now - report > 2:
                print(f"IMU {sensors.sent/(now-report):.1f} Hz, HIL outputs {link.motor_count/(now-report):.1f} Hz",
                      "waiting:" + ",".join(link.pending))
                if link.diag:
                    d = link.diag
                    print(f"KTY status={d[0]:g} ESO={d[1]:g} dt_us={d[2]:g} timing_errors={d[10]:g} "
                          f"queue_gaps={d[14]:g} setpoints={d[19]:g} revocations={d[20]:g}")
                sensors.sent = link.motor_count = 0
                report = now
    finally:
        for _ in range(3):
            link.zero()
            time.sleep(.01)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    with serial.Serial(sys.argv[1], 921600, timeout=0, write_timeout=.05, exclusive=True) as usb:
        run(usb, sys.argv[2], sys.argv[3])
