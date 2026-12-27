"""Gazebo Harmonic measurements <-> PX4 HIL over a serial link."""
import math
import os
from collections import deque
from threading import Condition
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
SOURCE = int(os.environ.get("KTY_HITL_SYSID", "242"))
COMPONENT = int(os.environ.get("KTY_HITL_COMPID", mav.MAV_COMP_ID_PERIPHERAL))
BAUD = int(os.environ.get("KTY_HITL_BAUD", "921600"))
if not (1 <= SOURCE <= 255 and 1 <= COMPONENT <= 255 and BAUD > 0):
    raise ValueError("invalid MAVLink source identity or serial rate")
# Profiles use the same four 1000 rad/s motors and native base_link sensors.
# The optional LW20 is payload, not another estimator input.
AIRFRAMES = {"gz_x500": 1001, "gz_x500_lidar_down": 1003}
MODEL = os.environ.get("PX4_SIM_MODEL") or "gz_x500"
if MODEL not in AIRFRAMES:
    raise ValueError("No HITL adapter for " + MODEL)
EXPECTED = {"SYS_HITL": 1, "SYS_AUTOSTART": AIRFRAMES[MODEL], "IMU_INTEG_RATE": 250,
            "IMU_GYRO_RATEMAX": 250, "HIL_ACT_REV": 0, "CA_ROTOR_COUNT": 4,
            **{f"HIL_ACT_FUNC{i}": 100+i for i in range(1, 5)}}


def integer(param):
    # PX4 transports integer params as raw bytes in a MAVLink float slot.
    if param.param_type != mav.MAV_PARAM_TYPE_INT32:
        raise ValueError("Expected integer: " + param.param_id)
    return struct.unpack("<i", struct.pack("<f", param.param_value))[0]


def timing_detail(d):
    if d[36] != 1.:
        return "paired_diag=unavailable"
    text = f"accel_dt_us={d[11]:g} same_end={d[35]:g} deadline={d[18]:g}"
    if not d[25]:
        return text
    kinds = {0: "other", 1: "input", 2: "continuity", 3: "coverage", 4: "deadline", 5: "queue"}
    def us(i):
        return int(d[i]) * 1000000 + int(d[i+1])
    return (f"{text} kind={kinds.get(d[26], 'unknown')} reject_us={us(27)} "
            f"gyro_end={us(29)} accel_end={us(31)} gyro_dt={d[33]:g} accel_dt={d[34]:g}")


def speeds(msg):
    u = msg.controls[:4]
    if (msg.mode & (HIL | ARMED)) != HIL | ARMED or len(u) != 4 or not all(0 <= x <= 1 for x in u):
        return [0.] * 4
    # 4001_gz_x500: non-reversible normalized motor command -> rad/s.
    return [1000. * x for x in u]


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
        self.missing = set()

    def check_streams(self, now):
        for key, age in (("imu", .1), ("baro", .5), ("mag", .5), ("gps", 1.)):
            if key not in self.fresh or now > self.fresh[key] + age:
                if key not in self.missing:
                    print("WARNING missing Gazebo measurement:", key)
                    self.missing.add(key)
            elif key in self.missing:
                self.missing.remove(key)
                print("Gazebo measurement restored:", key)

    def accept(self, kind, msg, now):
        stamp = timestamp(msg)
        if stamp <= self.stamps.get(kind, 0):
            return
        self.stamps[kind] = stamp
        if kind == "mag":
            b = msg.field_tesla
            # Same Harmonic handedness and units as GZBridge::magnetometerCallback.
            self.mag = (b.x, -b.y, -b.z)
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
            # Do not attach cached, expired measurements to a resumed IMU.
            if self.mag is not None and now > self.fresh["mag"] + .5:
                self.mag = None
            if self.baro is not None and now > self.fresh["baro"] + .5:
                self.baro = None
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
        self.codec = mav.MAVLink(port, srcSystem=SOURCE, srcComponent=COMPONENT)
        self.codec.robust_parsing = True
        self.system = None
        self.pending = dict(EXPECTED)
        self.last_heartbeat = self.last_motor = self.last_stamp = 0
        self.motor_count = 0
        self.active = False
        self.requested = 0
        self.last_kty = self.armed_since = self.diag_stamp = 0
        self.diag = None
        self.diag_missing = False
        self.diag_source = None
        self.ever_armed = False

    @property
    def confirmed(self):
        return bool(self.system and not self.pending)

    def zero(self):
        self.publish([0.] * 4)
        self.active = False

    def receive(self, msg, now):
        if msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
            return
        source = msg.get_srcSystem()
        if (self.system and self.system != source) or (self.diag_source is not None and self.diag_source != source):
            raise RuntimeError("multiple autopilots on link")
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if not source or msg.autopilot != mav.MAV_AUTOPILOT_PX4 or not msg.base_mode & HIL:
                raise RuntimeError("not a PX4 HIL board")
            if not self.confirmed and msg.base_mode & ARMED:
                raise RuntimeError("disarm before connecting")
            self.ever_armed |= bool(msg.base_mode & ARMED)
            self.system, self.last_heartbeat = source, now
            if not msg.base_mode & ARMED:
                self.armed_since = 0
                self.zero()
            elif not self.armed_since:
                self.armed_since = now
        elif kind == "DEBUG_FLOAT_ARRAY" and msg.name == "KTY_HITL" and msg.array_id == 743:
            # Configuration errors are explicit even before the first heartbeat
            # or with a missing timestamp. This cannot confirm a handshake.
            if msg.data[22] != 2.:
                raise RuntimeError("Update KTY HITL firmware: virtual motor range v2 required")
            if msg.data[21] != 1.:
                raise RuntimeError("KTY HITL configuration invalid")
            self.diag_source = source
            if msg.time_usec <= self.diag_stamp:
                return
            self.last_kty, self.diag_stamp, self.diag = now, msg.time_usec, msg.data
        elif self.system and kind == "PARAM_VALUE" and msg.param_id in EXPECTED:
            value = integer(msg)
            if msg.param_id == "HIL_ACT_REV":
                value &= 0xF  # Only the four motor slots are consumed by speeds().
            if value != EXPECTED[msg.param_id]:
                raise RuntimeError("HITL profile mismatch for " + MODEL + ": " + msg.param_id)
            self.pending.pop(msg.param_id, None)
        elif kind == "HIL_ACTUATOR_CONTROLS":
            self.ever_armed |= bool(msg.mode & ARMED)
            if not self.confirmed:
                if self.ever_armed:
                    raise RuntimeError("disarm before connecting")
                return
            if msg.time_usec <= self.last_stamp:
                return
            self.last_stamp = msg.time_usec
            self.last_motor = now
            self.motor_count += 1
            output = speeds(msg)
            # A zero command is still a frame in an armed stream.
            self.active = bool(msg.mode & ARMED)
            self.publish(output)

    def tick(self, now):
        if self.system and now - self.last_heartbeat > 3:
            raise RuntimeError("PX4 heartbeat lost")
        if self.armed_since and now - self.armed_since > 1 and self.last_motor < self.armed_since:
            raise RuntimeError("no HIL actuator frame after arming")
        if (self.active or (self.armed_since and self.last_motor >= self.armed_since)) and now > self.last_motor + .1:
            self.zero()
            raise RuntimeError("HIL output stream lost")
        if self.system and self.pending and now >= self.requested:
            self.codec.param_request_read_send(self.system, 1, next(iter(self.pending)).encode(), -1)
            self.requested = now + .1
        # A fresh packet waiting in the port must not erase the preceding gap.
        if self.last_kty:
            self.check_diagnostic(now)
        if self.port.in_waiting:
            for msg in self.codec.parse_buffer(self.port.read(self.port.in_waiting)) or ():
                self.receive(msg, now)
        self.check_diagnostic(now)

    def check_diagnostic(self, now):
        if self.confirmed:
            missing = not self.last_kty or now > self.last_kty + 4
            if missing != self.diag_missing:
                self.diag_missing = missing
                if missing:
                    self.diag = None
                    print("WARNING KTY_HITL diagnostic unavailable; controller status unknown")
                else:
                    print("KTY_HITL diagnostic restored")


class SensorInbox:
    """Bounded callback queue. No handshake history and no stale replay to serial."""
    def __init__(self):
        self.cv = Condition()
        self.items = deque()
        self.start = None
        self.last_imu = None
        self.resyncing = False
        self.lost = self.dropped = self.resyncs = self.peak = 0

    def enable(self):
        with self.cv:
            self.start = time.monotonic()

    def put(self, kind, msg):
        arrival = time.monotonic()
        with self.cv:
            if self.start is None or arrival < self.start:
                return
            if len(self.items) >= 32:
                self.lost += 1
                return
            self.items.append((kind, msg, arrival))
            self.peak = max(self.peak, len(self.items))
            self.cv.notify()

    def pump(self, link, sensors):
        # Service a burst before polling the same serial descriptor again.
        # Keep each pass bounded and never hold the callback lock during I/O.
        for i in range(8):
            with self.cv:
                if not self.items and not i:
                    self.cv.wait(.001)
                if not self.items:
                    return
                kind, msg, arrival = self.items[0]
                now = time.monotonic()
                age = now - arrival
                # A stopped process can receive a burst from Transport whose
                # callbacks all appear new. Compare intervals, not clock origins.
                slip = 0.
                if kind == "imu":
                    stamp = timestamp(msg)
                    if self.last_imu:
                        prev_stamp, prev_arrival = self.last_imu
                        elapsed = arrival - prev_arrival
                        slip = elapsed - (stamp - prev_stamp) * 1e-6
                        if self.resyncing and elapsed >= .002 and stamp > prev_stamp:
                            self.resyncing = False
                            slip = 0.
                    self.last_imu = stamp, arrival
                if self.resyncing and not link.ever_armed and not self.lost and age <= .008:
                    self.items.popleft()
                    self.dropped += 1
                    continue
                if not self.lost and age <= .008 and abs(slip) <= .008 and not self.resyncing:
                    self.items.popleft()
                    fault = None
                else:
                    count = len(self.items) + self.lost
                    fault = f"sensor backlog: {count} samples, oldest={age*1000:.1f}ms, overflow={self.lost}, slip={slip*1000:.1f}ms"
                    if (link.ever_armed or link.armed_since or link.active or not link.confirmed
                            or not 0 <= now - link.last_heartbeat <= 1.5):
                        raise RuntimeError(fault)
                    # Disarmed startup only. Drop the entire old generation, including
                    # callbacks that are still waiting for this lock.
                    # Resume only after a new, spaced IMU pair, not an
                    # immediate replay of the next queued packet.
                    self.resyncing = True
                    self.last_imu = None
                    self.items.clear()
                    self.lost = 0
                    self.start = now
                    self.dropped += count
                    self.resyncs += 1
            if fault:
                sensors.mag = sensors.baro = None
                if self.resyncs == 1:
                    print("Disarmed resync; discarded", fault)
                return
            sensors.accept(kind, msg, arrival)


def run(port, world, model):
    if model != MODEL[3:] + "_0":
        raise ValueError("Spawned model does not match the HITL adapter")
    node = gz.Node()
    pub = node.advertise(f"/{model}/command/motor_speed", Actuators)
    link = Link(port, lambda values: pub.publish(Actuators(velocity=values)))
    sensors = Sensors(link.codec)
    inbox = SensorInbox()

    def subscribe(kind, cls, topic):
        def callback(msg):
            inbox.put(kind, msg)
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
                    raise RuntimeError(f"missing disarmed PX4 HIL heartbeat or parameters: {list(link.pending)}")
            elif not ready:
                ready = now
                print(f"HITL {AIRFRAMES[MODEL]} confirmed. Waiting for {MODEL} measurements; controller readiness not established.")
                inbox.enable()
            inbox.pump(link, sensors)
            now = time.monotonic()
            if ready and (link.ever_armed or now - ready > 8):
                sensors.check_streams(now)
            if now - report > 2:
                print(f"IMU {sensors.sent/(now-report):.1f} Hz, HIL outputs {link.motor_count/(now-report):.1f} Hz",
                      f"queue_peak={inbox.peak} resyncs={inbox.resyncs} dropped={inbox.dropped}",
                      "waiting:" + ",".join(link.pending))
                inbox.peak = 0
                if link.confirmed and link.diag:
                    d = link.diag
                    state = (f"px4_enabled={d[23]:g} publishing={d[24]:g} clears={d[20]:g}" if d[37] == 1.
                             else f"legacy_ready={d[23]:g} legacy_session={d[24]:g} revocations={d[20]:g}")
                    print(f"KTY status={d[0]:g} ESO={d[1]:g} dt_us={d[2]:g} timing_errors={d[10]:g} "
                          f"queue_gaps={d[14]:g} setpoints={d[19]:g} {state} "
                          f"first_reject={d[25]:g} {timing_detail(d)}")
                sensors.sent = link.motor_count = 0
                report = now
    finally:
        for _ in range(3):
            link.zero()
            time.sleep(.01)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    with serial.Serial(sys.argv[1], BAUD, timeout=0, write_timeout=.05, exclusive=True) as port:
        run(port, sys.argv[2], sys.argv[3])
