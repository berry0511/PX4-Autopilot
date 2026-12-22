"""Offline wire checks. No simulator, autopilot or physical serial port."""
import os
import select
import struct
import time
from contextlib import ExitStack

import bridge as b


def expect_error(action):
    try:
        action()
    except RuntimeError:
        return
    raise AssertionError("expected rejection")


def test():
    with ExitStack() as stack:
        master, slave = os.openpty()
        stack.callback(os.close, slave)
        peer = stack.enter_context(os.fdopen(master, "wb", buffering=0))
        port = stack.enter_context(b.serial.Serial(os.ttyname(slave), 921600, timeout=0, exclusive=True))
        remote = b.mav.MAVLink(peer, srcSystem=1, srcComponent=1)
        out = []
        link = b.Link(port, out.append)

        def tick(t):
            assert select.select([port], [], [], 1)[0]
            link.tick(t)

        def read():
            assert select.select([master], [], [], 1)[0]
            return remote.parse_buffer(os.read(master, 4096))

        def heartbeat(mode):
            remote.heartbeat_send(2, b.mav.MAV_AUTOPILOT_PX4, mode, 0, 3)
            tick(1.)

        def param(name, value):
            raw = struct.unpack("<f", struct.pack("<i", value))[0]
            remote.param_value_send(name.encode(), raw, b.mav.MAV_PARAM_TYPE_INT32, 10, 0)
            tick(1.01)

        expect_error(lambda: heartbeat(0))
        expect_error(lambda: heartbeat(b.HIL | b.ARMED))
        heartbeat(b.HIL)
        expect_error(lambda: param("SYS_HITL", 2))
        assert read()[0].param_id == "SYS_HITL"
        for key, value in b.EXPECTED.items():
            param(key, value)
        assert not link.pending and not link.confirmed
        remote.debug_float_array_send(1, b"KTY_HITL", 743, [0.]*21+[1.]+[0.]*36)
        tick(1.03)
        assert link.confirmed
        heartbeat(b.HIL | b.ARMED)
        expect_error(lambda: link.tick(2.01))
        heartbeat(b.HIL)
        for i, (mode, u, expected) in enumerate([
            (b.HIL, .5, [0]*4), (b.ARMED, .5, [0]*4),
            (b.ARMED | b.HIL, float("nan"), [0]*4),
            (b.ARMED | b.HIL, .5, [150., 575., 1000., 362.5])
        ]):
            remote.hil_actuator_controls_send(10+i, [0., u, 1., .25]+[0.]*12, mode, 0)
            tick(1.05)
            assert out[-1] == expected
        expect_error(lambda: link.tick(1.16))
        assert out[-1] == [0.]*4
        expect_error(lambda: link.tick(5.))
        print("PASS PTY: HIL-only disarmed handshake, parameters, four motors, invalid input and link loss")

        sensors = b.Sensors(link.codec)
        mag, baro, imu, gps = b.Magnetometer(), b.FluidPressure(), b.IMU(), b.NavSat()
        mag.field_tesla.x, mag.field_tesla.y, mag.field_tesla.z = .125, .25, .5
        baro.pressure = 101325
        imu.linear_acceleration.z, imu.angular_velocity.y = 9.81, .125
        gps.latitude_deg, gps.longitude_deg, gps.altitude = 47., 8., 490.
        gps.velocity_north, gps.velocity_east, gps.velocity_up = 3., 4., 1.
        for kind, msg in [("mag", mag), ("baro", baro), ("imu", imu), ("gps", gps)]:
            msg.header.stamp.sec = 1
            sensors.accept(kind, msg, time.monotonic())
            sensors.accept(kind, msg, time.monotonic())
        imu.header.stamp.nsec = 4000000
        sensors.accept("imu", imu, time.monotonic())
        full, pos, short = read()
        assert full.get_type() == "HIL_SENSOR" and full.fields_updated == 0x1bff
        assert abs(full.zacc + 9.81) < 1e-5 and full.ygyro == -.125
        assert (full.xmag, full.ymag, full.zmag, full.abs_pressure) == (-.25, -.125, .5, 1013.25)
        assert pos.get_type() == "HIL_GPS" and pos.get_srcSystem() == 242
        assert abs(pos.lat-470000000) < 10 and abs(pos.lon-80000000) < 10
        assert abs(pos.vn-300) < 10 and abs(pos.ve-400) < 10 and abs(pos.vd+100) < 10
        assert short.fields_updated == 0x3f and short.time_usec-full.time_usec == 4000
        print("PASS PTY: HIL_SENSOR and HIL_GPS, timestamps, axes, pressure and duplicate filtering")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("disable PYTHONOPTIMIZE for --check")
    test()
