"""Offline wire checks. No simulator, autopilot or physical serial port."""
import os
import select
import struct
import time
from contextlib import ExitStack, redirect_stdout
from io import StringIO
from unittest.mock import patch

import bridge as b


def expect_error(action):
    try:
        action()
    except RuntimeError:
        return
    raise AssertionError("expected rejection")


def test_backlog(link):
    box = b.SensorInbox()
    forwarded = []

    class Sink:
        mag = baro = 1

        def accept(self, kind, msg, arrival):
            forwarded.append(msg)

    def imu(millis):
        sample = b.IMU()
        sample.header.stamp.nsec = millis * 1000000
        return sample

    sink = Sink()
    with patch.object(b.time, "monotonic", return_value=1.04) as clock:
        for i in range(100):
            box.put("imu", imu(i))
        assert not box.items and not box.lost
        box.enable()
        for i in range(50):
            box.put("imu", imu(i))
        box.pump(link, sink)
        assert not forwarded and box.resyncs == 1 and box.dropped == 50
        assert sink.mag is None and sink.baro is None
        box.put("mag", 50)
        clock.return_value = 1.049
        box.pump(link, sink)
        assert not forwarded and box.resyncs == 2 and box.dropped == 51
        box.put("imu", imu(48))
        box.pump(link, sink)
        clock.return_value = 1.053
        box.put("imu", imu(52))
        box.pump(link, sink)
        assert len(forwarded) == 1 and b.timestamp(forwarded.pop()) == 52000
        clock.return_value = 1.153
        box.put("imu", imu(56))
        box.pump(link, sink)
        assert not forwarded and box.resyncs == 3
        for i in range(60, 100, 4):
            box.put("imu", imu(i))
            box.pump(link, sink)
        assert not forwarded
        clock.return_value = 1.157
        box.put("imu", imu(100))
        box.pump(link, sink)
        assert b.timestamp(forwarded.pop()) == 100000
        for i in range(51, 55):
            box.put("mag", i)
        box.pump(link, sink)
        assert forwarded == list(range(51, 55))
        box.put("imu", imu(104))
        clock.return_value = 2.6
        expect_error(lambda: box.pump(link, sink))  # no recent disarmed heartbeat
        clock.return_value = 1.167
        link.ever_armed = True
        expect_error(lambda: box.pump(link, sink))
        for i in range(50):
            box.put("imu", imu(i))
        expect_error(lambda: box.pump(link, sink))
        assert forwarded == list(range(51, 55))
        link.ever_armed = False
    print("PASS backlog: handshake isolation, 50-frame overflow, stale discard, fresh restart, armed/stale-link stop")


def test():
    d = [0.] * 58
    assert b.timing_detail(d) == "paired_diag=unavailable"
    d[35:37] = [1., 1.]
    d[11] = 4000.
    assert b.timing_detail(d) == "accel_dt_us=4000 same_end=1 deadline=0"
    d[25:35] = [8., 4., 121., 413909., 121., 408016., 121., 413879., 3603., 5863.]
    detail = b.timing_detail(d)
    assert "kind=deadline reject_us=121413909 gyro_end=121408016 accel_end=121413879" in detail
    assert "gyro_dt=3603 accel_dt=5863" in detail
    print("PASS paired IMU first-rejection timestamp reconstruction")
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

        def read(count=1):
            # A PTY is a byte stream. Exercise fragmented MAVLink frames
            # without extending the overall timeout for a missing message.
            deadline = time.monotonic() + 1.
            messages = []
            while len(messages) < count:
                remaining = deadline - time.monotonic()
                assert remaining > 0 and select.select([master], [], [], remaining)[0]
                chunk = os.read(master, 13)
                assert chunk
                messages.extend(remote.parse_buffer(chunk) or [])
            return messages

        def heartbeat(mode):
            remote.heartbeat_send(2, b.mav.MAV_AUTOPILOT_PX4, mode, 0, 3)
            tick(1.)

        def param(name, value):
            raw = struct.unpack("<f", struct.pack("<i", value))[0]
            remote.param_value_send(name.encode(), raw, b.mav.MAV_PARAM_TYPE_INT32, 10, 0)
            tick(1.01)

        remote.debug_float_array_send(1, b"KTY_HITL", 743, [0.]*22+[2.]+[0.]*35)
        expect_error(lambda: tick(.98))  # explicit failure before heartbeat
        expect_error(lambda: heartbeat(0))
        expect_error(lambda: heartbeat(b.HIL | b.ARMED))
        heartbeat(b.HIL)
        remote.debug_float_array_send(0, b"KTY_HITL", 743, [0.]*22+[2.]+[0.]*35)
        expect_error(lambda: tick(1.005))  # zero time cannot hide a failure
        expect_error(lambda: param("SYS_HITL", 2))
        assert read()[0].param_id == "SYS_HITL"
        expect_error(lambda: param("SYS_AUTOSTART", 1003 if b.MODEL == "gz_x500" else 1001))
        expect_error(lambda: param("HIL_ACT_FUNC2", 103))
        expect_error(lambda: param("CA_ROTOR_COUNT", 6))
        for mask in (1, 2, 4, 8, 17, 0xffff):
            expect_error(lambda: param("HIL_ACT_REV", mask))
        for mask in (16, 0xfff0):
            param("HIL_ACT_REV", mask)
        print("PASS only the four consumed HIL_ACT_REV bits affect model matching")
        assert not link.confirmed
        print("PASS rejects mismatched airframe, rotor count and motor mapping:", b.MODEL)
        for key, value in b.EXPECTED.items():
            param(key, value)
        assert not link.pending and link.confirmed and link.diag_missing and link.diag is None
        # Explicit incompatibility and configuration errors are not missing telemetry.
        remote.debug_float_array_send(1, b"KTY_HITL", 743, [0.]*22+[2.]+[0.]*35)
        expect_error(lambda: tick(1.022))
        remote.debug_float_array_send(1, b"KTY_HITL", 743, [0.]*21+[1.]+[0.]*36)
        expect_error(lambda: tick(1.025))
        remote.debug_float_array_send(2, b"KTY_HITL", 743, [0.]*21+[1., 2.]+[0.]*35)
        tick(1.03)
        assert link.confirmed and not link.diag_missing and link.diag is not None
        test_backlog(link)
        remote.hil_actuator_controls_send(9, [0.]*16, b.HIL | b.ARMED, 0)
        tick(1.04)
        assert link.ever_armed and not link.armed_since
        # Even all-zero armed controls establish a running stream before
        # the next heartbeat. Repeated stamps must not extend its deadline.
        remote.hil_actuator_controls_send(9, [1.]*16, b.HIL | b.ARMED, 0)
        tick(1.10)
        assert link.last_motor == 1.04 and out[-1] == [0.]*4
        link.tick(link.last_motor + .1)
        expect_error(lambda: link.tick(link.last_motor + .100001))
        assert out[-1] == [0.]*4
        heartbeat(b.HIL | b.ARMED)
        expect_error(lambda: link.tick(2.01))
        heartbeat(b.HIL)
        assert link.ever_armed
        for i, (mode, u, expected) in enumerate([
            (b.HIL, .5, [0]*4), (b.ARMED, .5, [0]*4),
            (b.ARMED | b.HIL, float("nan"), [0]*4),
            (b.ARMED | b.HIL, .5, [0., 500., 1000., 250.])
        ]):
            remote.hil_actuator_controls_send(10+i, [0., u, 1., .25]+[0.]*12, mode, 0)
            tick(1.05)
            assert out[-1] == expected
        for stamp, u, speed in [(20, 0., 0.), (21, .15, 150.)]:
            remote.hil_actuator_controls_send(stamp, [u]*4+[0.]*12, b.HIL | b.ARMED, 0)
            tick(1.05)
            assert all(abs(x-speed) < .001 for x in out[-1])
        link.tick(link.last_motor + .1)
        assert link.active
        expect_error(lambda: link.tick(link.last_motor + .100001))
        assert out[-1] == [0.]*4
        link.tick(link.last_heartbeat + 3.)
        expect_error(lambda: link.tick(link.last_heartbeat + 3.000001))
        remote.heartbeat_send(2, b.mav.MAV_AUTOPILOT_PX4, b.HIL, 0, 3)
        tick(4.)
        link.tick(link.last_kty + 4.)
        assert not link.diag_missing
        link.tick(link.last_kty + 4.000001)
        assert link.diag_missing and link.diag is None and link.confirmed
        remote.debug_float_array_send(2, b"KTY_HITL", 743, [0.]*21+[1., 2.]+[0.]*35)
        tick(5.04)
        assert link.diag_missing  # duplicate cannot renew diagnostic validity
        remote.debug_float_array_send(3, b"KTY_HITL", 743, [0.]*21+[1., 2.]+[0.]*35)
        tick(5.05)
        assert not link.diag_missing and link.diag is not None
        remote.heartbeat_send(2, b.mav.MAV_AUTOPILOT_PX4, b.HIL, 0, 3)
        tick(6.9)
        remote.debug_float_array_send(4, b"KTY_HITL", 743, [0.]*21+[1., 2.]+[0.]*35)
        warnings = StringIO()
        with redirect_stdout(warnings):
            tick(9.06)  # first late poll already contains the restored diagnostic
        text = warnings.getvalue()
        assert text.count("WARNING KTY_HITL") == 1 and text.index("WARNING") < text.index("restored")
        assert not link.diag_missing and link.diag_stamp == 4
        print("PASS explicit pre-heartbeat and zero-stamp errors; late poll warns before recovery")
        other = b.mav.MAVLink(peer, srcSystem=32, srcComponent=1)
        other.heartbeat_send(2, b.mav.MAV_AUTOPILOT_PX4, b.HIL, 0, 3)
        expect_error(lambda: tick(9.07))
        isolated = b.Link(port, out.append)
        isolated.tick(5.07)
        remote.debug_float_array_send(5, b"KTY_HITL", 743, [0.]*21+[1., 2.]+[0.]*35)
        assert select.select([port], [], [], 1)[0]
        isolated.tick(5.071)
        assert not isolated.confirmed and not isolated.system
        other.heartbeat_send(2, b.mav.MAV_AUTOPILOT_PX4, b.HIL, 0, 3)
        assert select.select([port], [], [], 1)[0]
        expect_error(lambda: isolated.tick(5.072))  # cannot combine an early diagnostic with another FC
        isolated = b.Link(port, out.append)
        other.hil_actuator_controls_send(1, [0.]*16, b.HIL | b.ARMED, 0)
        assert select.select([port], [], [], 1)[0]
        expect_error(lambda: isolated.tick(5.08))
        isolated = b.Link(port, out.append)
        other.heartbeat_send(2, b.mav.MAV_AUTOPILOT_PX4, b.HIL, 0, 3)
        assert select.select([port], [], [], 1)[0]
        isolated.tick(5.09)
        assert isolated.system == 32 and not isolated.confirmed
        print("PASS diagnostic absent, invalid, 4s gap, duplicate, restore; second source, alternate ID, armed output first")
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
        full, pos, short = read(3)
        assert full.get_type() == "HIL_SENSOR" and full.fields_updated == 0x1bff
        assert abs(full.zacc + 9.81) < 1e-5 and full.ygyro == -.125
        assert (full.xmag, full.ymag, full.zmag, full.abs_pressure) == (.125, -.25, -.5, 1013.25)
        assert pos.get_type() == "HIL_GPS" and pos.get_srcSystem() == b.SOURCE
        assert pos.get_srcComponent() == b.COMPONENT and full.get_srcComponent() == b.COMPONENT
        assert abs(pos.lat-470000000) < 10 and abs(pos.lon-80000000) < 10
        assert abs(pos.vn-300) < 10 and abs(pos.ve-400) < 10 and abs(pos.vd+100) < 10
        assert short.fields_updated == 0x3f and short.time_usec-full.time_usec == 4000
        for key in ("imu", "baro", "mag", "gps"):
            sensors.fresh = dict.fromkeys(("imu", "baro", "mag", "gps"), 10.)
            sensors.fresh[key] = 8.
            sensors.check_streams(10.)
            assert sensors.missing == {key}
            sensors.fresh[key] = 10.
            sensors.check_streams(10.)
            assert not sensors.missing
        for kind, msg in (("mag", mag), ("baro", baro), ("imu", imu)):
            msg.header.stamp.sec = 2
            sensors.accept(kind, msg, 10. if kind != "imu" else 11.)
        assert read()[0].fields_updated == 0x3f
        print("PASS measurement outages warn independently; no expired mag/baro on IMU recovery")
        print("PASS PTY: HIL_SENSOR and HIL_GPS, timestamps, axes, pressure and duplicate filtering")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("disable PYTHONOPTIMIZE for --check")
    test()
