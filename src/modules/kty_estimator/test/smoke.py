"""Native Gazebo only. No arming, truth feedback or reference estimator."""
import math
import os
import pathlib
import re
import tempfile
import time

import pexpect

build = pathlib.Path(__file__).resolve().parents[4] / 'build/px4_sitl_default'
topics = ('vehicle_attitude', 'vehicle_local_position', 'vehicle_global_position',
          'vehicle_odometry', 'estimator_sensor_bias', 'estimator_selector_status',
          'estimator_status', 'estimator_status_flags')

with tempfile.TemporaryDirectory() as d, open('smoke.log', 'w') as log:
    (pathlib.Path(d) / 'gz_env.sh').symlink_to(build / 'rootfs/gz_env.sh')
    env = dict(os.environ, PX4_SIM_MODEL='gz_x500', HEADLESS='1',
               PX4_GZ_WORLD='default', GZ_PARTITION=f'kty_{os.getpid()}')
    c = pexpect.spawn(str(build / 'bin/px4'), ['-i', '7', str(build / 'etc')],
                      env=env, cwd=d, encoding='utf8', codec_errors='replace', timeout=65)
    c.logfile_read = log

    def cmd(s):
        c.sendline(s)
        c.expect_exact(s + '\r')
        c.expect_exact('pxh> ')
        return re.sub(r'\x1b\[[0-9;]*[A-Za-z]', '', c.before).strip()

    try:
        c.expect_exact('pxh> ')
        assert cmd('param show -q SENS_EN_MAGSIM') == '0'
        assert cmd('param show -q SENS_IMU_MODE') == '1'
        assert 'not running' in cmd('kty_estimator status').lower()
        for i in range(2):
            cmd('kty_estimator start -d' if i == 0 else 'kty_estimator start')
            if i == 0:
                time.sleep(9)
                trace = cmd('listener vehicle_attitude_groundtruth -r 50 -n 1200')
                seed = re.search(r'tilt seed (\d+) ([-.0-9 ]+)', trace)
                assert seed, 'no tilt seed within truth window'
                stamp = int(seed[1])
                # The shell may insert complete module lines inside a listener record.
                truth_trace = re.sub(r'INFO  \[kty_estimator\] [^\r\n]*\r*\n', '', trace)
                samples = [(int(t), q) for t, q in re.findall(
                    r'timestamp_sample: (\d+)[^\n]*\s+q: \[([0-9eE+., -]+)\]', truth_trace)]
                assert len(samples) == 1200
                gates = [(float(a), float(b), int(c)) for a, b, c in re.findall(
                    r'pure acc score (\S+) weight (\S+) latch ([01])', trace)]
                assert gates and gates[0][0] <= 0 and gates[0][1:] == (0.5, 0), gates
                assert any(a > 0 and c for a, _, c in gates), gates
                for score, weight, latch in gates:
                    assert math.isfinite(score)
                    assert weight == (score if score > 0 else 0 if latch else 0.5)
                mag = re.findall(r'mag track (\d+) (\S+) (\S+) (\S+)', trace)
                assert len(mag) >= 2 and all(int(b[0]) > int(a[0]) for a, b in zip(mag, mag[1:])), mag
                assert all(0.1 < math.hypot(*map(float, row[1:])) < 1.5 for row in mag), mag
                scores = [(float(a), float(b)) for a, b in re.findall(r'mag score (\S+) span (\S+)', trace)]
                assert len(scores) == len(mag) and all(math.isfinite(a) and a <= 1 and 0 <= b <= 20 for a, b in scores)
                assert scores[-1][1] < scores[0][1] and scores[0][0] < 0, scores
                motion = re.findall(r'init (\d+) heading pending motion (\S+) (\S+)', trace)
                assert len(motion) == len(gates)
                for phase, low, high in motion:
                    assert phase == '20000' and math.isfinite(float(low)) and math.isfinite(float(high))
                    assert float(low) <= float(high)
                bias = re.findall(r'ground bias (\S+) (\S+) (\S+) change (\S+)', trace)
                assert len(bias) == len(gates)
                assert all(math.isfinite(float(x)) for row in bias for x in row)
                assert any(float(row[3]) > 0 for row in bias), bias
                assert any(float(x) != 0 for row in bias for x in row[:3]), bias
                tracks = re.findall(r'tilt track (\d+) ([-.0-9 ]+)', trace)
                assert len(tracks) == len(gates)
                history = re.findall(r'gyro history (\d+) (\d+) dt (\d+) norm (\S+)', trace)
                assert len(history) == len(tracks) and history
                ages = []
                for (now, past, dt, norm), (ts, _) in zip(history, tracks):
                    age = int(now) - int(past)
                    assert now == ts and 0 < int(dt) and abs(float(norm) - 1.) < 1e-5
                    # X500 smoke timing check only, not a general receiver delay bound.
                    assert abs(age - 100000) <= 3 * int(dt), (age, dt)
                    ages.append(age)
                print(f'Gyro history: {len(ages)} probes, age {min(ages)}..{max(ages)} us')

                def down(q):
                    w, x, y, z = map(float, q.replace(',', ' ').split())
                    n = w*w + x*x + y*y + z*z
                    assert abs(n - 1) < 0.001
                    return (2*(x*z-w*y)/n, 2*(y*z+w*x)/n, 1-2*(x*x+y*y)/n)

                seeds = re.findall(r'mag seed (\d+) (\S+) health (-?\d+)', trace)
                assert len(seeds) == 1 and seeds[0][2] == '50' and math.isfinite(float(seeds[0][1])), seeds
                assert re.findall(r'heading scan (\d+) initial (-?\d+)', trace) == [(seeds[0][0], '0')]
                magnetic = re.findall(r'mag attitude (\d+) ([-.0-9e+ ]+)', trace)
                assert len(magnetic) == len(tracks) and magnetic

                def yaw(q):
                    w, x, y, z = map(float, q.replace(',', ' ').split())
                    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))

                states = re.findall(r'mag selected ([01]) yaw (\S+) offset (\S+)', trace)
                assert len(states) == len(scores) == len(tracks)
                assert states[0][0] == '0' and any(s == '1' for s, _, _ in states)
                for (s, angle, offset), (score, _) in zip(states, scores):
                    assert math.isfinite(float(offset)) and math.isfinite(float(angle))
                    if s == '1':
                        assert score > 0
                    else:
                        assert score <= 0.4
                assert abs(math.remainder(float(states[0][1])-float(seeds[0][1]), 2*math.pi)) < 1e-6
                offsets = []
                for (ts, q), (tm, qm), (_, angle, _) in zip(tracks, magnetic, states):
                    assert ts == tm and math.dist(down(q), down(qm)) < 1e-5
                    assert abs(math.remainder(yaw(qm)-yaw(q)-float(angle), 2*math.pi)) < 1e-5
                    t, truth = min(samples, key=lambda item: abs(item[0] - int(tm)))
                    assert abs(t - int(tm)) <= 25000
                    offsets.append(math.degrees(math.remainder(yaw(qm)-yaw(truth), 2*math.pi)))
                print(f'Magnetic minus Gazebo yaw (deg, no declination): {min(offsets):.5f}..{max(offsets):.5f}')
                errors = []
                for timestamp, estimate in [(stamp, seed[2]), *tracks]:
                    t, truth = min(samples, key=lambda item: abs(item[0] - int(timestamp)))
                    assert abs(t - int(timestamp)) <= 25000, (timestamp, t)
                    dot = sum(a*b for a, b in zip(down(estimate), down(truth)))
                    errors.append(math.degrees(math.acos(max(-1., min(1., dot)))))
                print(f'Static tilt: {len(errors)} samples, max {max(errors):.5f} deg; gates {gates}')
                assert max(errors) < 2., errors  # static smoke check, not a flight accuracy bound
            else:
                time.sleep(2)
            status = cmd('kty_estimator status')
            assert ("gyro history: enabled" if i == 0 else "gyro history: off") in status, status
            assert "TD4 base 0.500" in status, status
            nominal = int(re.search(r"nominal TD4: (\d+)", status)[1])
            assert (nominal > 0) == (i == 0), status
            assert int(re.search(r'accepted: (\d+)', status)[1]) > 0, status
            assert 'timestamp_sample:' in cmd('listener vehicle_attitude_groundtruth')
            for topic in topics:
                assert 'never published' in cmd('listener ' + topic), topic
            cmd('kty_estimator stop')
            assert 'not running' in cmd('kty_estimator status').lower()
        c.sendline('shutdown')
        c.expect_exact('Exiting NOW.')
        # A Gazebo child may retain the PTY after PX4 exits. Wait on PX4 itself.
        c.wait()
        c.close()
        assert c.exitstatus == 0, c.exitstatus
        print('PASS: two isolated KTY cycles; Gazebo truth available externally')
    finally:
        if c.isalive():
            c.terminate(force=True)
