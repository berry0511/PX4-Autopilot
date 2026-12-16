"""Native Gazebo only. No arming, truth feedback or reference estimator."""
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
                      env=env, cwd=d, encoding='utf8', codec_errors='replace', timeout=35)
    c.logfile_read = log

    def cmd(s):
        c.sendline(s)
        c.expect_exact(s + '\r')
        c.expect_exact('pxh> ')
        return re.sub(r'\x1b\[[0-9;]*[A-Za-z]', '', c.before).strip()

    try:
        c.expect_exact('pxh> ')
        assert cmd('param show -q SENS_IMU_MODE') == '1'
        assert 'not running' in cmd('kty_estimator status').lower()
        for i in range(2):
            cmd('kty_estimator start')
            time.sleep(14 if i == 0 else 2)
            status = cmd('kty_estimator status')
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
        c.expect(pexpect.EOF)
        c.close()
        assert c.exitstatus == 0, c.exitstatus
        print('PASS: two isolated KTY cycles; Gazebo truth available externally')
    finally:
        if c.isalive():
            c.terminate(force=True)
