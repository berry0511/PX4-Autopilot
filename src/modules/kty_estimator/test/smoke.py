import pathlib,os,tempfile,pexpect,re,time
b=pathlib.Path(__file__).resolve().parents[4]/'build/px4_sitl_default'
with tempfile.TemporaryDirectory() as d,open('smoke.log','w') as log:
 if os.getenv("PX4_SIM_MODEL") == "gz_x500":
  (pathlib.Path(d)/"gz_env.sh").symlink_to(b/"rootfs/gz_env.sh")
  os.environ.setdefault("PX4_GZ_WORLD","default")
 c=pexpect.spawn(str(b/'bin/px4'),['-i','7',str(b/'etc')],env=dict(os.environ,PX4_SIM_MODEL=os.getenv('PX4_SIM_MODEL','sihsim_quadx')),cwd=d,encoding='utf8',codec_errors='replace',timeout=25)
 c.logfile_read=log
 def cmd(s):
  c.sendline(s)
  c.expect_exact(s+"\r")
  c.expect_exact('pxh> ')
  return re.sub(r'\x1b\[[0-9;]*[A-Za-z]','',c.before)
 try:
  c.expect_exact('pxh> ')
  assert 'not running' in cmd('kty_estimator status').lower()
  for i in range(2):
   cmd('kty_estimator start')
   time.sleep(4)
   status=cmd('kty_estimator status')
   assert int(re.search(r'accepted: (\d+)',status)[1])>0,status
   assert 'timestamp_sample:' in cmd('listener vehicle_attitude')
   cmd('kty_estimator stop')
   assert 'not running' in cmd('kty_estimator status').lower()
  assert 'timestamp_sample:' in cmd('listener vehicle_local_position')
  c.sendline('shutdown')
  c.expect(pexpect.EOF)
  c.close()
  assert c.exitstatus==0,c.exitstatus
  print('PASS SITL: manual only, two start/stop cycles, native IMU, standard estimates retained')
 finally:
  if c.isalive():c.terminate(force=True)
