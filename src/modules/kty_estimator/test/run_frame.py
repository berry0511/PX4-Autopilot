import json,subprocess,shlex,pathlib
p=pathlib.Path.cwd()
r=pathlib.Path(__file__).resolve().parents[4]
b=r/'build/px4_sitl_default'
cmd=next(x['command'] for x in json.load(open(b/'compile_commands.json')) if x['file'].endswith('/KtyEstimator.cpp'))
args=shlex.split(cmd)
args=args[:args.index('-o')]
def run(a):subprocess.run(a,check=True,cwd=b)
run(args+['-fsyntax-only',str(r/'src/modules/kty_estimator/KtyEstimator.cpp')])
run(args+['-UNDEBUG','-I'+str(r/'src/modules/kty_estimator'),str(pathlib.Path(__file__).resolve().with_name('frame.cpp')),'-o',str(p/'kty_frame_test')])
run([str(p/'kty_frame_test')])
