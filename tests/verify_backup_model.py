"""Independent LQR arithmetic, real iteration-limit fallback and linear trials."""
from pathlib import Path
import ctypes as ct
import json
import subprocess
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
units=['Control/LMPC/Src/lmpc.c','Control/LMPC/Src/lmpc_tables.c','Control/LMPC/Src/lmpc_control.c','Control/WheelLeg/Src/lqr_k.c']
def compile_dll(name,extra=()):
 out=ROOT/'build'/name
 subprocess.run(['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-shared','-DLMPC_HOST_TEST',*extra,
  *[str(ROOT/u) for u in units],'-I',str(ROOT/'Control/LMPC/Inc'),'-I',str(ROOT/'Control/WheelLeg/Inc'),'-o',str(out)],check=True)
 lib=ct.CDLL(str(out));p=ct.POINTER(ct.c_float)
 lib.LmpcControl_Update.argtypes=[ct.c_float,p,p,p,ct.c_float,ct.c_uint32,p,ct.c_void_p,ct.c_uint32]
 lib.LmpcControl_Applied.argtypes=[p];lib.lqr_k.argtypes=[ct.c_float,p]
 return lib
class Debug(ct.Structure):
 _fields_=[(n,ct.c_uint32) for n in ['mode','events','rejections','probes','good','skipped','recoveries','status']]+[
  ('blend',ct.c_float),('selected',ct.c_float*2),('previous',ct.c_float*2)]
lib=compile_dll('backup_model.dll');debug=Debug.in_dll(lib,'g_lmpc_control')
v=lambda x:(ct.c_float*len(x))(*x)
clocktype=ct.CFUNCTYPE(ct.c_uint32);tick=[0]
@clocktype
def clock():tick[0]+=100;return tick[0]
def solve(lib,length,state,ref,limits,force_timeout=True):
 out=v([9,9]);ok=lib.LmpcControl_Update(length,v(state),v(ref),v(limits),1,5,out,
  ct.cast(clock,ct.c_void_p) if force_timeout else None,50 if force_timeout else 0)
 return bool(ok),np.array(out)
case=json.loads((ROOT/'tests/data/parking_timeout_10707.json').read_text())['solver']
state=np.array(case['state']);ref=np.array(case['reference']);limits=np.array(case['limits']);length=.5*sum(
 json.loads((ROOT/'tests/data/parking_timeout_10707.json').read_text())['startup_fault']['length'])
lib.LmpcControl_Reset();ok,u=solve(lib,length,state,ref,limits);assert ok and debug.mode==2 and debug.status==4
gain=v([0]*12);lib.lqr_k(length,gain);k=np.array(gain).reshape((2,6),order='F')
k[0]*=.5;k[0,[1,5]]*=.5;k[1]*=.3
raw=-k@(state-ref);expected=np.clip(raw,-np.array([.003,.002]),np.array([.003,.002]))
assert max(abs(u-expected))<1e-7
lib.LmpcControl_Applied(v(u))
# A real C solver with a host-only one-iteration allowance rejects this QP
# with status 3, and the live LQR selector still returns a bounded command.
short=compile_dll('backup_iteration.dll',['-DLMPC_HOST_ITERATION_LIMIT=1']);short_debug=Debug.in_dll(short,'g_lmpc_control')
ok,u=solve(short,length,state,ref,limits,False)
assert ok and short_debug.status==3 and short_debug.mode==2
assert max(abs(u-expected))<1e-7
# Invalid state/domain/limit still fails closed, rather than hiding corruption
# behind the backup. The debug mirror is not the private control selector.
for bad_length,bad_state,bad_limits in ((.03,state,limits),(.15,state,limits),
 (length,np.full(6,np.nan),limits),(length,np.full(6,np.inf),limits),(length,state,[.031,.02])):
 lib.LmpcControl_Reset();debug.mode=1;debug.previous[0]=.03
 ok,u=solve(lib,bad_length,bad_state,ref,bad_limits)
 assert not ok and not np.any(u) and debug.mode==0 and debug.status==2
# Simulate the independent discrete plant under permanent forced rejection.
# This proves only these nominal local linear cases, not real-ground balance.
z=np.load(ROOT/'models/lmpc_tables.npz');trials=[]
for ti in (0,3,6,10):
 for sign in (-1,1):
  length=float(z['lengths'][ti]);lib.LmpcControl_Reset();x=np.array([.001,0,.003,0,.001,0])*sign
  previous=np.zeros(2);maximum=np.zeros(2)
  for step in range(4000):
   ok,u=solve(lib,length,x,np.zeros(6),z['limit']);assert ok and debug.mode==2
   assert np.all(abs(u)<=z['limit']+1e-8) and np.all(abs(u-previous)<=z['step']+1e-8)
   lib.LmpcControl_Applied(v(u));x=z['A'][ti]@x+z['B'][ti]@u;previous=u
   maximum=np.maximum(maximum,abs(u))
  assert abs(x[2])<.001 and max(abs(x[[0,4]]))<.0005,(length,sign,x)
  trials.append(dict(length=length,sign=sign,final_state=list(x),max_input_nm=list(maximum)))
report=dict(scope='Host C selector and independent discrete plant; no target timing or physical balance proof',
 captured_timeout_fallback=list(expected),iteration_limit_fallback=True,invalid_inputs_stop=True,linear_trials=trials)
(ROOT/'build/backup_model_validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print('PASS: recorded parking timeout -> independently calculated LQR; real iteration-limit fallback; invalid input stop; 8 permanent-backup constrained linear trials.')
