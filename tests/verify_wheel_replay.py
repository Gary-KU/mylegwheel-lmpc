"""Replay the exact live 10704 timeout with acknowledged nonzero input."""
from pathlib import Path
import ast
import ctypes as ct
import json
import subprocess
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
full='--full-wheel' in sys.argv
out=ROOT/('build/wheel_replay_full.dll' if full else 'build/wheel_replay.dll')
subprocess.run(['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-shared','-DLMPC_HOST_TEST',
 str(ROOT/'Control/LMPC/Src/lmpc.c'),str(ROOT/'Control/LMPC/Src/lmpc_tables.c'),
 '-I',str(ROOT/'Control/LMPC/Inc'),'-o',str(out)],check=True)
lib=ct.CDLL(str(out));ptr=ct.POINTER(ct.c_float)
lib.Lmpc_Solve.argtypes=[ct.c_float,ptr,ptr,ptr,ptr,ct.c_void_p,ct.c_uint32]
lib.Lmpc_Applied.argtypes=[ptr];lib.Lmpc_Host_GetPlan.argtypes=[ptr,ptr]
tree=ast.parse((ROOT/'tests/verify_lmpc_startup.py').read_text())
node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Debug')
scope={'ct':ct};exec(compile(ast.Module(body=[node],type_ignores=[]),'<debug>','exec'),scope)
debug=scope['Debug'].in_dll(lib,'g_lmpc')
tree=ast.parse((ROOT/'tests/verify_lmpc.py').read_text())
node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='oracle')
scope={'np':np};exec(compile(ast.Module(body=[node],type_ignores=[]),'<oracle>','exec'),scope)
oracle=scope['oracle']
z=np.load(ROOT/'models/lmpc_tables.npz');nv=z['H'].shape[1];n=nv//2
assert n==10
case=json.loads((ROOT/'tests/data/n10_wheel_failure_20261007.json').read_text())
limits_for_test=np.array([z['limit'][0] if full else case['limits'][0],case['limits'][1]])
vec=lambda x:(ct.c_float*len(x))(*x)
rows=[]
# Exact recorded state/reference, neighboring lengths, and stronger/weaker
# disturbances. Includes zero and nonzero acknowledged actuator inputs.
for length in (case['length'],.07,.09):
 ti=int(np.floor((length-.04)/.01+.5));h,f,g,c=(z[k][ti] for k in ('H','F','G','C'))
 for scale in (.5,1.,1.25,-1.):
  error=(np.array(case['state'])-case['reference'])*scale
  for applied in (np.array(case['previous_nm']),np.zeros(2)):
   limits=limits_for_test;prev=np.clip(applied/z['limit'],-limits/z['limit'],limits/z['limit'])
   lib.Lmpc_Reset();lib.Lmpc_Applied(vec(applied));command=vec([7,7])
   ok=lib.Lmpc_Solve(length,vec(error+case['reference']),vec(case['reference']),vec(limits),command,None,0)
   row=dict(length=length,scale=scale,applied_nm=list(applied),status=int(debug.status),
    iterations=int(debug.iterations),refinements=int(debug.refinements),polished=int(debug.polished),reject=int(debug.reject))
   assert ok,row
   bounds=np.r_[np.tile(limits/z['limit'],n),np.tile(z['step']/z['limit'],n)]
   low=-bounds;high=bounds.copy();low[nv:nv+2]+=prev;high[nv:nv+2]+=prev
   gradient=f@error+g@prev
   exact=oracle(h,gradient,c,low,high,np.tile(prev,n))
   plan=vec([0]*nv);dual=vec([0]*(2*nv));lib.Lmpc_Host_GetPlan(plan,dual)
   plan=np.array(plan);dual=np.array(dual)
   assert max(c@plan-high)<.001 and max(low-c@plan)<.001
   stationarity=float(max(abs(h@plan+gradient+c.T@dual)))
   difference=float(max(abs((plan-exact)*np.tile(z['limit'],n))))
   assert stationarity<.041,(row,stationarity)
   assert difference<.00015,(row,difference)
   assert np.all(abs(np.array(command))<=limits+1e-8)
   assert np.all(abs(np.array(command)-prev*z['limit'])<=z['step']+1e-8)
   row.update(stationarity=stationarity,horizon_error_nm=difference)
   rows.append(row)
warm_rows=[];lib.Lmpc_Reset();applied=np.zeros(2)
for k in range(64):
 length=case['length']+.004*np.sin(k*.2)
 error=(np.array(case['state'])-case['reference'])*(.1+.9*min(1,k/24))
 error[1]+=.1*np.sin(k*.3);error[5]+=.05*np.cos(k*.3)
 limits=limits_for_test;prev=np.clip(applied/z['limit'],-limits/z['limit'],limits/z['limit'])
 command=vec([7,7]);ok=lib.Lmpc_Solve(length,vec(error+case['reference']),vec(case['reference']),vec(limits),command,None,0)
 row=dict(k=k,length=length,status=int(debug.status),iterations=int(debug.iterations),refinements=int(debug.refinements))
 assert ok,row
 ti=int(np.floor((length-.04)/.01+.5));h,f,g,c=(z[key][ti] for key in ('H','F','G','C'))
 bounds=np.r_[np.tile(limits/z['limit'],n),np.tile(z['step']/z['limit'],n)]
 low=-bounds;high=bounds.copy();low[nv:nv+2]+=prev;high[nv:nv+2]+=prev
 exact=oracle(h,f@error+g@prev,c,low,high,np.tile(prev,n))
 assert max(abs(np.array(command)-exact[:2]*z['limit']))<.00015,row
 assert np.all(abs(np.array(command))<=limits+1e-8)
 assert np.all(abs(np.array(command)-applied)<=z['step']+1e-8)
 applied=np.array(command);lib.Lmpc_Applied(command);warm_rows.append(row)
report=dict(scope='Host C and independent complete QP oracle; no target timing or physical stability proof',
 prediction_steps=n,control_steps=n,Ts=.005,live_timeout=case,limits_for_test=list(limits_for_test),cases=rows,warm_sequence=warm_rows)
(ROOT/('build/lmpc_wheel_full_validation.json' if full else 'build/lmpc_wheel_replay_validation.json')).write_text(json.dumps(report,indent=2),encoding='utf-8')
print('PASS: exact recorded timeout and 23 nearby QPs; nonzero applied input, complete plan, KKT, amplitude/slew.')
print('Maximum iterations:',max(r['iterations'] for r in rows),'maximum refinements:',max(r['refinements'] for r in rows))
print('PASS: 64 warm receding-horizon solves with changing states, nonzero applied input and length-table transitions.')
