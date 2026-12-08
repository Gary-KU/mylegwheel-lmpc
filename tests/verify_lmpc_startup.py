"""Replay the captured H723 startup QP against an independent active-set oracle."""
from pathlib import Path
import ast
import ctypes as ct
import json
import subprocess
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
out=ROOT/'build/startup_host.dll';out.parent.mkdir(exist_ok=True)
subprocess.run(['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-shared','-DLMPC_HOST_TEST',
    str(ROOT/'Control/LMPC/Src/lmpc.c'),str(ROOT/'Control/LMPC/Src/lmpc_tables.c'),
    '-I',str(ROOT/'Control/LMPC/Inc'),'-o',str(out)],check=True)
lib=ct.CDLL(str(out))
class Debug(ct.Structure):
    _fields_=[(n,ct.c_uint32) for n in ['status','iterations','table_index','cycles','max_cycles','solves','failures']]+[
        ('primal',ct.c_float),('dual',ct.c_float),('output',ct.c_float*2),
        ('rho_mode',ct.c_uint32),('budget',ct.c_uint32),('polished',ct.c_uint32),('rho',ct.c_float),('length',ct.c_float),
        ('state',ct.c_float*6),('reference',ct.c_float*6),('limits',ct.c_float*2),('reject',ct.c_uint32),('refinements',ct.c_uint32)]
debug=Debug.in_dll(lib,'g_lmpc');ptr=ct.POINTER(ct.c_float)
lib.Lmpc_Solve.argtypes=[ct.c_float,ptr,ptr,ptr,ptr,ct.c_void_p,ct.c_uint32]
lib.Lmpc_Applied.argtypes=[ptr]
lib.Lmpc_Host_GetPlan.argtypes=[ptr,ptr]
def cvec(x):return (ct.c_float*len(x))(*x)
case=json.loads((ROOT/'tests/data/startup_failure_20261007.json').read_text())
z=np.load(ROOT/'models/lmpc_tables.npz');NV=z['H'].shape[1];N=NV//2;state=np.array(case['inferred_failed_state_error'])
text=(ROOT/'tests/verify_lmpc.py').read_text();tree=ast.parse(text)
node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='oracle')
scope={'np':np};exec(compile(ast.Module(body=[node],type_ignores=[]),'<oracle>','exec'),scope)
oracle=scope['oracle'];rows=[]
for length in (.08,.5*sum(case['fault_lengths']),.10):
    ti=int(np.floor((length-.04)/.01+.5));h,f,c=z['H'][ti],z['F'][ti],z['C'][ti]
    for scale in (.5,1.,1.1,-1.):
        for tp in (case['bounds_nm'][1],.0004,.002,.004):
            lib.Lmpc_Reset();input_state=state*scale;limits=np.array([.021,tp]);command=cvec([7,7])
            ok=lib.Lmpc_Solve(length,cvec(input_state),cvec(np.zeros(6)),cvec(limits),command,None,0)
            u=np.array(command);row={'length':length,'state_scale':scale,'tp_bound':tp,
                'status':int(debug.status),'iterations':int(debug.iterations),'rho_mode':int(debug.rho_mode),'polished':int(debug.polished),
                'reject':int(debug.reject),'refinements':int(debug.refinements)}
            if ok:
                bounds=np.r_[np.tile(limits/z['limit'],N),np.tile(z['step']/z['limit'],N)]
                exact=oracle(h,f@input_state,c,-bounds,bounds)
                error=float(max(abs(u-exact[:2]*z['limit'])))
                assert error<.00015,(row,error,u,exact[:2]*z['limit'])
                assert np.all(abs(u)<=limits+1e-8) and np.all(abs(u)<=z['step']+1e-8)
                assert debug.primal<.001 and debug.dual<.04
                plan=cvec([0]*NV);multipliers=cvec([0]*(2*NV))
                lib.Lmpc_Host_GetPlan(plan,multipliers)
                plan=np.array(plan);multipliers=np.array(multipliers)
                assert max(abs(c@plan)-bounds)<.001
                stationarity=float(max(abs(h@plan+f@input_state+c.T@multipliers)))
                assert stationarity<.041,(row,stationarity)
                horizon_error=float(max(abs((plan-exact)*np.tile(z['limit'],N))))
                assert horizon_error<.00015,(row,horizon_error)
                row['input_error_nm']=error
                row['horizon_error_nm']=horizon_error;row['stationarity']=stationarity
            else:assert debug.status in (3,4) and not np.any(u)
            if scale==1 and abs(length-.5*sum(case['fault_lengths']))<1e-7 and tp==case['bounds_nm'][1]:
                grad_max=max(abs(f@input_state));rho=float(z['rho'][ti])
                expected_mode=2 if grad_max>200*rho else 1 if grad_max>20*rho else 0
                assert ok and debug.rho_mode==expected_mode and debug.iterations<=160,row
                captured=row.copy()
            rows.append(row)
# Verify high -> low -> high penalty changes cannot bypass amplitude/slew,
# including a warm solve and external acknowledgement of zero applied input.
for input_state in (state,state*.95,state*.0001,state,-state):
    limits=np.array([.021,case['bounds_nm'][1]]);command=cvec([0,0])
    ok=lib.Lmpc_Solve(.09,cvec(input_state),cvec(np.zeros(6)),cvec(limits),command,None,0)
    if ok:assert np.all(abs(np.array(command))<=np.minimum(limits,z['step'])+1e-8)
    else:assert not any(command) and debug.status in (3,4)
    lib.Lmpc_Applied(cvec([0,0]))
# Deadline is still enforced even on the new penalty bank. Fake clock tests
# logical fail-closed behavior only; they are not MCU timing measurements.
counter=[0];clocktype=ct.CFUNCTYPE(ct.c_uint32)
@clocktype
def clock():counter[0]+=100;return counter[0]
lib.Lmpc_Reset();command=cvec([7,7])
assert not lib.Lmpc_Solve(.09,cvec(state),cvec(np.zeros(6)),cvec([.021,.00004]),command,ct.cast(clock,ct.c_void_p),50)
assert debug.status==4 and list(command)==[0,0]
# Force a genuinely insufficient iteration allowance in a host-only build.
# Firmware cannot use this override unless LMPC_HOST_TEST is defined.
short_dll=ROOT/'build/startup_iteration_limit.dll'
subprocess.run(['gcc','-std=c99','-O2','-shared','-DLMPC_HOST_TEST','-DLMPC_HOST_ITERATION_LIMIT=1',
    str(ROOT/'Control/LMPC/Src/lmpc.c'),str(ROOT/'Control/LMPC/Src/lmpc_tables.c'),
    '-I',str(ROOT/'Control/LMPC/Inc'),'-o',str(short_dll)],check=True)
short=ct.CDLL(str(short_dll));short.Lmpc_Solve.argtypes=lib.Lmpc_Solve.argtypes
short_debug=Debug.in_dll(short,'g_lmpc');command=cvec([7,7])
assert not short.Lmpc_Solve(.09,cvec(state),cvec(np.zeros(6)),cvec([.021,.00004]),command,None,0)
assert short_debug.status==3 and short_debug.iterations==1 and list(command)==[0,0]
lib.Lmpc_Reset();command=cvec([7,7])
assert not lib.Lmpc_Solve(.09,cvec([1e35]*6),cvec(np.zeros(6)),cvec([.021,.004]),command,None,0)
assert debug.status==2 and list(command)==[0,0]
report={'scope':'host C solver, captured gradient inversion, independent QP oracle; no MCU timing or motion proof',
        'captured_case':captured,'cases':rows,'converged':sum(r['status']==1 for r in rows),
        'rejected':sum(r['status']!=1 for r in rows)}
assert report['rejected']==0,report
(ROOT/'build/lmpc_startup_validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps({k:v for k,v in report.items() if k!='cases'},indent=2))
print('PASS: captured startup converges; nearby cold QPs compared with independent oracle; warm penalty transitions bounded; deadline still zeroes commands.')
