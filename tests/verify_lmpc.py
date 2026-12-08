"""Compare the target C solver to independent double-precision active-set QPs."""
from pathlib import Path
import ctypes as ct
import json
import subprocess
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
DLL=ROOT/'build/lmpc_host.dll'
subprocess.run(['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-shared',
    str(ROOT/'Control/LMPC/Src/lmpc.c'),str(ROOT/'Control/LMPC/Src/lmpc_tables.c'),
    '-I',str(ROOT/'Control/LMPC/Inc'),'-o',str(DLL)],check=True)
lib=ct.CDLL(str(DLL))
class Debug(ct.Structure):
    _fields_=[(k,ct.c_uint32) for k in ['status','iterations','table_index','cycles','max_cycles','solves','failures']]+[
        ('primal',ct.c_float),('dual',ct.c_float),('output',ct.c_float*2)]
debug=Debug.in_dll(lib,'g_lmpc')
ptr=ct.POINTER(ct.c_float)
lib.Lmpc_Solve.argtypes=[ct.c_float,ptr,ptr,ptr,ptr,ct.c_void_p,ct.c_uint32]
lib.Lmpc_Solve.restype=ct.c_int
lib.Lmpc_SolveWithWheelWindow.argtypes=[
    ct.c_float,ptr,ptr,ptr,ct.c_float,ptr,ptr,ct.c_void_p,ct.c_uint32]
lib.Lmpc_SolveWithWheelWindow.restype=ct.c_int
lib.Lmpc_Applied.argtypes=[ptr]
z=np.load(ROOT/'models/lmpc_tables.npz');NV=z['H'].shape[1];N=NV//2
limit,step=z['limit'],z['step']
def cvec(x):return (ct.c_float*len(x))(*x)
def solve(length,state,ref=None,limits=None,ack=True):
    out=cvec([0,0]); ref=np.zeros(6) if ref is None else ref
    ok=lib.Lmpc_Solve(length,cvec(state),cvec(ref),cvec(limit if limits is None else limits),out,None,0)
    u=np.array(list(out))
    if ok and ack:lib.Lmpc_Applied(out)
    return bool(ok),u

def oracle(h,f,c,low,high,initial=None):
    # Primal feasible active-set Newton method, independent of C ADMM.
    a=np.r_[c,-c];bounds=np.r_[high,-low]
    x=np.zeros(h.shape[0]) if initial is None else np.array(initial,dtype=float);active=[];inv=np.linalg.inv(h)
    assert np.max(a@x-bounds)<1e-6,'Oracle needs a feasible starting plan'
    for _ in range(1000):
        gradient=h@x+f
        if active:
            w=a[active];schur=w@inv@w.T
            multipliers=np.linalg.lstsq(schur,-w@inv@gradient,rcond=1e-12)[0]
            direction=-inv@(gradient+w.T@multipliers)
        else: direction=-inv@gradient;multipliers=np.array([])
        if np.max(np.abs(direction))<1e-8:
            if not len(active) or min(multipliers)>-1e-7:
                assert np.max(a@x-bounds)<1e-6
                return x
            del active[int(np.argmin(multipliers))];continue
        ax=a@x;ad=a@direction;alpha=1.;blocker=None
        for i in range(len(bounds)):
            if i in active or ad[i]<=1e-10:continue
            candidate=(bounds[i]-ax[i])/ad[i]
            if candidate<alpha:alpha=max(0.,candidate);blocker=i
        x+=alpha*direction
        if blocker is not None:active.append(blocker)
    raise AssertionError('Independent oracle did not converge')

report={'qp_comparisons':[],'linear_trials':[]}
states=[np.zeros(6),np.array([.0002,0,.001,.002,.0002,0]),
        np.array([.004,.03,.02,.03,.008,.03])]
for ti,length in enumerate(z['lengths']):
    for state in states:
        lib.Lmpc_Reset();ok,u=solve(float(length),state)
        assert ok,(length,state,debug.status,debug.primal,debug.dual)
        c=z['C'][ti];bounds=np.r_[np.ones(NV),np.tile(step/limit,N)]
        exact=oracle(z['H'][ti],z['F'][ti]@state,c,-bounds,bounds)
        error=np.max(abs(u-exact[:2]*limit))
        assert error<.00015,(length,error,u,exact[:2]*limit)
        assert np.all(abs(u)<=limit+1e-8) and np.all(abs(u)<=step+1e-8)
        report['qp_comparisons'].append(dict(length=float(length),error_nm=float(error),iterations=int(debug.iterations)))

# Check the signed wheel window and input anchoring with the same
# independent oracle used for the symmetric problems. Opposite-direction
# torque can stay above 30 mNm when already available from the actuator.
ti=3
h,f,c=z['H'][ti],z['F'][ti],z['C'][ti]
for direction in (-1,1):
    window=np.array([-.100,.030] if direction>0 else [-.030,.100])
    input_low=np.array([window[0],-limit[1]])
    input_high=np.array([window[1],limit[1]])
    state=np.array([.03,.08,.09,.17,-.03,.05])*direction
    reference=np.zeros(6)
    for previous in (np.array([.035,.007])*direction,
                     np.array([-.090,.007])*direction):
        anchor=np.clip(previous,input_low,input_high)
        low=np.r_[np.tile(input_low/limit,N),np.tile(-step/limit,N)]
        high=np.r_[np.tile(input_high/limit,N),np.tile(step/limit,N)]
        low[NV:NV+2]+=anchor/limit
        high[NV:NV+2]+=anchor/limit
        exact=oracle(h,f@state,c,low,high,np.tile(anchor/limit,N))
        lib.Lmpc_Reset();lib.Lmpc_Applied(cvec(previous))
        out=cvec([0,0])
        assert lib.Lmpc_SolveWithWheelWindow(.07,cvec(state),cvec(reference),
            cvec(limit),0.0,cvec(window),out,None,0)
        u=np.array(out)
        assert np.max(abs(u-exact[:2]*limit))<.00015
        assert np.all(u>=input_low-1e-8) and np.all(u<=input_high+1e-8)
        assert np.all(abs(u-anchor)<=step+1e-8)
        if previous[0]*direction<0:
            assert u[0]*direction<-.080
for window in ((-.100,-.01),(.01,.100),(-.101,.100),(-.100,np.nan)):
    lib.Lmpc_Reset();out=cvec([7,7])
    assert not lib.Lmpc_SolveWithWheelWindow(.07,cvec(states[1]),cvec(np.zeros(6)),
        cvec(limit),0.0,cvec(window),out,None,0)
    assert debug.status==2 and list(out)==[0,0]

# Full receding-horizon sequence, including actuator scale bounds and slew.
# Initial conditions are deliberately local: a linear model does not prove
# recovery from a large lean under the wheel motor's small torque ceiling.
for ti in (0,3,6,10):
    for polarity in (-1,1):
        lib.Lmpc_Reset();state=np.array([.001,0,.003,0,.001,0])*polarity
        previous=np.zeros(2);max_iter=0
        for k in range(1600):
            ok,u=solve(float(z['lengths'][ti]),state)
            assert ok,(ti,k,state,debug.status,debug.primal,debug.dual)
            assert np.all(abs(u)<=limit+1e-8)
            assert np.all(abs(u-previous)<=step+1e-8)
            state=z['A'][ti]@state+z['B'][ti]@u;previous=u
            max_iter=max(max_iter,int(debug.iterations))
        assert abs(state[2])<.001 and np.max(abs(state[[0,4]]))<.0005,(ti,state)
        report['linear_trials'].append(dict(length=float(z['lengths'][ti]),polarity=polarity,
            final_state=list(state),max_iterations=max_iter))

# Actual reference position offset must cancel, without changing the goal.
lib.Lmpc_Reset();reference=np.array([0,0,10,0,0,0]);state=reference+states[1]
ok,offset=solve(.07,state,reference);assert ok
lib.Lmpc_Reset();ok,plain=solve(.07,states[1]);assert ok and np.max(abs(offset-plain))<1e-6
lib.Lmpc_Reset();ok,u=solve(.07,states[1],limits=limit*np.array([.7,.2]));assert ok
assert np.all(abs(u)<=limit*np.array([.7,.2])+1e-8)

# Invalid inputs, insufficient iteration budget and deadline all fail closed.
for length,state,limits in ((.03,states[1],limit),(.15,states[1],limit),
                          (.07,np.full(6,np.nan),limit),(.07,states[1],limit+np.array([.001,0])),
                          (.07,states[1],limit+np.array([0,.001]))):
    lib.Lmpc_Reset();ok,u=solve(length,state,limits=limits);assert not ok and not np.any(u)
lib.Lmpc_Reset();pressure=np.array([.3,2,2,2,.3,2]);ok,u=solve(.07,pressure)
if ok:
    bounds=np.r_[np.ones(NV),np.tile(step/limit,N)]
    exact=oracle(z['H'][3],z['F'][3]@pressure,z['C'][3],-bounds,bounds)
    assert max(abs(u-exact[:2]*limit))<.00015 and np.all(abs(u)<=step+1e-8)
else:assert not np.any(u) and debug.status==3
clocktype=ct.CFUNCTYPE(ct.c_uint32);counter=[0]
@clocktype
def clock():counter[0]+=100;return counter[0]
lib.Lmpc_Reset();out=cvec([7,7])
assert not lib.Lmpc_Solve(.07,cvec(states[1]),cvec(np.zeros(6)),cvec(limit),out,ct.cast(clock,ct.c_void_p),50)
assert debug.status==4 and list(out)==[0,0]
report['max_first_input_error_nm']=max(r['error_nm'] for r in report['qp_comparisons'])
(ROOT/'build/lmpc_host_validation.json').write_text(json.dumps(report,indent=2))
print('PASS: 33 symmetric and 4 directional QP comparisons; 8 constrained closed-loop trials; reference offset, scales, invalid/deadline/iteration fail-closed checks.')
print('Max first-input difference vs double precision oracle:',report['max_first_input_error_nm'],'Nm')
