"""Compare real C controllers on the same nominal symmetric sagittal plant.

This intentionally excludes contact/slip/voltage dynamics and local VMC PD;
the comparison verifies the reference-policy transfer, not real stop distance.
"""
from pathlib import Path
import ctypes as ct
import json
import subprocess
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
OLD=ROOT/'tests/reference_10708'
units=['Control/LMPC/Src/lmpc.c','Control/LMPC/Src/lmpc_tables.c',
       'Control/LMPC/Src/lmpc_control.c','Control/WheelLeg/Src/lqr_k.c']
ptr=ct.POINTER(ct.c_float)
def compile_controller(source,name):
    out=ROOT/'build'/name
    subprocess.run(['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-shared','-DLMPC_HOST_TEST',
        *[str(source/u) for u in units],'-I',str(source/'Control/LMPC/Inc'),
        '-I',str(source/'Control/WheelLeg/Inc'),'-o',str(out)],check=True)
    lib=ct.CDLL(str(out))
    lib.LmpcControl_Update.argtypes=[ct.c_float,ptr,ptr,ptr,ct.c_float,ct.c_uint32,ptr,ct.c_void_p,ct.c_uint32]
    lib.LmpcControl_Applied.argtypes=[ptr]
    lib.lqr_k.argtypes=[ct.c_float,ptr]
    if source==ROOT:
        lib.LmpcControl_SetParkingDamping.argtypes=[ct.c_float]
    return lib

old=compile_controller(OLD,'parking_old.dll')
new=compile_controller(ROOT,'parking_new.dll')
z=np.load(ROOT/'models/lmpc_tables.npz')
old_limit=np.array((ct.c_float*2).in_dll(old,'lmpc_limit'))
old_step=np.array((ct.c_float*2).in_dll(old,'lmpc_step'))
assert np.allclose(old_step,z['step'],atol=1e-9)
v=lambda x:(ct.c_float*len(x))(*x)

# Verify the exported C gain used by the fallback against the independently
# retained numerical model, including column ordering at every length knot.
gain_table=((ct.c_float*12)*len(z['lengths'])).in_dll(new,'lmpc_reference_gain')
for ti,length in enumerate(z['lengths']):
    k=np.array(gain_table[ti]).reshape((2,6),order='F')
    assert np.max(abs(k-z['Kref'][ti]))<2e-7
    assert max(abs(np.linalg.eigvals(z['A'][ti]-z['B'][ti]@k)))<1
    # Unconstrained optimizer has first input exactly equal to this LQR.
    for sign in (-1,1):
        error=np.array([.0001,.0002,.0003,.0004,.0001,.0002])*sign
        plan=-np.linalg.solve(z['H'][ti],z['F'][ti]@error)
        assert np.max(abs(plan[:2]*z['limit']+k@error))<1e-10

def trial(name,lib,ti,initial):
    lib.LmpcControl_Reset();x=np.array(initial,dtype=float);origin=x[2]
    previous=np.zeros(2);trace=[];failures=0
    length=float(z['lengths'][ti]);k=z['Kref'][ti]
    for tick in range(2000):
        blend=min(1,(tick+1)*.005/.5)
        if tick==99:origin=x[2]
        ref=np.array([0,0,origin,0,0,0],dtype=float)
        if name!='old':ref[2]=x[2]-np.clip(x[2]-origin,-.1,.1)
        limits=(old_limit if name=='old' else z['limit'])*np.array([1,blend])
        damping=0.0  # Production default; the optional path has its own supervisor test.
        if name=='lqr':
            raw=-k@(x-ref);raw[0]+=damping
            anchor=np.clip(previous,-limits,limits)
            u=np.clip(raw,np.maximum(-limits,anchor-z['step']),np.minimum(limits,anchor+z['step']))
        else:
            if name=='new':assert lib.LmpcControl_SetParkingDamping(float(damping))
            output=v([0,0])
            ok=lib.LmpcControl_Update(length,v(x),v(ref),v(limits),blend,5,output,None,0)
            assert ok,(name,ti,tick,x)
            u=np.array(output);lib.LmpcControl_Applied(v(u))
        assert np.all(abs(u)<=limits+1e-7)
        assert np.all(abs(u-previous)<=z['step']+1e-7)
        x=z['A'][ti]@x+z['B'][ti]@u;previous=u
        assert np.all(np.isfinite(x))
        trace.append(x.copy())
    t=np.array(trace)
    small=(abs(t[:,3])<.005)&(abs(t[:,0])<np.deg2rad(.5))&(abs(t[:,4])<np.deg2rad(.5))
    settle=next((i*.005 for i in range(100,len(t)-200) if np.all(small[i:i+200])),None)
    return dict(controller=name,length_m=length,initial=list(initial),
        peak_displacement_m=float(max(abs(t[:,2]-initial[2]))),
        settle_1s_time_s=settle,peak_theta_deg=float(np.rad2deg(max(abs(t[:,0])))),
        peak_phi_deg=float(np.rad2deg(max(abs(t[:,4])))),
        final_speed_m_s=float(x[3]),final_parking_error_m=float(x[2]-origin),trace=t)

rows=[]
for ti in (0,3,6,10):
    for sign in (-1,1):
        for speed in (.01,.03,.08):
            initial=np.array([.001,0,0,speed,.001,0])*sign
            results=[trial(name,lib,ti,initial) for name,lib in [('old',old),('new',new),('lqr',new)]]
            # Local trials must end stopped and inside the original model region.
            for result in results:
                assert abs(result['final_speed_m_s'])<.005,result
                assert result['peak_theta_deg']<15 and result['peak_phi_deg']<15,result
                result.pop('trace')
                rows.append(result)
report=dict(scope=__doc__,unconstrained_reference_matches_exported_coupled_policy=True,
            slew_limits_unchanged=True,
            wheel_limits_nm=[float(old_limit[0]),float(z['limit'][0])],
            virtual_swing_limits_nm=[float(old_limit[1]),float(z['limit'][1])],trials=rows)
(ROOT/'build/parking_response_validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
for name in ('old','new','lqr'):
    r=[v for v in rows if v['controller']==name]
    print(name,'max travel',max(v['peak_displacement_m'] for v in r),
          'max settle',max(v['settle_1s_time_s'] or 10 for v in r))
print('PASS: exported fallback gain/unconstrained-QP equivalence; 72 matched startup trials with bounded wheel and common swing.')
