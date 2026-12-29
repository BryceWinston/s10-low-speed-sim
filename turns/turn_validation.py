"""Independent simulation replay and C++ signal comparison for positive yaw.
No real-time publisher, device, or middleware interfaces.
"""
from pathlib import Path as P
import sys,argparse,time,json,os,gc,math,hashlib,struct
def testset(seed,count):
    import random
    rng=random.Random(seed)
    for n in range(count):
        if n<8:
            yield dict(index=n,label='steady',rate=.05,duration=[10.,20.,60.,90.,12.,19.,24.,30.][n],
                settle=[4.,4.,4.,4.,3.12,5.63,4.6,6.3][n],kw={},terrain={})
            continue
        terrain=dict(friction=round(rng.uniform(.6,1.235),4),damping=round(rng.uniform(.88,1.117),4),
            load=round(rng.uniform(0.,1.86),4),inertia_offset=round(rng.uniform(-.013,.04),5))
        kw=dict(lag=rng.choice([0,1,2,4,5,7,9,11,13,14]),noise=round(rng.uniform(0.,.00345),6),seed=seed+n*17)
        speed=.05 if n<104 else rng.choice([.027,.034,.04,.046,.054,.06,.068,.077])
        yield dict(index=n,label='held'if speed==.05 else 'nearby',rate=speed,duration=rng.choice([7.,8.,10.,12.,14.,18.,20.]),
            settle=round(rng.uniform(3.15,6.35),2),kw=kw,terrain=terrain)

def run(folder,sdk,out,old,episodes):
    if out.is_relative_to(folder) or out.is_relative_to(sdk):raise ValueError('Use a separate output folder')
    assert 1<=len(episodes)<=1024
    out.mkdir(exist_ok=False,parents=True)
    with (out/'episodes.json').open('x')as f:json.dump(episodes,f,indent=2)
    os.environ.update(S10_SDK=str(sdk),HEADLESS_FIT='0',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
    sys.path.insert(0,str(folder));os.chdir(folder)
    from controller_f import Candidate
    from crosscheck import prepare
    import numpy as np,rig
    from bridge_test import Portable,compile_local
    assert P(rig.__file__).resolve().parent==folder
    lib=out/('turn-test.dll'if os.name=='nt'else'turn-test.so')
    compile_local(lib);Portable.load(lib)
    p=prepare()
    h={k:np.asarray(z,dtype=float)for k,z in json.loads(old.read_bytes())['coefficients'].items()}
    assert set(p)==set(h)
    assert [k for k in p if not np.array_equal(h[k],p[k])]==['r']
    class Log:
        def __init__(self,model):
            self.model=model;self.queries=[]
        def __call__(self,x):
            action=self.model(x);self.queries.append(self.model.request.copy())
            return action
    def metrics(result,trace,case):
        n=round(50*case['duration']);fallen=result['fallen']
        phase=trace['signals'][:n]
        theta=np.r_[0.,phase[:,3]]
        t=np.arange(len(theta))*.02;error=theta-case['rate']*t
        q={k:result[k]for k in ('fallen','vx','vy','yaw','roll_pitch_rate','peak_tilt','joint_accel',
            'stop_spin','stop_speed','heat_proxy','hot_joint','power_proxy','peak_tau')}
        square=trace['torque'][:20*n]**2
        q.update(w2=float(np.min((theta[100:]-theta[:-100])*.5))if len(theta)>100 else None,
            abs_yaw=abs(result['yaw']-case['rate']),
            peak=float(np.max(abs(error))),rms=float(np.sqrt(np.mean(error**2))),
            drift=float(np.linalg.norm(phase[-1,:2])),
            lateral=float(np.sqrt(np.mean(phase[:,:2]**2))),
            wobble=float(np.sqrt(np.mean((phase[:,11]-case['rate'])**2))),
            ending=abs(result['stop_delta'][3]),joint=np.mean(square,axis=0).tolist())
        if not fallen:
            assert len(phase)==n and abs(sum(q['joint'])-q['heat_proxy'])<1.e-6
            assert len(q['joint'])==16
        return q
    start=time.monotonic();cache=None;frames=0;largest=0.;request_error=0.;action_error=0.
    with (out/'handoff.bin').open('xb')as traceout,(out/'turns.jsonl').open('x')as output:
        traceout.write(struct.pack('<II',2041707,len(episodes)))
        for i,case in enumerate(episodes):
            env=rig.Lab(rig.Terrain(**case['terrain']),settle=case['settle'],network=cache)
            cache=env.net
            data={};history=None;new_obs=None
            for role in ('factory','published','candidate','cpp'):
                model=None
                if role=='published':model=Candidate(env.net,h)
                if role=='candidate':model=Log(Candidate(env.net,p))
                if role=='cpp':model=Log(Portable(env.net,p))
                a,b=env.test((0.,0.,case['rate']),case['duration'],control=model,stop=3.,trace=True,**case['kw'])
                data[role]=metrics(a,b,case)
                if role=='candidate':
                    obs=b['obs'];truth=b['raw'];requests=np.asarray(model.queries,np.float32)
                    standard=np.vstack([rig.infer(env.net,x)for x in requests])
                    allrows=np.column_stack((obs,requests,standard,truth)).astype('<f4')
                    assert allrows.shape[1]==146 and np.isfinite(allrows).all()
                    assert 0<len(allrows)<=5000
                    traceout.write(struct.pack('<I',len(allrows)));traceout.write(allrows.tobytes())
                    frames+=len(allrows);history=requests;new_obs=truth.copy()
                if role=='cpp' and not data['candidate']['fallen'] and not data['cpp']['fallen']:
                    request_error=max(request_error,float(np.max(np.abs(np.asarray(model.queries)-history))))
                    action_error=max(action_error,float(np.max(np.abs(b['raw']-new_obs))))
                    largest=max(largest,abs(data['candidate']['yaw']-data['cpp']['yaw']))
                del a,b,model
            print(json.dumps(dict(index=i,label=case['label'],metrics=data),separators=(',',':'),allow_nan=False),file=output,flush=True)
            if i<3 or i%5==4:print(i+1,len(episodes),frames,round(time.monotonic()-start,1),flush=True)
            del env;gc.collect()
    print('Complete',len(episodes),frames,'maximum closed-loop differences',largest,request_error,action_error,flush=True)
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Leave assertions enabled')
    p=argparse.ArgumentParser()
    for a in ('adapter','sdk','out','old'):p.add_argument('--'+a,required=True,type=P)
    p.add_argument('--count',type=int,default=144);p.add_argument('--seed',type=int,default=65050133)
    q=p.parse_args()
    run(q.adapter.resolve(),q.sdk.resolve(),q.out.resolve(),q.old.resolve(),list(testset(q.seed,q.count)))
