"""Offline handback comparison. Requires the earlier low-speed study and
the external SDK files pinned in that study. The SDK is never modified."""
import sys,os,subprocess,json,struct,argparse,gc,math
from pathlib import Path
from patch_damping import apply
HERE=Path(__file__).resolve().parent
def prepare(root,sdk,dst,params):
    sys.path.insert(0,str(root/'lateral'))
    import run as reference
    inputs=reference.open_inputs(root,sdk)
    _,initial=reference.seed(root)
    selected=reference.archive()('balanceB',1457)
    folder,run=reference.build(root,dst,inputs,initial,selected)
    apply(folder,params)
    run('controller_f.py');run('export_header.py');run('export_header.py','--verify')
    conf=json.loads((folder/'offline-coefficients.json').read_bytes())
    assert conf['handback']==list(params)
    assert conf['coefficients']['y']==selected['y']
    return folder,run
def closed(dst,run,all_trials=True):
    groups=['directions']
    if all_trials:groups+=['durations','obstacle','regular','variation','mixtures','linearity']
    for name in groups:
        run('crosscheck.py',name,dst/('eval-'+name+'.jsonl'),*(['--keep'] if name=='directions' else []))
    if all_trials:run('audit_results.py',dst/'eval',dst/'summary.csv')
    run('bridge_test.py','--build','--replay','--paired',dst/'cpp.jsonl')
    run('make_replay.py',dst/'eval.bin')
def obstacles(folder,dst,spec):
    os.chdir(folder);sys.path.insert(0,str(folder))
    import rig,numpy as np
    import ledge_geometry as geometry
    from bridge_test import Portable
    from controller_f import Candidate
    from crosscheck import prepare
    cfg=prepare();Portable.load(folder/('local-bridge.dll'if os.name=='nt'else 'local-bridge.so'))
    assert Path(rig.__file__).resolve().parent==folder
    class Log:
        def __init__(self,agent):
            self.agent=agent;self.used=[]
        def __call__(self,x):
            v=self.agent(x)
            self.used.append(self.agent.request.copy())
            return v
    episodes=json.loads(spec.read_bytes())['conditions']
    assert 0<len(episodes)<=2048
    frames=queries=hits=0;drift=0.;cache=None
    with (dst/'handoff.bin').open('xb')as f,(dst/'pairs.jsonl').open('x',encoding='utf8')as log:
        f.write(struct.pack('<II',2041707,len(episodes)))
        for h,z in enumerate(episodes):
            assert 0<z['dur']<=6 and .0<=z['v']<=1.
            scene=rig.Terrain(**z['terrain']);lab=rig.Lab(scene,network=cache)
            cache=lab.net
            speed=z['v'];low=z['dur'];options=z['kw']
            a,b,c=scene.obstacle if scene.obstacle is not None else (0.,0.,0.)
            def cmd(t):return (.05,0.,0.) if t<low else (speed,0.,0.)
            record={}
            for kind in ('reference','python','cpp'):
                agent=None if kind=='reference'else Log((Candidate if kind=='python'else Portable)(lab.net,cfg))
                value,trace=lab.test(cmd,seconds=low+5.,control=agent,stop=3.,trace=True,**options)
                item={k:value[k]for k in ('dx','dy','turn','fallen','hot_joint','heat_proxy','peak_tilt','joint_accel','stop_speed','stop_spin','roll_pitch_rate')}
                if scene.obstacle is not None:
                    item['cleared']=bool(not value['fallen'] and value['dx']>a+b*.5+.46)
                    item['geometry']=geometry.check(lab,trace,low+5.,value['fallen'])
                item['load']=geometry.power(trace,low+5.)
                item['peak_tau']=value['peak_tau']
                item['max_side']=value['max_side']
                item['work_rate']=value['power_proxy']
                item['low']=float(trace['signals'][min(round(50*low),len(trace['signals']))-1,0])/low
                tor=trace['torque'][:round((low+5)*1000)]
                item['effort']=(tor*tor).mean(axis=0).tolist()
                assert abs(sum(item['effort'])-value['heat_proxy'])<1.e-6
                assert max(abs(x-y) for x,y in zip(item['effort'],item['load']['command']))<1.e-7
                record[kind]=item
                if kind=='python':
                    obs=trace['obs'];truth=trace['raw'];request=np.asarray(agent.used,np.float32)
                    ref=np.vstack([rig.infer(lab.net,x)for x in request])
                    route=np.column_stack((obs,request,ref,truth)).astype('<f4')
                    assert route.shape[1]==146 and np.isfinite(route).all()
                    frames+=len(route)
                    queries+=int(np.count_nonzero(obs[:,6]!=request[:,6]))
                    hits+=int(agent.agent.counted>0)
                    item['movement_frames']=agent.agent.counted
                    item['changed_inputs']=int(np.count_nonzero(obs[:,6]!=request[:,6]))
                    f.write(struct.pack('<I',len(route)));f.write(route.tobytes())
                if kind=='cpp':
                    # Paired integrations can diverge at a contact threshold.
                    drift=max(drift,abs(item['dx']-record['python']['dx']))
            print(json.dumps(dict(i=h,tests=record),allow_nan=False,separators=(',',':')),file=log,flush=True)
            if h<2 or h%6==5:print(h+1,'of',len(episodes),'frames',frames,'adjusted',queries,'moving',hits,'distance gap',drift,flush=True)
            del trace,lab,agent
            gc.collect()
    print('handoff',len(episodes),frames,queries,hits,drift)
def main():
    if not __debug__:raise RuntimeError('Use regular Python with assertions enabled')
    p=argparse.ArgumentParser()
    for key in ('sdk','source','out','params'):p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--mode',choices=['setup','quick','full','pairs'],default='quick')
    p.add_argument('--episodes',type=Path)
    opt=p.parse_args();dst=opt.out.resolve();root=opt.source.resolve();sdk=opt.sdk.resolve()
    spec=opt.episodes.resolve() if opt.episodes else None
    values=json.loads(opt.params.read_bytes())
    if dst.is_relative_to(root)or dst.is_relative_to(sdk):raise ValueError('Select a fresh output path outside the source trees')
    dst.mkdir(parents=True,exist_ok=False)
    folder,run=prepare(root,sdk,dst,values)
    if opt.mode=='setup':return
    if opt.mode=='pairs':
        run('bridge_test.py','--build')
        assert spec is not None
        return obstacles(folder,dst,spec)
    closed(dst,run,opt.mode=='full')
if __name__=='__main__':main()
