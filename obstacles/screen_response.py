"""Compare fixed observation-only policies on generated or archived conditions.
Run on the user's independent SDK checkout. No device or network interfaces.
"""
import sys,os,math,json,gc,time,argparse
from pathlib import Path
from dataclasses import asdict
from statistics import mean
HERE=Path(__file__).resolve().parent
def generate(n,seed,kind):
    import numpy as np
    rng=np.random.default_rng(seed)
    for i in range(n):
        if kind=='nominal':
            height=float(rng.choice([.032,.048,.065,.072,.078,.079,.08,.083,.085,.09,.10,.11]))
            width=round(float(rng.uniform(.16,.34)),4)
            offset=round(float(rng.uniform(.86,1.22)),4)
            speed=float(rng.choice([.47,.55,.58,.65,.65,.71,.77]))
            dur=float(rng.choice([1.,1.5,2.,2.5,3.]))
            scene=dict(obstacle=(offset,width,height),friction=round(float(rng.uniform(.76,1.18)),5),
                load=round(float(rng.uniform(.0,1.4)),5),damping=round(float(rng.uniform(.92,1.10)),5),
                inertia_offset=round(float(rng.uniform(-.01,.024)),5))
            opts=dict(lag=int(rng.choice([0,1,3,5,7,10])),noise=round(float(rng.uniform(.0,.0022)),5),seed=seed+7*i)
        else:
            height=round(float(rng.uniform(.036,.122)),4)
            width=round(float(rng.uniform(.131,.407)),4)
            offset=round(float(rng.uniform(.81,1.31)),4)
            speed=round(float(rng.uniform(.46,.797)),3)
            dur=float(rng.choice([.8,1.,1.2,1.5,2.4,2.8,3.4]))
            scene=dict(obstacle=(offset,width,height),friction=round(float(rng.uniform(.66,1.26)),5),
                load=round(float(rng.uniform(.0,2.1)),4),damping=round(float(rng.uniform(.87,1.16)),5),
                inertia_offset=round(float(rng.uniform(-.017,.027)),5))
            opts=dict(lag=int(rng.choice([0,1,2,5,6,8,11,13])),noise=round(float(rng.uniform(0.,.0033)),6),seed=seed+13*i)
            if kind=='flat':scene['obstacle']=None
        yield dict(i=i,terrain=scene,v=speed,dur=dur,kw=opts)
def observe(lab,d,controller):
    low=float(d['dur']);speed=float(d['v'])
    def cmd(t):return (.05,0.,0.)if t<low else(speed,0.,0.)
    r,trace=lab.test(cmd,low+5.,control=controller,stop=3.,trace=True,**d['kw'])
    metrics={key:r[key]for key in ('dx','dy','turn','fallen','peak_tilt','joint_accel','hot_joint','heat_proxy','roll_pitch_rate','stop_speed','stop_spin')}
    ledge=d['terrain']['obstacle']
    if ledge is not None:
        x,w,h=ledge
        metrics['cleared']=bool(not r['fallen']and r['dx']>x+.5*w+.46)
    size=min(len(trace['signals']),round(50*low))
    metrics['low']=float(trace['signals'][size-1,0])/low
    metrics['counted']=getattr(controller,'counted',0)
    tor=trace['torque'][:round((low+5.)*1000)]
    metrics['joints']=(tor*tor).mean(axis=0).tolist()
    assert abs(sum(metrics['joints'])-metrics['heat_proxy'])<1.e-6
    return metrics
def report(rows):
    for k in rows[0]['tests']:
        values=[d['tests'][k]for d in rows];control=[d['tests']['factory']for d in rows]
        print(k,len(values),'passed',sum(a.get('cleared',False)for a in values),
            'lost',sum(b.get('cleared',False) and not a['cleared']for a,b in zip(values,control)),
            'falls',sum(a['fallen']for a in values),'trigger',sum(a['counted']>0 for a in values),
            'worst tilt',round(max(a['peak_tilt']for a in values),5),
            'hot/total exceed baseline',*[sum(a[z]>b[z]+1.e-6 for a,b in zip(values,control))for z in ('hot_joint','heat_proxy')],
            'mean load ratio',round(mean(a['heat_proxy']/b['heat_proxy']for a,b in zip(values,control)),5),flush=True)
def main():
    p=argparse.ArgumentParser()
    for k in ('sdk','source','settings','out'):p.add_argument('--'+k,type=Path,required=True)
    p.add_argument('--seed',type=int,default=3945561)
    p.add_argument('--count',type=int,default=150)
    p.add_argument('--kind',choices=('nominal','extended','flat'),default='extended')
    p.add_argument('--replay',type=Path)
    p.add_argument('--include',nargs='+',required=True)
    a=p.parse_args()
    dir=a.out.resolve();root=a.source.resolve();sdk=a.sdk.resolve()
    configs=json.loads(a.settings.resolve().read_bytes())
    replay=a.replay.resolve()if a.replay else None
    assert not dir.is_relative_to(root)and not dir.is_relative_to(sdk)
    sys.path.insert(0,str(root/'lateral'/'previous'))
    from check_motion import open_inputs
    open_inputs(root,sdk)
    from crosscheck import prepare
    from controller_f import Candidate
    from rig import Lab,Terrain
    from gentler import trial_type
    params=prepare()
    picks={k:trial_type(Candidate,configs[k])for k in a.include}
    conditions=list(generate(a.count,a.seed,a.kind))if replay is None else json.loads(replay.read_bytes())['conditions']
    dir.mkdir(parents=True,exist_ok=False)
    with(dir/'conditions.json').open('x')as f:
        json.dump(dict(kind=a.kind if not replay else 'supplied',seed=a.seed if not replay else None,
            parameters={k:configs[k]for k in picks},conditions=conditions),f,indent=2)
    cache=None;rows=[];start=time.monotonic()
    with (dir/'experiments.jsonl').open('x')as out:
        for i,d in enumerate(conditions):
            lab=Lab(Terrain(**d['terrain']),network=cache);cache=lab.net
            results={'factory':observe(lab,d,None),'published':observe(lab,d,Candidate(cache,params))}
            for k,make in picks.items():results[k]=observe(lab,d,make(cache,params))
            row=dict(i=i,tests=results)
            print(json.dumps(row,allow_nan=False,separators=(',',':')),file=out,flush=True)
            rows.append(row)
            if i<2 or i%5==4:print(i+1,'of',len(conditions),''.join('!'if s['fallen']else'+'if s.get('cleared',False)else'-'for s in results.values()),round(time.monotonic()-start,2),flush=True)
            del lab;gc.collect()
    report(rows)
if __name__=='__main__':main()
