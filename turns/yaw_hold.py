"""Paired angular tracking checks on unmodified simulator geometry."""
from pathlib import Path
import math,sys,time,json,gc
from statistics import mean,median
import yaw_lab as y
def cases(seed,n,mode):
    rng=y.np.random.default_rng(seed)
    for i in range(n):
        if mode=='period':
            yield dict(k=i,duration=[10.,20.,60.,90.,12.,19.,24.,30.][i%8],
                terrain={},settle=[4.,4.,4.,4.,3.12,5.63,4.6,6.3][i%8],kw={})
            continue
        terrain=dict(friction=round(float(rng.uniform(.59,1.26)),4),
            damping=round(float(rng.uniform(.88,1.125)),4),
            inertia_offset=round(float(rng.uniform(-.016,.041)),4),
            load=round(float(rng.uniform(0.,1.90)),4))
        duration=float(rng.choice([7.,8.,10.,12.5,13.,16.,20.,24.]))
        settle=round(float(rng.uniform(3.12,7.3)),2)
        kw=dict(noise=round(float(rng.uniform(0.,.0035)),6),lag=int(rng.choice([0,1,3,4,5,7,8,10,13,15])),seed=seed+11*i)
        yield dict(k=i,duration=duration,terrain=terrain,settle=settle,kw=kw)
def stats(rows):
    for name in rows[0]['metrics']:
        a=[q['metrics'][name] for q in rows]
        base=[q['metrics']['factory']for q in rows]
        ok=[v for v in a if not v['fallen']]
        print(name,len(a),len(ok),sum(v['yaw']<=0 for v in ok),sum(v['blocks']for v in ok),
             sum(v['w2']<=0 for v in ok),min((round(v['w2'],5)for v in ok),default='nan'),
             *[round(mean(abs(v[k]-t) for v in ok),6) if ok else '-' for k,t in [('yaw',.05),('vx',0),('vy',0),
               ('roll_pitch_rate',0),('peak_tilt',0),('joint_accel',0),('heat_proxy',0),('hot_joint',0)]],
             *[sum(not x['fallen'] and not y['fallen'] and x[k]>y[k]+1.e-6 for x,y in zip(a,base)) for k in ('hot_joint','heat_proxy')],flush=True)
def run(candidates,tag,inputs):
    base=y.prep()
    versions={'factory':None,'published':base}
    for q in candidates:
        versions[str(q['i'])]={**base,'r':y.np.array(q['p'])}
    with(tag/'conditions.json').open('x')as out:json.dump(inputs,out,indent=1)
    cache=None;rows=[];t=time.monotonic()
    with(tag/'pairs.jsonl').open('x')as out:
        for i,d in enumerate(inputs):
            lab=y.labmod.Lab(y.labmod.Terrain(**d['terrain']),settle=d['settle'],network=cache)
            cache=lab.net
            metrics={k:y.collect(lab,p,d['duration'],d['kw'],3.)for k,p in versions.items()}
            doc=dict(k=i,metrics=metrics)
            print(json.dumps(doc,allow_nan=False,separators=(',',':')),file=out,flush=True)
            rows.append(doc);del lab;gc.collect()
            if i<2 or i%5==4:print(i+1,round(time.monotonic()-t,1),flush=True)
    stats(rows)
if __name__=='__main__':
    folder,study,out,mode,n,seed,*ids=sys.argv[1:]
    origin=Path(folder).resolve();source=Path(study).resolve()
    tag=Path(out).resolve();tag.mkdir()
    candidates=[]
    with (source/'candidates.jsonl').open()as f:
        for l in f:
            q=json.loads(l)
            if str(q['i']) in ids:candidates.append(q)
    assert len(candidates)==len(set(ids))
    old=json.loads(Path('yaw-reference-64.json').read_bytes())
    y.init(origin)
    inputs=old if mode=='prior'else list(cases(int(seed),int(n),mode))
    run(candidates,tag,inputs)
