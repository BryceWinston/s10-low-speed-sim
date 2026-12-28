"""Re-evaluate the selected history and run optional new offline searches.
Any new search requires an explicit seed and a new output directory.
This program uses only the local, unmodified simulation SDK.
"""
from pathlib import Path
import json,sys,os,gzip,math,time,argparse
from check_motion import HERE,open_inputs,seed

def load():
    with gzip.open(HERE/'lateral-history.jsonl.gz','rt',encoding='utf8')as f:return list(map(json.loads,f))
def resolve():
    params=prepare()
    params['y']=np.array(load()[1]['p'])
    return params,1
def run(lab,params,axis,seconds=7.,size=.05,kwargs=None):
    goal=vector(axis,size)
    ctrl=None if params is None else Candidate(lab.net,params)
    m,d=lab.test(goal,seconds=seconds,control=ctrl,stop=1.,trace=True,**(kwargs or {}))
    return features(lab,d,m,seconds,goal)
def perturb(g,x,t,step):
    v=x.copy()
    scaling=np.array([.008,.021,.044,.002,.009,.14,.033,.0065,.009,.0018,.0015,.016,.028,.005,.004,.0012,.0025,.004,.045,.035,.033,.0012,.016,.0018,.024,.002,.002,.002])
    width=np.r_[scaling,SIG2[28:]*.092]
    if t<61:
        k=[0,1,2,3,4,7,8,9,10,12,13,14,15,16,17][(t-1)//4]
        v[k]+=width[k]*[.32,-.32,.79,-.79][(t-1)%4]
    else:
        mask=g.random(len(x))<g.choice([.038,.076,.14,.12,.09,.23,.55])
        if not np.any(mask):mask[int(g.integers(0,len(x)))]=True
        v+=width*g.normal(size=len(x))*mask*step
        if t%8==0:v[0]-=step*.004
    v[:5]=np.clip(v[:5],[-.04,.395,.72,.02,.122],[.08,.86,1.38,.104,.34])
    return v
def metric(lab,p,axis,t,s,q,feedback):
    body=GainTrial(lab.net,p,axis,feedback)
    goal=vector(axis,s)
    measures,trace=lab.test(goal,seconds=t,control=body,stop=1.,trace=True,**q)
    return features(lab,trace,measures,t,goal)
def explore(axis,n,seed,name):
    os.environ['HEADLESS_FIT']='1'
    start=time.monotonic()
    cases=design()
    labs={x:Lab(x)for x,_,_,_ in cases}
    base=[run(labs[env],None,axis,t,s,q)for env,t,s,q in cases]
    init,_=resolve();published=prepare()
    p0=init[axis].copy()
    typ=axis=='y'
    g0=np.array(DEFAULTS if typ else [.29,.57,.20,1.,1.])
    gt=np.array([.11,.31,.11,.65,.64,.43,.83,.0012][:len(g0)])
    lo=np.array([.0,0.,.014,-2.,-2.,.18,.26,.00035][:len(g0)])
    hi=np.array([.64,1.65,.45,4.,4.,2.1,3.,.008][:len(g0)])
    rng=np.random.default_rng(seed);pool=[]
    weights=np.array([2.6,1.,1.12,1.,1.04,1.15,.68,.47])
    with (trials/(name+'.jsonl')).open('x')as f:
        for ite in range(n):
            if ite<2:
                p=(published[axis]if ite==0 else p0).copy();g=g0.copy()
            elif ite<11:
                p=p0.copy();g=g0.copy();g[:3]=[(0.,0.,.12),(.05,.04,.1),(.0,.35,.046),(.35,.01,.037),(.205,.176,.05),(.1,.24,.22),(.018,.145,.36),(.01,.023,.064),(.27,.14,.16)][ite-2]
            else:
                m=min(len(pool),int(rng.choice([1,1,2,4,7,13,18])))
                root=pool[int(rng.integers(m))]
                p,g=root[2].copy(),root[3].copy()
                if ite%13==0:p=p0.copy()
                if ite%6==0:
                    v=pool[int(rng.integers(len(pool)))]
                    alpha=rng.uniform(-.16,.86)
                    g+=alpha*(v[3]-g);p+=alpha*(v[2]-p)
                if ite%3<2:
                    rate=rng.choice([.23,.12,.033,.07,.36,.67])
                    g+=gt*rate*rng.normal(size=len(g))*(rng.random(len(g))<rng.uniform(.17,.88))
                    g=np.clip(g,lo,hi)
                if ite%3!=0:p=perturb(rng,p,ite+200,float(rng.choice([.034,.07,.11,.17,.22,.4])))
            init[axis]=p
            scores=[];obs=[];value=9999.
            for j,(env,t,s,q)in enumerate(cases):
                trial=metric(labs[env],init,axis,t,s,q,g)
                if not trial:break
                cost,stats=assess(trial,base[j],j==0)
                x,y,r,w,a,one,allq,tilt=stats
                cost+=22*abs(r)+15*abs(x)+26*abs(abs(y)-s)+9*max(0,one-.98)
                cost+=.05*max(0,w-.11)*100
                scores.append(cost);obs.append(stats)
                if ite>=11 and j==0 and (abs(abs(y)-s)>.006 or abs(r)>.009 or abs(x)>.006 or w>.19):break
                if len(pool)>=15 and j>=2 and np.dot(weights[:j+1],scores)/weights.sum()+.24*max(scores)>pool[-1][0]:break
            if len(scores)==len(cases):
                value=float(np.average(scores,weights=weights)+.24*max(scores))
                pool.append((value,ite,p.copy(),g.copy()));pool.sort(key=lambda z:z[:2]);pool=pool[:24]
                if pool[0][1]==ite:
                    print('best',ite,round(value,4),np.round(obs[0][:4],5),round(max(v[5]for v in obs),4),round(max(abs(v[2])for v in obs),5),flush=True)
            print(json.dumps(dict(i=ite,axis=axis,score=value,feedback=g.tolist(),p=p.tolist(),cases=obs),allow_nan=False,separators=(',',':')),file=f)
            if ite%24==0:
                f.flush();print('step',ite,len(pool),round(time.monotonic()-start,2),flush=True)
    if pool:print('final',pool[0][:2])

def rerun(out,ids):
    os.environ['HEADLESS_FIT']='1'
    cases=design();labs={x:Lab(x) for x,_,_,_ in cases}
    baseline=[run(labs[env],None,'y',t,s,opts)for env,t,s,opts in cases]
    params=prepare();rows=load()
    logs=[]
    for index in ids:
        data=rows[index];params['y']=np.asarray(data['p'])
        records=[]
        for k,(env,t,s,opts)in enumerate(cases[:len(data['cases'])]):
            result=metric(labs[env],params,'y',t,s,opts,data['feedback'])
            if result is None:raise ValueError('Unexpected fall at '+str(index))
            _,stats=assess(result,baseline[k],k==0)
            records.append(stats)
        delta=float(np.max(np.abs(np.array(records)-np.array(data['cases']))))if records else None
        logs.append(dict(index=index,recorded_windows=len(records),max_abs_difference=delta))
        print(logs[-1],flush=True)
    with (out/'comparison.json').open('x')as f:json.dump(logs,f,indent=2)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--base',type=Path,required=True)
    parser.add_argument('--sdk',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--verify',type=int,nargs='+')
    parser.add_argument('--seed',type=int)
    parser.add_argument('--candidates',type=int,default=1296)
    options=parser.parse_args()
    root=options.base.resolve();trials=options.out.resolve()
    open_inputs(root,options.sdk.resolve());seed(root)
    import numpy as np
    from measure import Lab,vector,Candidate,GainTrial,assess,design,features,prepare
    from controller_f import DEFAULTS
    from periodic import SIG2
    if options.verify is not None:
        if any(i<0 or i>=1296 for i in options.verify):raise ValueError('Index out of bounds')
        trials.mkdir(parents=True,exist_ok=False)
        rerun(trials,options.verify)
    elif options.seed is not None:
        if options.candidates<1:raise ValueError('Invalid size')
        trials.mkdir(parents=True,exist_ok=False)
        explore('y',options.candidates,options.seed,'new_search')
    else:parser.error('Choose --verify indices or --seed an_integer')
