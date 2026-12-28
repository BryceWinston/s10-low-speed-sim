"""Full coefficient searches. Use run.py to validate the fixed inputs."""
from pathlib import Path
from dataclasses import asdict
import math,hashlib,numpy as np,os,time,gc,json
from measure import GainTrial,Lab,Terrain,prepare
from periodic import SIG2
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
def terrain_grid():
    cases=[(.05,10.,4.,1.,1.,None,0.,0,.0),(.05,8.,4.6,.66,.96,.027,1.20,6,.0017),
       (.05,9.,3.86,1.18,1.06,-.009,.78,10,.0012),(.05,9.,4.8,.79,.94,-.018,.07,11,.0004),
       (.05,7.,4.4,.92,1.01,.014,.95,14,.0024),(.05,10.,3.6,1.,1.,.026,.78,0,.0),
       (.05,8.,4.,.90,1.07,.0,1.56,8,.0007),(.05,7.6,6.2,1.19,.94,.033,.27,9,.0021),
       (.05,8.4,5.2,.64,1.11,-.004,.98,5,.0015),(.05,8.,3.8,1.03,1.01,-.014,.1,0,.0014),
       (.036,8.,4.,1.,1.,None,0.,0,.0),(.066,8.,4.,1.,1.,None,0.,0,.0)]
    for i,(s,t,r,f,d,offset,load,lag,noise) in enumerate(cases):
        yield Terrain(friction=f,damping=d,inertia_offset=offset,load=load),r,t,s,dict(lag=lag,noise=noise,seed=71729+i)

def metrics(lab,cfg,seconds,target,env):
    a=GainTrial(lab.net,cfg[0],'y',cfg[1]) if cfg is not None else None
    s,t=lab.test((0.,target,0.),seconds,control=a,stop=1.6,trace=True,**env)
    if s['fallen']:return None
    n=round(seconds*50)
    track=t['signals'][:n,[0,1,3]]
    delta=track-track[:1]
    expected=np.column_stack([np.zeros(n),target*(np.arange(n)+1)/50,np.zeros(n)])
    error=np.sqrt(np.mean((track-expected)**2,axis=0))
    segments=np.diff(np.vstack([np.zeros((1,3)),track[99::100]]),axis=0)/2.
    sq=(np.asarray(t['torque'])[:n*20]**2).mean(0)
    return ([s[k]for k in ('vx','vy','yaw','peak_tilt','roll_pitch_rate','joint_accel','hot_joint','heat_proxy','stop_speed','stop_spin')]+
       [float(q)for q in error]+[float(segments[:,1].min()),float(segments[:,1].std())]+list(map(float,sq)))

def rate(row,base,speed,special):
    x,y,r,tilt,roll,acc,high,total,still,spin,hx,hy,hr,lowest,spread=row[:15]
    top=high/base[6];allq=total/base[7]
    yaw=abs(r);forward=abs(x);err=abs(y-speed)
    load_penalty=1.1*top+.67*allq+21*max(0.,top-.93)+18*max(0.,allq-.84)
    smooth=.012*acc+3.4*roll+3.3*tilt+6.5*spread
    motion=85*err+39*forward+52*yaw+102*max(0.,err-.0032)
    path=3.8*hx+3.5*hy+4.4*hr+22*(still+spin)
    if special:motion+=110*max(0.,err-.00065)+81*max(0.,forward-.0007)+75*max(0.,yaw-.00055)
    if lowest<.015:motion+=.9+60*max(0.,-lowest)
    return float(load_penalty+smooth+motion+path)

def explore(name,n,seed,ROOT,initial):
    start=time.monotonic()
    cases=list(terrain_grid() if name=="precisionA" else dense_cases());net=None;labs=[];baselines=[]
    for terr,idle,sec,goal,opts in cases:
        lab=Lab(terr,settle=idle,network=net);net=lab.net;labs.append(lab)
        baselines.append(metrics(lab,None,sec,goal,opts))
    assert all(q is not None for q in baselines)
    c,g=map(np.asarray,initial);params=prepare()
    data=ROOT/(name+'-grid.json')
    with data.open('x')as file:
        json.dump(dict(cases=[[asdict(e),h,t,s,z]for e,h,t,s,z in cases],stock=baselines,
          seed=int(seed),start=c.tolist(),feedback=g.tolist()),file,indent=2,allow_nan=False)
    print('grid',len(cases),round(time.monotonic()-start,2),flush=True)
    rng=np.random.default_rng(seed)
    lo=np.array([.0001,.01,.022,-3.,-3.,.18,.22,.00010])
    hi=np.array([.59,1.61,.53,3.,3.3,2.5,3.4,.0065])
    sigma=np.array([.063,.21,.074,.62,.62,.45,.54,.00105])
    weights=np.array([3.7,1.15,1.1,1.,1.16,.98,1.12,1.06,1.24,.97,.63,.59])
    elite=[];best=1.e9;complete=0
    with (ROOT/(name+'.jsonl')).open('x')as file:
        for k in range(n):
            if k<=4:
                q=c.copy();z=g.copy()
                if k:z[1]*=[.71,1.18,1.38,.47][k-1]
            else:
                loc=min(len(elite),int(rng.choice([1,1,2,4,7,14,27])))
                parent=elite[int(rng.integers(max(1,loc)))] if loc else (0,0,c,g)
                q,z=parent[2].copy(),parent[3].copy()
                if k%23==0:q=c.copy()
                if k%17==0:z=g.copy()
                if k%7==1 and len(elite)>1:
                    sibling=elite[int(rng.integers(len(elite)))];a=rng.uniform(-.29,1.22)
                    q+=a*(sibling[2]-q);z+=a*(sibling[3]-z)
                if k%4 not in (0,1)or k%9==0:
                    scale=rng.choice([.046,.07,.12,.166,.3,.45,.64])
                    mask=(rng.random(len(z))<rng.uniform(.18,.93))
                    z=np.clip(z+mask*rng.normal(size=len(z))*sigma*scale,lo,hi)
                if k%4!=3:q=perturb(rng,q,200+k,float(rng.choice([.02,.044,.079,.132,.21,.32,.48])))
            params['y']=q
            observed=[];costs=[];score=1.e8
            for j,(env,idle,sec,goal,options)in enumerate(cases):
                v=metrics(labs[j],(params,z),sec,goal,options)
                if v is None:break
                costs.append((rate if name=="precisionA" else judge)(v,baselines[j],goal,j==0))
                observed.append([*v[:15],v[6]/baselines[j][6],v[7]/baselines[j][7]])
                if k>4 and j==0 and (abs(v[1]-goal)>.0045 or abs(v[0])>.005 or abs(v[2])>.006 or v[4]>.18):break
                if len(elite)>=22 and j>=1:
                    estimate=(np.dot(costs,weights[:j+1])+2.36*sum(weights[j+1:]))/sum(weights)+.29*max(costs)
                    if estimate>=elite[-1][0]:break
            if len(costs)==len(cases):
                score=float(np.average(costs,weights=weights)+.29*max(costs))
                complete+=1
                elite.append((score,k,q.copy(),z.copy()));elite.sort(key=lambda a:a[:2]);elite=elite[:26]
                if score<best:
                    best=score
                    print('best',k,round(best,5),np.round(observed[0][:3],6),
                          'max abs y error',round(max(abs(row[1]-.05)for row in observed[:10]),5),
                          'peak and total',round(max(row[-2]for row in observed),4),round(max(row[-1]for row in observed),4),flush=True)
            print(json.dumps(dict(k=k,cost=score,y=q.tolist(),g=z.tolist(),samples=observed),allow_nan=False,separators=(',',':')),file=file)
            if k%16==0:
                file.flush();gc.collect()
                print('step',k,'complete',complete,'wall',round(time.monotonic()-start,1),flush=True)
    print('final',elite[0][:2])
def dense_cases():
    grid=[
      (.05,12.,4.,1.,1.,None,0.,0,0.),
      (.05,10.,4.6,1.09,.869,-.009,2.21,7,.0018),
      (.05,8.8,3.8,.99,.895,.001,2.16,1,.0025),
      (.05,8.2,4.4,.61,1.075,-.013,.75,10,.0012),
      (.05,8.,4.8,1.21,1.03,.034,.14,12,.0004),
      (.05,10.,4.8,.75,1.15,.031,1.87,15,.003),
      (.05,8.,6.4,1.15,.948,-.012,1.81,9,.002),
      (.05,8.,4.,.72,.943,.007,1.12,4,.0018),
      (.05,36.,4.,1.,1.,None,0.,0,.0),
      (.05,14.,4.,.887,1.04,None,.75,3,.0006),
      (.036,7.,4.,1.,1.,None,0,.0,.0),
      (.065,7.,4.,1.,1.,None,0,.0,.0)]
    for i,(s,t,r,f,d,off,v,l,sigma)in enumerate(grid):
        terrain=Terrain(friction=f,damping=d,inertia_offset=off,load=v)
        yield terrain,r,t,s,dict(lag=int(l),noise=sigma,seed=3513870+37*i)

def judge(row,base,speed,special):
    x,y,r,tilt,roll,acc,high,total,still,spin,hx,hy,hr,lowest,spread=row[:15]
    top=high/base[6];allq=total/base[7]
    load=.89*top+.7*allq+11.*max(0.,top-.90)+8*max(0.,top-1.)+14*max(0.,allq-.84)
    err=abs(y-speed)
    motion=87*err+41*abs(x)+56*abs(r)+98*max(0.,err-.004)
    path=5.8*hx+4.6*hy+7.*hr+23*(still+spin)
    if special:
        motion+=142*max(0,err-.00056)+98*max(0,abs(x)-.00066)+140*max(0,abs(r)-.00053)
    if lowest<.015:motion+=1.+52*max(0.,-lowest)
    smooth=.012*acc+3.*roll+2.8*tilt+7*spread
    return float(load+motion+path+smooth)
