"""Select simulator-only yaw coefficients with a long, quiet reference turn.
Feedback law is unchanged. Only the 54 numbers in the positive turn change.
"""
from pathlib import Path as P
import sys,time,json,math,gc
from statistics import mean
import yaw_lab as lab
from initial_profiles import pool
def scenarios():
    for seed,params in enumerate([
        (19.6,4.,None,1.,1.,0.,0.,0),
        (7.2,3.91,.004,.83,1.078,1.71,.0026,12),
        (8.5,5.61,-.014,1.17,.90,.18,.0018,8),
        (7.1,5.05,.028,.67,.97,1.1,.00051,2),
        (6.3,6.4,.026,1.08,1.04,1.88,.0022,5),
        ]):
        dur,wait,b,f,d,l,a,k=params
        t={'damping':d,'friction':f,'load':l}
        if b is not None:t['inertia_offset']=b
        yield dict(duration=dur,settle=wait,terrain=t,kw=dict(seed=11872291+seed*63,lag=k,noise=a))
def score(z,ref,nominal):
    if z['fallen']or z['yaw']<=0:return 100.
    rate=abs(z['yaw']-.05);drift=math.hypot(z['vx'],z['vy'])
    cost=29.*rate+16.*drift+4.*z['rms']+1.2*z['peak']+2.2*z['lateral']
    shake=z['wobble']*.66+1.7*z['roll_pitch_rate']+.96*z['peak_tilt']+.0018*z['joint_accel']
    contact=1.4*z['slip']+41.*max(0.,.002-z['minheight'])+1.25*max(0.,.055-z['minair'])
    thermal=.0011*z['heat_proxy']+.003*z['hot_joint']
    if not ref['fallen']:thermal+=.007*max(0.,z['heat_proxy']-ref['heat_proxy'])+.012*max(0.,z['hot_joint']-ref['hot_joint'])
    margin=25.*max(.019-z['w2'],0.)+5.*max(.0,-z['w1'])
    if nominal:
        cost+=30.*rate+26.*drift+14.*max(.0,z['lateral']-.018)+6.*max(.0,z['rms']-.024)
        shake+=1.9*max(.0,z['wobble']-.124)+1.5*max(.0,z['roll_pitch_rate']-.128)
        thermal+=.004*max(.0,z['heat_proxy']-107.)
    return cost+shake+thermal+margin+contact+1.72*z['ending']+.35*z['stop_spin']
def train(output,origin,n,seed):
    out=P(output).resolve();out.mkdir()
    seeds=pool();lab.init(P(origin).resolve())
    np=lab.np;rng=np.random.default_rng(seed)
    default=lab.prep();lo,hi,std=lab.limits
    assert np.array_equal(default['r'],seeds[0])
    lo=lo.copy();hi=hi.copy();std=std.copy()
    lo[2]=.79;hi[2]=1.13;std[2]=.056
    std[:2]*=.39;std[18]*=.34;std[19:25]*=.37;std[28:34]*=.51
    initial=[np.array(q,float)for q in seeds.values()]
    neutral=np.array(seeds[0])
    for i,other in seeds.items():
        if i==0:continue
        for fraction in (.13,.36,.62,.84):
            point=(1.-fraction)*neutral+fraction*np.array(other)
            initial.append(point)
            point=point.copy();point[2]=neutral[2];initial.append(point)
    cases=list(scenarios())
    with (out/'conditions.json').open('x')as f:json.dump(cases,f,indent=1)
    setup=[];shared=None
    for row in cases:
        env=lab.labmod.Lab(lab.labmod.Terrain(**row['terrain']),settle=row['settle'],network=shared)
        shared=env.net
        before=lab.collect(env,None,row['duration'],row['kw'])
        setup.append((env,row,before))
    archive=[];start=time.monotonic()
    # Keep distinct compromises between the low-noise turn and perturbed
    # tests. Vary the parent selection preference, not the dynamics.
    def select():
        k=int(rng.choice([0,0,0,1,2,3]))
        chosen=sorted(archive,key=lambda p:p[2][k])
        return chosen[min(len(chosen)-1,int(rng.random()**2.1*min(14,len(chosen))))][1]
    with (out/'candidates.jsonl').open('x')as f:
        for step in range(n):
            if step<len(initial):v=initial[step]
            else:
                v=select().copy()
                if step%9==2:
                    early=rng.integers(len(initial));v=initial[early].copy()
                if step%7 in (0,3):
                    v+=rng.uniform(.12,.61)*(select()-select())
                if step%13==1:v=.25*select()+.75*v
                if step%15==4:
                    a,b=[(18,25),(3,7),(9,14),(25,34),(34,54)][int(rng.integers(5))]
                    v[a:b]=select()[a:b]
                rate=rng.uniform(.01,.165)*max(.16,1.-.82*step/n)
                mask=rng.random(len(v))<rng.uniform(.035,.35)
                v+=std*rate*mask*rng.standard_normal(len(v))
                if step%8==5:
                    idx=int(rng.choice([2,4,7,8,11,13,15,17,18,19,20,21,22,27,29,32,33]))
                    v[idx]+=std[idx]*rng.normal()*.055
                if step%12==0:v[2]=neutral[2]+rng.normal()*.003
                v=np.minimum(hi,np.maximum(lo,v))
            metrics=[];vals=[];weights={**default,'r':v}
            for ix,(env,row,orig)in enumerate(setup):
                rec=lab.collect(env,weights,row['duration'],row['kw'])
                q=score(rec,orig,ix==0)
                rec.pop('joint',None);metrics.append(rec);vals.append(q)
                if step>=len(initial)and (rec['fallen'] or q>archive[0][2][0]*(1.55 if ix==0 else 2.35)):break
            a,b,c=vals[0],mean(vals[1:]or vals),max(vals)
            loss=.31*a+.54*b+.15*c+20.*(len(setup)-len(vals))
            if len(setup)==len(vals) and not any(np.array_equal(v,t[1])for t in archive):
                archive.append((step,v.copy(),(loss,.82*a+.18*b,.16*a+.84*b,.39*c+.36*b+.25*a),metrics))
                archive.sort(key=lambda q:q[2][0]);archive=archive[:58]
            print(json.dumps(dict(i=step,p=v.tolist(),loss=loss,scores=vals,tests=metrics),separators=(',',':'),allow_nan=False),file=f,flush=True)
            if step<3 or step%10==9:
                number,params,losses,tests=archive[0]
                print(step+1,round(time.monotonic()-start,2),'best',number,round(losses[0],6),
                      *[round(tests[0][key],6)for key in ('yaw','lateral','wobble','rms','peak_tilt','heat_proxy')],flush=True)
                gc.collect()
if __name__=='__main__':train(sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]))
