"""One additional local search to reduce concentrated loads.
The maximum motor mean squared torque is a design proxy, not a temperature.
"""
import sys,math,time
from crosscheck import *
def compact(lab,p,seconds,c):
    f=Candidate(lab.net,p);m,x=lab.test(c,seconds,control=f,stop=1.5,trace=True)
    if m['fallen']:return 1000.,m
    n=round(seconds*50)
    expected=np.arange(1,n+1)[:,None]*.02*np.asarray(c)
    delta=x['signals'][:n,[0,1,3]]-expected
    rms=np.sqrt(np.mean(delta**2,axis=0));hv=m['hot_joint']
    m['residual_rms']=rms.tolist()
    m['turn_rms']=float(np.mean(x['signals'][:n,11]**2)**.5)
    m.update(footstats(lab,dict(poses=x['poses'][:n])))
    velocity=np.abs(delta[-1])/seconds
    hot_penalty=.026*hv+.048*max(0,hv-30.)
    heat=.0018*m['heat_proxy']
    motion=(rms*[3,5,4]).sum()+(velocity*[9,13,7]).sum()
    load=1.5*m['vertical']+.6*m['roll_pitch_rate']+m['turn_rms']*.28
    steps=max(0.,.049-min(m['air']))*2.+max(0.,.0035-min(m['lift']))*65
    return float(hot_penalty+heat+motion+load+steps),m
def vary(output,num,seed,tag='y'):
    rng=np.random.default_rng(seed);src=prepare();base=src[tag].copy();p=src.copy()
    lab=Lab();c=vector(tag)
    c1=np.array([.013,.022,.005,.0024,.009,.12,.022,.007,.014,.002,.003,.011,.027,.006,.0025,.0012,.003,.003,.035,.051,.013,.0015,.021,.002,.018,.002,.002,.002])
    st=time.monotonic()
    top=[]
    with Path(output+'.jsonl').open('x')as f:
        for i in range(num):
            x=base.copy()
            if i and i<25:
                k=[0,7,8,4][(i-1)//6];x[k]+=(-3,-2,-1,1,2,3)[(i-1)%6]*c1[k]*.49
            elif i:
                if i>90 and i%4:
                    x=top[int(rng.integers(min(7,len(top))))][2].copy()
                spread=rng.uniform(.1,.64)if i>90 and i%4 else rng.uniform(.3,1.25)
                shifts=c1*rng.normal(size=28)*spread
                if i%3:shifts*=rng.random(28)<.26
                shifts[0]-=rng.uniform(0,.025)*spread
                x[:28]+=shifts
                x[0]=float(np.clip(x[0],-.025,.080))
                x[2]=float(np.clip(x[2],.72,1.3))
                x[3]=float(np.clip(x[3],.02,.09))
            p[tag]=x
            val,m=compact(lab,p,8.,c)
            top.append((val,i,x));top.sort(key=lambda r:r[0]);top=top[:25]
            print(json.dumps(dict(i=i,p=x.tolist(),axis=tag,score=m,cost=val)),file=f,flush=True)
            if i%40==0 or i==top[0][1]:
                print(i,round(val,5),np.round([m[k]for k in ('vx','vy','yaw','hot_joint','heat_proxy')],4),round(time.monotonic()-st,1),flush=True)
def shortlist(names,out):
    coeff=prepare()
    choices=[json.loads(l)for q in names.split(',')for l in Path(q+'.jsonl').read_text().splitlines()]
    best=sorted(choices,key=lambda v:v['cost'])
    p=coeff.copy();a=best[0]['axis']
    labs=[(Lab(),10.),(Lab(),22.),(Lab(Terrain(friction=.8)),8.),(Lab(Terrain(friction=1.15)),8.),(Lab(Terrain(load=1.1)),8.)]
    with Path(out+'.jsonl').open('x')as f:
        for i,row in enumerate([choices[0]]+best[:29]):
            p[a]=np.array(row['p'])
            tests=[compact(r,p,n,vector(a))for r,n in labs]
            vals=[q for q,m in tests];avg=.5*vals[0]+.30*vals[1]+.20*np.mean(vals[2:])
            score=avg+.27*max(vals[2:])
            record=dict(i=i,cost=score,results=[m for q,m in tests],axis=a,p=row['p'],source=row['i'])
            print(json.dumps(record),file=f,flush=True)
            print(i,round(score,4),np.round([m['hot_joint']for q,m in tests],2),np.round([m['vy']for q,m in tests],4),flush=True)
if __name__=='__main__':
    if sys.argv[1]=='vary':vary(sys.argv[2],int(sys.argv[3]),int(sys.argv[4]),sys.argv[5])
    else:shortlist(sys.argv[2],sys.argv[3])
