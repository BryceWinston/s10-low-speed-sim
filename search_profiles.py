"""Self-contained bounded covariance adaptation on simulated tasks."""
from motion_fit import *
from math import log
def start(axis):
    if axis=='y':p=next(r['p'] for r in load(['lateralA'])if r['i']==103)
    elif axis=='yn':
        p=next(r['p']for r in load(['lateralA'])if r['i']==103)
        p[4]=.328;p[8]=.072;p[12]=.23;p[6]=.08
    else:
        p=next(r['p']for r in load(['lateralA'])if r['i']==103)
        p[4]=.295;p[8]=.03;p[12]=.24;p[3]=.046;p[11]=0.
    p=normalize(p);p[19]=.35
    return p
def evolve(take,initial,levels,noise,seed,count=18,low=LOW,high=HIGH,scale=SIGMA):
    n=len(initial);basis=np.eye(n);sig=noise;center=initial.copy()
    rng=np.random.default_rng(seed);nkeep=count//3
    weights=np.array([log(nkeep+.5)-log(i+1)for i in range(nkeep)])
    weights/=weights.sum();mu=1./(weights@weights)
    pc=np.zeros(n);ps=np.zeros(n)
    cs=(mu+2.)/(n+mu+5);cc=(4+mu/n)/(n+4+2*mu/n)
    c1=2/((n+1.3)**2+mu);cm=min(1-c1,2*(mu-2+1/mu)/((n+2)**2+mu))
    expect=math.sqrt(n)*(1-1./(4*n)+1./(21*n*n))
    elite=(1.e8,initial.copy(),None)
    losses=0;step=0
    for gen in range(levels):
        eig,Q=np.linalg.eigh(basis)
        root=np.sqrt(np.maximum(.01,eig));R=(Q*root)@Q.T;inv=(Q/root)@Q.T
        points=rng.normal(size=(count//2,n))@R
        points=np.vstack([points,-points])
        trial=[np.clip(center+y*(scale*sig),low,high)for y in points]+[np.clip(center,low,high)]
        pool=[]
        for i,x in enumerate(trial):
            value,s=take(x,gen,i);pool.append((float(value),x,s))
        pool.sort(key=lambda r:r[0])
        if pool[0][0]<elite[0]:elite=pool[0];losses=0
        else:losses+=1
        yield gen,sig,pool[0],elite
        Z=np.array([(z[1]-center)/(sig*scale)for z in pool[:nkeep]])
        y=weights@Z;center+=sig*scale*y;step+=1
        ps=(1-cs)*ps+math.sqrt(cs*(2-cs)*mu)*(inv@y)
        norm=np.linalg.norm(ps);live=norm/math.sqrt(1.-(1.-cs)**(2*step))<(1.4+2/(n+1))*expect
        pc=(1-cc)*pc+math.sqrt(cc*(2-cc)*mu)*y*live
        delta=np.outer(pc,pc)+(1.-float(live))*cc*(2-cc)*basis
        basis=(1-c1-cm)*basis+c1*delta+cm*((Z.T*weights)@Z)
        basis=(basis+basis.T)*.5
        sig=max(.008,min(1.,sig*math.exp((norm/expect-1)*cs/1.25)))
        if losses>=10:
            center=elite[1].copy();sig=max(sig*.62,.015);ps*=0;pc*=0;losses=0;step=0
def run_evolution(axis,tag,n,seed,sigma,origin=None,stage=0):
    lab=Lab()
    p=start(axis)if not origin else normalize(load(origin.split(','))[0]['p'])
    now=time.perf_counter();cmd=CASES[axis]
    high=HIGH.copy();high[19]=1.6;high[20]=.64
    low=LOW.copy();low[19]=-.05;low[20]=-.26
    if axis[0]=='r':low[3]=.0
    with Path(tag+'.jsonl').open('x')as f:
        def take(x,g,k):
            m=run(lab,x,cmd,4.+stage*1.5)
            cost=scores(m,cmd,stage)
            return cost,m
        for g,sig,win,champ in evolve(take,p,n,sigma,seed,low=low,high=high):
            val,p,m=win
            print(json.dumps(dict(i=g,p=p.tolist(),cmd=cmd,cost=val,score=m,sigma=sig)),file=f,flush=True)
            if g%6==0 or g==n-1:
                z=champ[2];print(g,round(sig,4),round(champ[0],4),np.round(z.get('trend',[]),4),round(z.get('heat_proxy',0)),round(time.perf_counter()-now,2),flush=True)
if __name__=='__main__':
    run_evolution(sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]),float(sys.argv[5]),sys.argv[6] if len(sys.argv)>6 else None,int(sys.argv[7])if len(sys.argv)>7 else 0)
