"""Finite-amplitude periodic response identification for a virtual S10 only.
Estimate sensitivities of gait harmonics under perturbations, blend a
regularised local correction into the population search, and verify in the
actual simulator before accepting it.
"""
from periodic import *
from sandbox_motion import footstats
def assess(lab,p,c,seconds=4.,timing=None):
    fn=policy(p,lab.ready[1],29)
    m,trace=lab.test(c,seconds=seconds,control=fn,trace=True,**(timing or {}))
    if m['fallen']:
        return 90.,None,dict(fallen=True)
    m.update(footstats(lab,trace));q=trace['signals'];n=len(q)
    first=min(45,n//3);idx=np.arange(first,n)
    phase=idx*(.02*p[2]*2*pi)+p[18]
    t=(1.+idx)*.02
    goal=np.array(c)
    y=q[idx,:].copy()
    y[:,[0,1,3]]-=t[:,None]*goal
    y[:,11]-=c[2]
    A=np.column_stack([np.ones(len(t)),t-t.mean()]+[f(k*phase)for k in range(1,5)for f in (np.sin,np.cos)])
    fit=np.linalg.lstsq(A,y,rcond=None)[0]
    trim=y-A[:,:2]@fit[:2,:]
    weight=np.array([5.5,4.,10.,9.5,2.7,2.7,.32,.35,1.,.47,.47,.47])
    interest=[0,1,3]
    trend=fit[1,interest]
    means=fit[0,interest]
    rms=np.mean(trim**2,axis=0)**.5
    wake=max(m['hot_joint']-54.,0.)
    low=np.maximum(0.,.004-np.asarray(m['lift']))
    airtime=np.array(m['air'])
    v=np.r_[trend*[18.,25.,15.],means*[4.,4.,3.],fit[0,4:6]*2.,
            (fit[2:]*weight).ravel()*.66,
            np.maximum(.10-airtime,0.)*1.2, np.maximum(airtime-.44,0.)*.87,
            low*22.,.0006*m['heat_proxy'],.005*max(0.,m['heat_proxy']-163.),.003*wake,
            .00085*m['joint_accel'],1.15*m['contact_move']]
    path=q[:,interest]-goal[None]*((np.arange(n)+1)*.02)[:,None]
    stabilized=path[first:]
    score=math.sqrt(np.sum(v*v))+.60*np.linalg.norm(rms*weight)+.91*np.linalg.norm(np.maximum(.065-airtime,0.))
    score+=.92*max(0.,.003-min(m['lift']))*35+np.linalg.norm(path[-1,:]*[1.,1.,.9])
    m['swing']=rms[:4].tolist();m['trend']=(trend+goal).tolist()
    m['spin_rms']=float(np.mean(y[:,11]**2)**.5)
    m['path_rms']=np.sqrt(np.mean(stabilized**2,axis=0)).tolist()
    return float(score),v,m
def fit(axis,tag,start,seed,iterations,batch):
    lab=Lab()
    p0=read(start)[axis].copy()
    cmd=CASES[axis]
    ref=assess(lab,p0,cmd)
    assert ref[1]is not None
    rng=np.random.default_rng(seed);stamp=time.perf_counter()
    lo,hi=LO2.copy(),HI2.copy();lo[2]=.64
    std=SIG2.copy();std[2]*=.36;std[18]*=.35
    std[3]*=.68;std[4]*=.69;std[11]*=.7
    std[28:32]*=.50
    track=Path(tag+'.jsonl')
    radius=.068;gain=1.0
    with track.open('x')as out:
        for step in range(iterations):
            init=p0.copy();loss,base,ms=ref;n=len(p0);k=len(base)
            trial=radius*(1.0 if step%5 else 1.6)
            delta=trial*std
            W=[];R=[];top=loss;champ=init
            tick=0
            def probe(pos):
                nonlocal top,champ,ref,tick
                z=np.clip(pos,lo,hi)
                score,r,m=assess(lab,z,cmd)
                tick+=1
                if score<top:
                    ref=score,r,m;champ=z.copy();top=score
                return z,r
            # Learn the periodic response without differentiating contacts.
            for a in range(batch):
                v=rng.normal(size=n)
                if a%3==0:v[:18]=0.
                if a%5==1:v[18:]=0.
                if a%4==2:v*=rng.random(n)<.24
                if a%4==3:v[2:6]*=.12
                v*=delta
                x1,a1=probe(init+v)
                x2,a2=probe(init-v)
                if a1 is None or a2 is None:continue
                w=1./(1.+np.linalg.norm(a1-a2)*.85)
                W.append((x1-x2)/delta*w)
                R.append((a1-a2)*w)
            if len(W)<4:break
            J=np.linalg.lstsq(np.array(W),np.array(R),rcond=.095)[0].T
            U,S,Vt=np.linalg.svd(J,full_matrices=False)
            for penalty in (.012,.04,.10,.22):
                move=Vt.T@((-S/(S*S+penalty**2))*(U.T@base))
                move=move*min(1.,7.*gain/max(.001,np.linalg.norm(move)))
                for lr in (1.,.5,.2,1.45):
                    probe(init+delta*move*lr)
            # Also test front runners away from a one-sided linearization.
            if top<loss:
                direction=champ-init
                for u in (.75,1.25,1.6):probe(init+direction*u)
            p0=champ
            if top>loss-.0004:
                radius=max(.005,radius*.72);gain=max(.35,gain*.8)
            else:
                radius=min(.091,radius*1.04);gain=min(1.35,gain*1.09)
            win=ref[-1]
            print(json.dumps(dict(i=step,p=p0.tolist(),score=win,cost=top,cmd=cmd,trial=tick,radius=trial)),file=out,flush=True)
            print(step,round(top,4),np.round(win['trend'],4),np.round(win['swing'],4),round(win['spin_rms'],4),round(win['heat_proxy'],1),round(time.perf_counter()-stamp,1),flush=True)
if __name__=='__main__':fit(sys.argv[1],sys.argv[2],sys.argv[3],int(sys.argv[4]),int(sys.argv[5]),int(sys.argv[6]))
