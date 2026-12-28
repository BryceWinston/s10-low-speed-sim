"""Recompute the calibration windows from archived coefficients."""
from fit import *
def verify(out,get):
    checks=[]
    for name,indices in [('precisionA',[0,345,907]),('balanceB',[0,1119,1457])]:
        grid=list(terrain_grid()if name=='precisionA'else dense_cases())
        method=rate if name=='precisionA'else judge
        weights=np.array([3.7,1.15,1.1,1.,1.16,.98,1.12,1.06,1.24,.97,.63,.59])
        sums={j:[]for j in indices}
        worst={j:0. for j in indices}
        for i,(terr,idle,sec,goal,options)in enumerate(grid):
            lab=Lab(terr,settle=idle)
            ref=metrics(lab,None,sec,goal,options)
            for j in indices:
                q=get(name,j)
                params=prepare();params['y']=np.asarray(q['y'])
                observed=metrics(lab,(params,q['g']),sec,goal,options)
                if observed is None:raise ValueError('Unexpected fall during calibration')
                row=observed[:15]+[observed[6]/ref[6],observed[7]/ref[7]]
                delta=float(np.max(np.abs(np.asarray(row)-np.asarray(q['samples'][i]))))
                worst[j]=max(worst[j],delta)
                sums[j].append(method(observed,ref,goal,i==0))
            print(name,i+1,'of',len(grid),flush=True)
            del lab;gc.collect()
        for j in indices:
            value=float(np.average(sums[j],weights=weights)+.29*max(sums[j]))
            r=dict(stage=name,index=j,score=value,archived=get(name,j)['cost'],max_metric_change=worst[j])
            print(r,flush=True);checks.append(r)
    with(out/'verification.json').open('x')as f:json.dump(checks,f,indent=2)
