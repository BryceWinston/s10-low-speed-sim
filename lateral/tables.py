"""Create human-readable tables from the two independent simulator paths."""
from pathlib import Path
import argparse,json,math
from report import regression,held,rows,table
def diff(a,b):
    if isinstance(a,dict):
        assert set(a)==set(b)
        return max([diff(a[k],b[k])for k in a]or [0.])
    if isinstance(a,list):
        assert len(a)==len(b)
        return max([diff(u,v)for u,v in zip(a,b)]or [0.])
    if isinstance(a,(int,float)):return abs(a-b)
    assert a==b
    return 0.
def export(full,suite,extra,dst,tol):
    dst.mkdir(parents=True,exist_ok=False)
    data=rows(suite/'holdout.jsonl')
    config=json.loads((suite/'holdout-setup.json').read_bytes())
    independent=rows(extra/'observed.jsonl')
    assert len(data)==len(independent)==len(config['inputs'])==158
    conditions=[]
    effort=[]
    gap=0.
    for r,v,params in zip(data,independent,config['inputs']):
        assert r['name']==v['name']==params[0] and r['i']==v['i']
        name,t,idle,sec,g=params
        assert t['obstacle'] is None
        conditions.append((name,idle,sec,t['load'],t['damping'],t['friction'],t['inertia_offset'],
           g.get('lag',0),g.get('noise',0),g.get('seed','')))
        gap=max(gap,diff(r['values']['gyro3'],v['values']),diff(r['values']['base'],v['factory']))
        assert len(v['original'])==len(v['proposed'])==16
        for key,f in [('original','factory'),('proposed','values')]:
            joint=v[key]
            assert min(joint)>=0. and all(math.isfinite(s)for s in joint)
            maximum,total=v[f]['rate'][3:5]
            assert abs(max(joint)-maximum)<1.e-7 and abs(sum(joint)-total)<1.e-7
        for j,(old,new)in enumerate(zip(v['original'],v['proposed'])):
            effort.append((name,j,old,new,new-old))
    print('largest replay discrepancy',gap)
    if not math.isfinite(gap)or gap>tol:raise ValueError('Check different simulator results before combining them')
    regression(full,dst);held(data,dst)
    table(dst/'settings.csv','case settle_s run_s load damping friction inertia_offset lag noise seed',conditions)
    table(dst/'effort.csv','case index original proposed change',effort)
    print('saved',len(conditions),'conditions and',len(effort),'joint pairs')
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Use regular Python with assertions enabled')
    p=argparse.ArgumentParser()
    for k in ('full','holdout','adapter','out'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args()
    export(a.full,a.holdout,a.adapter,a.out,1.e-7)
