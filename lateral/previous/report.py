"""Export small, reviewable summaries from the real simulator logs.
No simulator dependency. Does not edit the input records.
"""
from pathlib import Path
from statistics import mean
import json,sys,csv,argparse,math

def take(path):
    return [json.loads(v)for v in path.read_text(encoding='utf8').splitlines()]
def output(dst,header,values):
    with dst.open('x',encoding='utf8',newline='')as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(header)
        for row in values:
            assert len(row)==len(header)
            assert all(math.isfinite(x)for x in row if isinstance(x,float))
            w.writerow([format(x,'.10g')if isinstance(x,float)else int(x)if isinstance(x,bool)else x for x in row])
def matrix(dst,folders):
    results=[]
    for tag,data in zip(('published','E1289'),folders):
        rows=[]
        for f in sorted(data.glob('eval-*.jsonl')):
            rows+=take(f)
        assert len(rows)==133 and len(set(t['name']for t in rows))==len(rows)
        z=[]
        for item in rows:
            b=item['base'];v=item['adapt']
            individual=sum(a>p+1.e-6 for a,p in zip(v['joint_heat'],b['joint_heat']))
            ratio1=v['hot_joint']/b['hot_joint'];ratio2=v['heat_proxy']/b['heat_proxy']
            z.append((tag,item['group'],item['name'],item['seconds'],v['vx'],v['vy'],v['yaw'],v['fallen'],
                   ratio1,ratio2,individual,v.get('cleared',''),b.get('cleared','')))
        print(tag,len(z),'falls',sum(q[7]for q in z),'higher worst/total/any',
              sum(q[8]>1.000001 for q in z),sum(q[9]>1.000001 for q in z),sum(q[10]>0 for q in z))
        results.extend(z)
    header='version group case seconds vx vy yaw fallen max_ratio sum_ratio rising_joints cleared reference_cleared'
    output(dst/'matrix.csv',header.split(),results)
def conditions(dst,src):
    data=take(src/'requests.jsonl')
    assert len(data)==192 and {(t['k'],t['axis'])for t in data}=={(i,q)for i in range(64)for q in 'xyr'}
    values=[]
    for ax in 'xyr':
        samples=[row for row in data if row['axis']==ax]
        for tag in ('reference','published','lateral'):
            if ax!='y'and tag=='lateral':continue
            selected=[]
            for row in samples:
                q=row['v'][tag];b=row['v']['reference']
                assert q['init']==b['init']
                selected.append((row['k'],ax,'E1289'if tag=='lateral'else tag,row['duration'],row['settle'],
                        q['average'],q['error'],q['fallen'],q['segments'],q['interruptions'],
                        q['hot_joint']/b['hot_joint'],q['heat_proxy']/b['heat_proxy'],
                        q['peak_tilt'],q['joint_accel'],q['vx'],q['vy'],q['yaw']))
            print(ax,tag,'mean abs err',round(mean(q[6]for q in selected),6),
                  'interruptions',sum(q[9]for q in selected),'higher worst/total',
                  sum(q[10]>1.000001 for q in selected),sum(q[11]>1.000001 for q in selected))
            values.extend(selected)
    output(dst/'conditions.csv','case axis version seconds settle average error fallen windows interruptions max_ratio sum_ratio peak_tilt joint_accel vx vy yaw'.split(),values)
def approach(dst,src):
    data=take(src/'transitions.jsonl')
    assert len(data)==122 and all(p['i']==i for i,p in enumerate(data))
    rows=[]
    for p in data:
        v=p['tests']['published'];d=p['tests']['factory']
        assert v==p['tests']['lateral']
        a,b,h=p['terrain']['obstacle']
        level=a+.5*b+.46
        for z in v,d:
            assert z['cleared']==(not z['fallen']and z['dx']>level)
        rows.append((p['i'],a,b,h,p['v'],p['dur'],level,d['dx'],v['dx'],d['fallen'],v['fallen'],
           d['cleared'],v['cleared'],v['hot_joint']/d['hot_joint'],v['heat_proxy']/d['heat_proxy']))
    print('approach',len(data),'factory',sum(x[11] for x in rows),'both candidates',sum(x[12]for x in rows),
           'missed/extra',sum(x[11]and not x[12] for x in rows),sum(x[12]and not x[11]for x in rows))
    output(dst/'approach.csv','case center width height cruise low_duration threshold factory_dx dx factory_fallen fallen factory_clear clear max_ratio sum_ratio'.split(),rows)
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Use normal Python with assertions enabled')
    p=argparse.ArgumentParser()
    for arg in ('base','full','conditions','approach','out'):p.add_argument('--'+arg,type=Path,required=True)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    matrix(a.out,[a.base/'results',a.full])
    conditions(a.out,a.conditions)
    approach(a.out,a.approach)
