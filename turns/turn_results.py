"""Summaries of independent closed-loop simulations, no hardware temperatures."""
import argparse,json,math,csv,statistics as st,gzip
from pathlib import Path as P
def read_rows(src):
    src=P(src)
    with (gzip.open(src,'rt',encoding='utf8') if src.name.endswith('.gz')else src.open(encoding='utf8'))as f:
        return [json.loads(r)for r in f]
def quantile(y,x=.95):
    x=(len(y)-1)*x;j=int(x);z=sorted(y)
    return z[j]+(x-j)*(z[min(j+1,len(y)-1)]-z[j])
def measure(rows,scenarios):
    assert len(rows)==len(scenarios)>0
    for i,(r,s)in enumerate(zip(rows,scenarios)):
        assert r['index']==s['index']==i and r['label']==s['label']
        assert set(r['metrics'])=={'factory','published','candidate','cpp'}
        for x in r['metrics'].values():
            assert len(x['joint'])==16 and all(math.isfinite(v)for v in x['joint'])
            assert all(math.isfinite(v)for k,v in x.items()if k not in ('joint','w2'))
            if x['fallen']:continue
            assert math.isfinite(x['w2'])and abs(x['abs_yaw']-abs(s['rate']-x['yaw']))<1e-11
            assert abs(sum(x['joint'])-x['heat_proxy'])<1.e-6
    results=[]
    for tag in ('steady','held','nearby'):
        records=[r['metrics'] for r in rows if r['label']==tag]
        if not records:continue
        for name in ('factory','published','candidate','cpp'):
            subset=[x[name]for x in records if not x[name]['fallen']]
            matched=[x for x in records if not x['factory']['fallen'] and not x[name]['fallen']]
            row=dict(group=tag,variant=name,episodes=len(records),completed=len(subset),
                     positive=sum(x['yaw']>0 for x in subset),
                     any_nonpositive_2s=sum(x['w2']<=0 for x in subset),
                     minimum_2s=min(x['w2']for x in subset))
            for k in ('abs_yaw','rms','peak','lateral','drift','wobble','peak_tilt','roll_pitch_rate','joint_accel',
                      'hot_joint','heat_proxy','stop_spin','stop_speed','ending','power_proxy','peak_tau'):
                a=[s[k]for s in subset]
                row[k]=st.mean(a);row[k+'_p95']=quantile(a)
            row['paired_factory']=len(matched)
            for k in ('heat_proxy','hot_joint','peak_tilt','roll_pitch_rate','joint_accel','abs_yaw','lateral'):
                row['higher_than_factory_'+k]=sum(s[name][k]>s['factory'][k]+1.e-7 for s in matched)
            worse=[sum(a>b+1.e-7 for a,b in zip(s[name]['joint'],s['factory']['joint']))for s in matched]
            row['episodes_with_any_higher_joint']=sum(q>0 for q in worse)
            row['total_higher_joint_cases']=sum(worse)
            for j in range(16):
                row[f'higher_j{j}']=sum(s[name]['joint'][j]>s['factory']['joint'][j]+1.e-7 for s in matched)
            results.append(row)
    return results
def main():
    if not __debug__:raise ValueError('Use Python with assertions')
    p=argparse.ArgumentParser()
    p.add_argument('observations');p.add_argument('scenarios',type=P);p.add_argument('output',type=P)
    args=p.parse_args()
    rows=read_rows(args.observations)
    result=measure(rows,json.loads(args.scenarios.read_bytes()))
    with args.output.open('x',newline='',encoding='utf8')as f:
        w=csv.DictWriter(f,list(result[0]),lineterminator='\n')
        w.writeheader()
        for r in result:w.writerow({k:(format(v,'.10g') if type(v)is float else v)for k,v in r.items()})
    for r in result:
        print(*[round(r[k],7)if type(r[k])is float else r[k]for k in
            ('group','variant','episodes','completed','positive','any_nonpositive_2s','abs_yaw','lateral','wobble',
             'peak_tilt','heat_proxy','hot_joint','higher_than_factory_heat_proxy','higher_than_factory_hot_joint','episodes_with_any_higher_joint')])
    delta=[abs(v['metrics']['candidate']['yaw']-v['metrics']['cpp']['yaw'])for v in rows]
    print('Largest independent turn-rate difference Python vs C++',max(delta),'cases over 1e-7',sum(i>1.e-7 for i in delta))
if __name__=='__main__':main()
