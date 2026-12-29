"""Summarize paired simulation episodes without treating torque as temperature."""
from pathlib import Path as P
from statistics import mean,median
import json,math,sys,csv
def percentile(q,x):
    data=sorted(q)
    p=(len(data)-1)*x;i=int(p)
    return data[i]+(p-i)*(data[min(i+1,len(data)-1)]-data[i])
def summarize(src):
    stream=P(src)
    rows=[json.loads(s)for s in (stream/'pairs.jsonl').read_bytes().splitlines()]
    conditions=json.loads((stream/'conditions.json').read_text())
    assert len(rows)==len(conditions)
    fixed=set(rows[0]['metrics'])
    assert all(set(r['metrics'])==fixed for r in rows)
    out=[]
    for label in rows[0]['metrics']:
        pairs=[(r['metrics'][label],r['metrics']['factory'],r['metrics']['published'])for r in rows]
        matched=[p for p in pairs if not any(t['fallen']for t in p)]
        live=[v for v,_,_ in pairs if not v['fallen']]
        if not live:raise ValueError(label+' lacks nonfallen samples')
        entry=dict(stage=stream.name,version=label,episodes=len(rows),complete=len(live),
                   comparable=len(matched),right_direction=sum(v['yaw']>0 for v in live),
                   nonpositive_2s=sum(v['w2']<=0 for v in live),
                   min_2s=min(v['w2']for v in live),
                   abs_yaw=mean(abs(v['yaw']-.05)for v in live),
                   p95_abs_yaw=percentile([abs(v['yaw']-.05)for v in live],.95),
                   translation_rate=mean(math.hypot(v['vx'],v['vy'])for v in live))
        for k in ['lateral','rms','peak','wobble','peak_tilt','roll_pitch_rate','joint_accel','heat_proxy','hot_joint','peak_tau','stop_speed','stop_spin','ending']:
            data=[v[k]for v in live]
            entry[k]=mean(data);entry['p95_'+k]=percentile(data,.95)
        for idx,key in [(1,'factory'),(2,'published')]:
            for col in ['hot_joint','heat_proxy','lateral','peak_tilt','rms','stop_spin','wobble','roll_pitch_rate']:
                entry['above_'+key+'_'+col]=sum(d[0][col]>d[idx][col]+1.e-8 for d in matched)
            nums=[]
            for d in matched:
                a,b=d[0]['joint'],d[idx]['joint']
                assert len(a)==len(b)==16
                nums.append(sum(u>v+1.e-8 for u,v in zip(a,b)))
            entry['any_joint_above_'+key]=sum(c>0 for c in nums)
            entry['joint_cases_above_'+key]=sum(nums)
        assert all(math.isfinite(z)for z in entry.values()if isinstance(z,float))
        out.append(entry)
    return out
def run(dst,stages):
    data=[]
    for a in stages:data.extend(summarize(a))
    with P(dst).open('x',encoding='utf8',newline='')as f:
        w=csv.DictWriter(f,list(data[0]),lineterminator='\n')
        w.writeheader();w.writerows(data)
    for v in data:print(*[round(v[k],6)if isinstance(v[k],float)else v[k]for k in ('stage','version','episodes','nonpositive_2s','abs_yaw','lateral','peak_tilt','heat_proxy','above_factory_hot_joint','any_joint_above_factory')])
if __name__=='__main__':run(sys.argv[1],sys.argv[2:])
