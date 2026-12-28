"""Compact audit tables, without simulator or third-party dependencies."""
from pathlib import Path
import argparse,math,csv,json,statistics
from statistics import mean
def rows(p):return [json.loads(q)for q in p.read_bytes().splitlines()]
def table(path,columns,records):
    with path.open('x',encoding='utf8',newline='')as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(columns.split())
        for row in records:
            assert len(row)==len(columns.split())
            assert all(math.isfinite(t)for t in row if isinstance(t,float))
            w.writerow([format(t,'.10g')if isinstance(t,float)else int(t)if type(t)is bool else t for t in row])
def held(data,dst):
    assert len(data)==158 and data[0]['name']=='level60'and data[1]['name']=='level90'
    expected={'base','published','E1289','initial','winner','gyro3','gyro7'}
    assert all(set(row['values'])==expected and row['i']==idx for idx,row in enumerate(data))
    points=[]
    for name in sorted(expected):
        pairs=[]
        for row in data:
            v=row['values'][name];b=row['values']['base']
            if v is None or b is None:
                points.append([row['name'],name,False]+['']*16);continue
            rate=v['rate']
            p=[row['name'],name,True,*rate,*v['track'],v['eta'],rate[3]/b['rate'][3],rate[4]/b['rate'][4]]
            points.append(p)
            if row['i']>=2:pairs.append(p)
        e=[abs(u[4]-.05)for u in pairs]
        print(name,len(pairs),'proper',sum(u[4]>0. for u in pairs),'window reversals',sum(u[16]<=0. for u in pairs),
            'mean error',round(mean(e),6),'p90',round(statistics.quantiles(e,n=10,method='inclusive')[8],6),
            'drift',*[round(mean(abs(u[j])for u in pairs),6)for j in (3,5)],
            'higher worst/total',*[sum(u[j]>1.000001 for u in pairs)for j in (17,18)])
    table(dst/'terrain.csv','case variant valid vx vy yaw max_moment whole_moment peak_tilt joint_accel stop_speed stop_spin tilt_rate rms_x rms_y rms_yaw min_two_seconds max_ratio sum_ratio',points)
def regression(folder,dst):
    data=[q for leaf in sorted(folder.glob('eval-*.jsonl'))for q in rows(leaf)]
    assert len(data)==133 and len(set(q['name']for q in data))==len(data)
    output=[]
    for row in data:
        a=row['adapt'];b=row['base']
        output.append((row['group'],row['name'],row['seconds'],a['vx'],a['vy'],a['yaw'],a['fallen'],a['hot_joint']/b['hot_joint'],
             a['heat_proxy']/b['heat_proxy'],sum(u>v+1.e-6 for u,v in zip(a['joint_heat'],b['joint_heat'])),
             a.get('cleared',''),b.get('cleared',''),a['joint_accel'],a['roll_pitch_rate'],a['peak_tilt']))
    table(dst/'regression.csv','group case seconds vx vy yaw fallen max_ratio sum_ratio individual_increases clear reference_clear joint_accel tilt_rate peak_tilt',output)
    print('133 cases','falls',sum(p[6]for p in output),'higher worst, sum, any',sum(p[7]>1.000001 for p in output),
          sum(p[8]>1.000001 for p in output),sum(p[9]>0 for p in output))
def run():
    p=argparse.ArgumentParser()
    p.add_argument('--full',type=Path,required=True)
    p.add_argument('--holdout',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    regression(a.full,a.out)
    held(rows(a.holdout),a.out)
if __name__=='__main__':run()
