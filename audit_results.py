"""Read only the offline records. Dependency-free aggregate and manifest audit."""
import json,csv,hashlib,math,sys,statistics
from pathlib import Path
GROUPS={'directions':6,'durations':12,'regular':4,'obstacle':10,'variation':51,'linearity':42,'mixtures':8}
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def audit(prefix,manifest=None,export=None):
    if manifest:
        table={}
        for line in Path(manifest).read_text(encoding='utf-8').splitlines():
            sha,path=line.split('  ',1)
            p=Path(path);assert not p.is_absolute() and '..'not in p.parts and not p.is_symlink()
            assert path not in table and p.is_file() and digest(p)==sha,path
            table[path]=sha
        print('manifest passed',len(table),'files')
    records=[];allkeys=set();groups={}
    for group,num in GROUPS.items():
        path=Path(prefix+'-'+group+'.jsonl')
        rows=[json.loads(l)for l in path.read_text(encoding='utf-8').splitlines()]
        assert len(rows)==num and len({r['name']for r in rows})==num
        for r in rows:
            assert r['group']==group
            assert (group,r['name'])not in allkeys
            allkeys.add((group,r['name']))
            a,b=r["base"],r["adapt"]
            for m in (a,b):
                parts=m['joint_heat'];assert len(parts)==16
                assert abs(sum(parts)-m['heat_proxy'])<1e-6 and abs(max(parts)-m['hot_joint'])<1.e-6
                observed=min(r['seconds'],m['elapsed'])
                assert math.isclose(m['dx'],m['vx']*observed,abs_tol=1e-7)
                assert math.isclose(m['dy'],m['vy']*observed,abs_tol=1e-7)
                assert math.isclose(m['turn'],m['yaw']*observed,abs_tol=1e-7)
            assert math.isclose(b['heat_proxy']/a['heat_proxy'],r['heat_ratio'],abs_tol=1.e-7)
            if group=='regular'or(group=='obstacle'and r['axis']=='-'):assert r['same'] and a==b
            if group in ('directions','durations','variation','linearity'):
                for m in (a,b):
                    v=m[{'x':'vx','y':'vy','r':'yaw'}[r['axis'][0]]]
                    assert m['right_direction']==(v*sum(r['command'])>0.)
        groups[group]=rows
        records+=rows
    yes=sum(r['adapt'].get('right_direction',0)for r in records)
    directional=[r for r in records if 'right_direction'in r['adapt']]
    print('pairs',len(records),'directions',yes,'/',len(directional),'falls',sum(r['adapt']['fallen']for r in records))
    for g in GROUPS:
        d=groups[g]
        pct=[q['heat_ratio']for q in d]
        hot=[q['adapt']['hot_joint']/q['base']['hot_joint']for q in d]
        print(g,len(d),'max aggregate torque squared ratio %.4f'%max(pct),'higher max individual',sum(v>1.000001 for v in hot),'max ratio %.4f'%max(hot))
    for a in ('x','y','r'):
        app=[r for r in groups['variation'] if r['axis']==a]
        key={'x':'vx','y':'vy','r':'yaw'}[a]
        axes=[r['adapt'][key]for r in app]
        m=next(r for r in groups['directions'] if r['axis']==a)
        print('direction',a,'nominal',round(m['adapt'][key],6),'external-condition range',round(min(axes),6),round(max(axes),6))
    print('obstacle',[(r['name'],int(r['base']['cleared']),int(r['adapt']['cleared']))for r in groups['obstacle']])
    if export:
        with Path(export).open('w',encoding='utf8',newline='')as out:
            w=csv.writer(out,lineterminator='\n')
            fields='vx vy yaw dx dy turn stop_speed stop_spin heat_proxy hot_joint mean_thermal_including_stop peak_tilt roll_pitch_rate body_yaw_rms vertical joint_accel peak_tau fallen cleared'.split()
            w.writerow(['group','case','seconds','reference_or_candidate','x_cmd','y_cmd','yaw_cmd']+fields+['whole_proxy_ratio','maximum_joint_ratio','identical_poses_torques'])
            for row in records:
                for key,group in [('base','reference'),('adapt','candidate')]:
                    data=row[key]
                    w.writerow([row['group'],row['name'],row['seconds'],group,*row['command']]+[data.get(k,'')for k in fields]+[row['heat_ratio'],row['adapt']['hot_joint']/row['base']['hot_joint'],row['same']])
    return groups
if __name__=="__main__":
    if not __debug__:raise RuntimeError('Use standard Python with assertions enabled')
    audit(sys.argv[1]if len(sys.argv)>1 else 'results/eval',None if len(sys.argv)>1 else 'SHA256SUMS',sys.argv[2]if len(sys.argv)>2 else None)
