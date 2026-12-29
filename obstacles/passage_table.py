"""Measure signed regressions and compare the two independent replays."""
from pathlib import Path
import csv,sys,json,math,statistics
def write(table,rows):
    with table.open('x',encoding='utf8',newline='')as f:
        w=csv.DictWriter(f,list(rows[0]),lineterminator='\n')
        w.writeheader()
        for row in rows:
            assert set(row)==set(rows[0])
            w.writerow({k:format(x,'.10g')if isinstance(x,float)else x for k,x in row.items()})
def report(spec,log,outdir=None):
    doc=json.loads(spec.read_bytes())
    labels=[tag for tag,n in doc['sets']for _ in range(n)]
    rows=[json.loads(line)for line in log.read_bytes().splitlines()]
    assert len(labels)==len(rows)==len(doc['conditions'])>0
    ledger=[];joints=[];checks=[]
    for i,(tag,row,d)in enumerate(zip(labels,rows,doc['conditions'])):
        assert row['i']==i
        methods=row['tests'];base=methods['reference'];cand=methods['python'];cpp=methods['cpp']
        onset=d['dur'];travel=d['v'];edge=d['terrain']['obstacle']
        for kind in ('reference','python','cpp'):
            q=methods[kind]
            assert len(q['effort'])==16 and all(0.<=v<math.inf for v in q['effort'])
            assert math.isclose(max(q['effort']),q['hot_joint'])
            assert math.isclose(sum(q['effort']),q['heat_proxy'])
            if edge is not None:
                start,length,h=edge
                assert q['cleared']==(not q['fallen']and q['dx']>start+.5*length+.46)
            else:assert 'cleared' not in q
            item=dict(family=tag,row=i,method=kind,low_seconds=onset,travel_command=travel,
                      height_m=edge[2] if edge is not None else None)
            item.update({k:q[k]for k in ('low','dx','dy','turn','fallen','hot_joint','heat_proxy','peak_tilt',
                 'joint_accel','stop_speed','stop_spin','roll_pitch_rate')})
            item['cleared']=q.get('cleared')
            item['activated_frames']=q.get('movement_frames')
            item['query_changes']=q.get('changed_inputs')
            item.update({k:q.get(k)for k in ('peak_tau','max_side','work_rate')})
            geom=q.get('geometry',{})
            for k in ('wheel_check','initial_margin_m','end_command_m','stop_tail_margin_m','post_min_m',
                      'nearest_side_margin_m','first_all_clear_s','lowest_crossing_offset_m'):
                item[k]=geom.get(k)
            item['min_centres_seen']=min(geom['centres_above'])if geom else None
            assert all(math.isfinite(x)for x in item.values()if isinstance(x,float))
            ledger.append(item)
            extra=q.get('load',{'command':q['effort']})
            assert extra['command']==q['effort']
            for mode,effort in extra.items():
                assert len(effort)==16 and all(0.<=v<math.inf for v in effort)
                joints.append(dict(family=tag,row=i,method=kind,metric=mode,**{f'j{j}':val for j,val in enumerate(effort)}))
        checks.append(dict(family=tag,row=i,pass_disagreement=cand.get('cleared')!=cpp.get('cleared'),
                           geometry_disagreement=cand.get('geometry',{}).get('wheel_check')!=cpp.get('geometry',{}).get('wheel_check'),
                           dx_abs_gap=abs(cand['dx']-cpp['dx']),effort_abs_gap=max(abs(a-b)for a,b in zip(cand['effort'],cpp['effort']))))
    summary=[]
    for tag,n in doc['sets']:
        selected=[q for q,h in zip(rows,labels)if h==tag]
        assert len(selected)==n
        for method in ('reference','python','cpp'):
            pairs=[(v['tests'][method],v['tests']['reference'])for v in selected]
            comparison=dict(family=tag,method=method,n=n,
              falls=sum(a['fallen']for a,b in pairs),low_nonpositive=sum(a['low']<=0 for a,b in pairs),
              low_mean=statistics.mean(a['low']for a,b in pairs),triggered=sum(a.get('movement_frames',0)>0 for a,b in pairs)if method=='python'else None)
            for name in ('cleared','wheel_check'):
                def check(v):return v.get(name)if name=='cleared'else v.get('geometry',{}).get(name)
                values=[(check(a),check(b))for a,b in pairs if check(a)is not None]
                comparison[name]=sum(x for x,y in values) if values else None
                comparison['lost_'+name]=sum(y and not x for x,y in values)if values else None
                comparison['gained_'+name]=sum(x and not y for x,y in values)if values else None
            comparison['disagreement']=sum(a['cleared']!=a['geometry']['wheel_check']for a,b in pairs if 'geometry'in a)
            for key in ('peak_tilt','joint_accel','roll_pitch_rate','heat_proxy','hot_joint','stop_speed','stop_spin'):
                v=[a[key]for a,b in pairs]
                good=[a[key]for a,b in pairs if a.get('cleared',True) and b.get('cleared',True)]
                comparison[key+'_mean']=statistics.mean(v)
                comparison[key+'_max']=max(v)
                comparison[key+'_both']=statistics.mean(good)if good else None
                comparison[key+'_higher']=sum(a[key]>b[key]+1.e-6 for a,b in pairs)
                if key in ('heat_proxy','hot_joint'):
                    ratio=[a[key]/b[key]for a,b in pairs if b[key]>1.e-8]
                    comparison[key+'_ratio_mean']=statistics.mean(ratio)if ratio else None
                    comparison[key+'_ratio_max']=max(ratio,default=None)
            comparison['any_channel_higher']=sum(any(v>z+1.e-6 for v,z in zip(a['effort'],b['effort']))for a,b in pairs)
            for w in ('with_stop','abs_work','peak_100','peak_1000'):
                values=[(a['load'][w],b['load'][w]) for a,b in pairs if 'load'in a]
                comparison[w+'_hot_higher']=sum(max(x)>max(y)+1.e-6 for x,y in values)if values else None
                comparison[w+'_sum_higher']=sum(sum(x)>sum(y)+1.e-6 for x,y in values)if values else None
            summary.append(comparison)
            print(tag,method,n,*[comparison[k] for k in ('cleared','wheel_check','lost_cleared','disagreement','low_nonpositive','falls','heat_proxy_higher','hot_joint_higher','any_channel_higher')],format(comparison['peak_tilt_max'],'.4f'))
    print('max diffs',max(t['dx_abs_gap']for t in checks),max(t['effort_abs_gap']for t in checks),'different decisions',sum(t['pass_disagreement']or t['geometry_disagreement']for t in checks))
    if outdir:
        outdir.mkdir(exist_ok=False)
        for key,data in [('trials',ledger),('effort',joints),('crosscheck',checks),('overview',summary)]:
            write(outdir/(key+'.csv'),data)
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Use plain Python with assertions')
    report(*map(Path,sys.argv[1:]))
