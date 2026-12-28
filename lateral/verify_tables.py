"""Review the published numbers using only the Python standard library."""
import hashlib,csv,json,math,statistics
from pathlib import Path
from run import archive
def inspect():
    root=Path(__file__).resolve().parent;folder=root/'results'
    for directory in (root,root/'previous'):
        for item in (directory/'SHA256SUMS').read_text(encoding='utf8').splitlines():
            h,path=item.split('  ',1)
            f=(directory/path).resolve()
            if not f.is_relative_to(directory):raise ValueError(path)
            if hashlib.sha256(f.read_bytes()).hexdigest()!=h:raise ValueError(path)
    winner=archive()('balanceB',1457)
    params=json.loads((folder/'settings-y.json').read_bytes())
    assert params['y_feedback']==winner['g'] and params['coefficients']['y']==winner['y']
    assert params['heading_feedback']==[.6,.21,.016,.018,.0007]
    def read(file):
        with (folder/file).open(encoding='utf8',newline='')as f:return list(csv.DictReader(f))
    all_cases=read('regression.csv')
    assert len(all_cases)==133 and len(set(i['case']for i in all_cases))==133
    assert sum(int(i['fallen'])for i in all_cases)==0
    print('133 regression cases, higher maximum, sum, any',sum(float(i['max_ratio'])>1.000001 for i in all_cases),
      sum(float(i['sum_ratio'])>1.000001 for i in all_cases),sum(int(i['individual_increases'])>0 for i in all_cases))
    rollout=read('terrain.csv')
    conditions=read('settings.csv')
    labels=set(i['case'] for i in conditions)
    grid=['grid'+str(i) for i in range(156)]
    assert labels==set(grid+['level60','level90'])and len(conditions)==158
    data={(q['case'],q['variant']):q for q in rollout}
    assert len(data)==len(rollout)==158*7
    for variant in ('base','published','E1289','initial','winner','gyro3','gyro7'):
        records=[data[i,variant]for i in grid]
        assert all(int(q['valid']) for q in records)
        errors=[abs(float(q['vy'])-.05)for q in records]
        print(variant,'error mean p90',round(statistics.mean(errors),6),
          round(statistics.quantiles(errors,n=10,method='inclusive')[8],6),
          'increases',*[sum(float(i[k])>1.000001 for i in records)for k in ('max_ratio','sum_ratio')],
          'at 90 s',*[round(float(data['level90',variant][k])*90,5)for k in ('vx','vy','yaw')])
    joints=read('effort.csv')
    assert len(joints)==158*16
    table={(q['case'],int(q['index'])):q for q in joints}
    assert len(table)==len(joints)
    any_up=0
    for name in labels:
        row=[table[name,j]for j in range(16)]
        for case,key in [('base','original'),('gyro3','proposed')]:
            e=[float(r[key])for r in row]
            for value,label in ((max(e),'max_moment'),(sum(e),'whole_moment')):
                assert math.isclose(value,float(data[name,case][label]),rel_tol=1.e-8)
        if name in grid and any(float(r['change'])>1.e-6 for r in row):any_up+=1
    print('156 randomized settings with at least one individual increase',any_up)
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Use regular Python with assertions enabled')
    inspect()
