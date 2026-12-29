"""Validate published tables in a temporary directory. No simulator required."""
from pathlib import Path as P
import csv,gzip,hashlib,json,math,sys,tempfile
HERE=P(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import turn_results,turn_report,turn_validation,initial_profiles
def read(f):return json.loads(f.read_bytes())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify():
    if not __debug__:raise RuntimeError('Keep assertions enabled')
    evidence=HERE/'evidence'
    manifest=HERE/'SHA256SUMS'
    if manifest.is_file():
        paths=set()
        for l in manifest.read_text().splitlines():
            code,p=l.split('  ',1);dest=(HERE/p).resolve()
            assert dest.is_relative_to(HERE) and dest.is_file()and dest not in paths and sha(dest)==code
            paths.add(dest)
        print('Verified files',len(paths))
    with tempfile.TemporaryDirectory()as scratch:
        where=P(scratch)
        profile=read(HERE/'turn547.json')
        assert profile['candidate']==547 and profile['axis']=='r'
        seeds=initial_profiles.pool()
        seen=[]
        with gzip.open(evidence/'search.jsonl.gz','rt',encoding='utf8')as f:
            for j,l in enumerate(f):
                r=json.loads(l)
                assert r['i']==j and len(r['p'])==54 and all(math.isfinite(z)for z in r['p'])
                values=r['scores']
                a=values[0];b=sum(values[1:]or values)/len(values[1:]or values)
                loss=.31*a+.54*b+.15*max(values)+20.*(5-len(values))
                assert abs(r['loss']-loss)<1.e-8
                if j<8:assert r['p']==list(seeds.values())[j]
                if j==547:assert profile['values']==r['p']
                seen.append(loss)
        assert len(seen)==930 and seen.index(min(seen))==796
        for key,label,count in [('steady','holdHPeriod',8),('prior','holdHPrior',64),('selection','holdHSeries',128)]:
            dest=where/label;dest.mkdir()
            (dest/'conditions.json').write_bytes((evidence/(key+'.json')).read_bytes())
            raw=gzip.decompress((evidence/(key+'.jsonl.gz')).read_bytes())
            assert len(raw.splitlines())==count
            (dest/'pairs.jsonl').write_bytes(raw)
            records=turn_report.summarize(dest)
            for item in records:item['stage']=label
            target=where/(key+'.csv')
            with target.open('x',encoding='utf8',newline='')as f:
                w=csv.DictWriter(f,list(records[0]),lineterminator='\n')
                w.writeheader();w.writerows(records)
            assert target.read_bytes()==(evidence/target.name).read_bytes()
            if key=='selection':
                options=[r for r in records if r['version'].isdigit() and r['complete']==count and r['nonpositive_2s']==0]
                winner=min(options,key=lambda r:r['abs_yaw'])
                assert winner['version']=='547'
        cases=read(evidence/'episodes.json')
        assert cases==list(turn_validation.testset(65050133,144))
        samples=turn_results.read_rows(evidence/'turns.jsonl.gz')
        summary=turn_results.measure(samples,cases)
        target=where/'summary.csv'
        with target.open('x',newline='',encoding='utf8')as f:
            w=csv.DictWriter(f,list(summary[0]),lineterminator='\n')
            w.writeheader()
            for row in summary:w.writerow({k:(format(v,'.10g') if type(v)is float else v)for k,v in row.items()})
        assert target.read_bytes()==(evidence/target.name).read_bytes()
        assert sum(round((s['duration']+3)*50)for s in cases)==119200
        regression=list(csv.DictReader((evidence/'regression.csv').open(encoding='utf8')))
        assert len(regression)==266 and all(r['fallen']=='False'for r in regression)
        step=[r for r in regression if r['group']=='obstacle'and r['reference_or_candidate']=='candidate']
        assert len(step)==10 and sum(r['cleared']=='True'for r in step)==8
        print('OK. Search',len(seen),'selection 128, prior 64, steady 8, validation',len(cases),'regression pairs',len(regression)//2)
if __name__=='__main__':verify()
