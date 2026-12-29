"""Verify only the public offline files. Python standard library, 3.10+."""
import sys,hashlib,csv,json,gzip,math,re,tempfile
from pathlib import Path
from passage_table import report
HERE=Path(__file__).resolve().parent
def manifest():
    for area in (HERE.parent,HERE.parent/'lateral',HERE):
        for line in (area/'SHA256SUMS').read_text().splitlines():
            checksum,relative=line.split('  ',1)
            f=area/relative
            if not f.resolve().is_relative_to(area.resolve())or f.is_symlink():raise ValueError(relative)
            assert hashlib.sha256(f.read_bytes()).hexdigest()==checksum,relative
def verify():
    if not __debug__:raise RuntimeError('Do not disable assertions')
    manifest()
    selected=json.loads((HERE/'selected.json').read_bytes())
    assert json.loads((HERE/'candidates.json').read_bytes())['14']==selected
    totals={'history':304,'validation':380,'flat':52,'probe':6}
    for name,qty in totals.items():
        file=HERE/'inputs'/(name+'.json')
        inputs=json.loads(file.read_bytes())
        assert len(inputs['conditions'])==qty
        data=HERE/'results'/name
        raw=gzip.decompress((data/'replay.jsonl.gz').read_bytes())
        assert len(raw.splitlines())==qty
        with tempfile.TemporaryDirectory()as trace:
            p=Path(trace)
            log=p/'trace.jsonl';log.write_bytes(raw)
            report(file,log,p/'calc')
            for key in ('overview','trials','crosscheck'):
                local=p/'calc'/(key+'.csv')
                checked=list(csv.reader(local.open(encoding='utf8')))
                given=list(csv.reader((data/local.name).open(encoding='utf8')))
                assert len(checked)==len(given)
                for a,b in zip(checked,given):
                    assert len(a)==len(b)
                    for u,v in zip(a,b):
                        if u!=v:assert math.isclose(float(u),float(v),rel_tol=1.e-8,abs_tol=1.e-10)
        tests=(data/'portable.txt').read_text().splitlines()
        assert len(tests)==2 and tests[0].startswith('x86_64  PASS')and tests[1].startswith('AArch64 (QEMU)  PASS')
        poses=sum(round(50*(s['dur']+8))for s in inputs['conditions'])
        changed=sum(json.loads(l)['tests']['python']['changed_inputs']for l in raw.splitlines())
        for line in tests:
            m=re.search(r'PASS (\d+) episodes (\d+) frames, (\d+) outputs, (\d+) adjusted references, query max ([0-9.e+-]+), output max ([0-9.e+-]+)$',line)
            assert m and [int(m[k])for k in range(1,5)]==[qty,poses,16*poses,changed]
            assert 0<=float(m[5])<=1.e-6 and 0<=float(m[6])<=1.e-5
    base=list(csv.DictReader((HERE/'results/regression.csv').open(encoding='utf8')))
    assert len(base)==266
    for a,b in zip(base[::2],base[1::2]):
        assert a['case']==b['case'] and a['group']==b['group']
        assert a['reference_or_candidate']=='reference' and b['reference_or_candidate']=='candidate'
        assert a['fallen']==b['fallen']=='False'
    print('Verified four offline tables and the 133-case paired regression.')
if __name__=='__main__':verify()
