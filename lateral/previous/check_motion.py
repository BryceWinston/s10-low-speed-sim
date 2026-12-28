"""A standalone study for the original S10 simulation. No transport API.
Load only the verified base package, a local simulator SDK, and this addendum.
"""
from pathlib import Path
import argparse,sys,os,json,hashlib,gzip,shutil,subprocess,math,csv
HERE=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def seed(root):
    old=json.loads((root/'offline-coefficients.json').read_text(encoding='utf8'))
    with gzip.open(HERE/'lateral-history.jsonl.gz','rt',encoding='utf8')as f:
        rows=[json.loads(line)for line in f]
    assert len(rows)==1296 and all(s['i']==i and s['axis']=='y' for i,s in enumerate(rows))
    selected=min(rows,key=lambda s:(s['score'],s['i']))
    assert selected['i']==1289 and len(selected['cases'])==8
    assert rows[0]['p']==old['coefficients']['y'] and rows[0]['feedback']==old['y_feedback']
    assert all(math.isfinite(v)for v in selected['p']+selected['feedback'])
    assert len(selected['p'])==54 and len(selected['feedback'])==8
    return old,selected

def open_inputs(root,sdk):
    base=sdk/'src'/'S10_sdk_deploy'
    for file,h in [('policy/policy.onnx','92db62c118c4ebad3da8bfedb89691f8caae8803966b472b4ce541e1a32f2d0d'),
       ('S10_description/s10_mjcf/mjcf/S10.xml','78579a9a4538969fb4fdfeb7ef8e81025a770172abd256f36f87f92dbd504d70')]:
        if sha(base/file)!=h:raise ValueError('Wrong SDK model or scene version')
    required=json.loads((HERE/'inputs.json').read_text(encoding='utf8'))
    for k,v in required.items():
        if Path(k).name!=k or sha(root/k)!=v:raise ValueError('Unexpected reference file '+k)
    os.environ.update(S10_SDK=str(sdk),HEADLESS_FIT='0',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
    sys.path.insert(0,str(root));os.chdir(root)
    return required

def rebuild(root,out,inputs,record):
    import re
    dst=out/'adapter';dst.mkdir()
    for k in inputs:
        if k in ['repeat.py','recover.py']:continue
        shutil.copyfile(root/k,dst/k)
    data=json.loads((dst/'trialD.json').read_text())
    data['y']=record['p']
    (dst/'trialD.json').write_text(json.dumps(data,indent=2),encoding='utf8')
    ctrl=dst/'controller_f.py'
    body,n=re.subn('^DEFAULTS=.*$', 'DEFAULTS='+repr(tuple(record['feedback'])),ctrl.read_text(encoding='utf8'),flags=re.M)
    if n!=1:raise ValueError('Controller source mismatch')
    ctrl.write_text(body,encoding='utf8',newline='\n')
    def run(*args):
        subprocess.run([sys.executable,'-B','-u',*map(str,args)],cwd=dst,check=True)
    run('controller_f.py');run('export_header.py');run('export_header.py','--verify')
    return dst,run
def main():
    if not __debug__:raise RuntimeError('Use regular Python with assertions')
    a=argparse.ArgumentParser()
    a.add_argument('--base',type=Path,required=True)
    a.add_argument('--sdk',type=Path,required=True)
    a.add_argument('--out',type=Path,required=True)
    a.add_argument('--mode',choices=['quick','full','conditions','approach','fitting'],default='quick')
    a.add_argument('--cpp',action='store_true')
    args=a.parse_args();root=args.base.resolve();sdk=args.sdk.resolve();out=args.out.resolve()
    inputs=open_inputs(root,sdk)
    baseline,record=seed(root)
    print('chosen',record['i'],'out of 1296','score',record['score'],flush=True)
    out.mkdir(parents=True,exist_ok=False)
    if args.mode in ('conditions','approach','fitting'):
        from measure import compare
        return compare(args.mode,out,baseline,record)
    dst,run=rebuild(root,out,inputs,record)
    new=json.loads((dst/'offline-coefficients.json').read_text())
    assert new['y_feedback']==record['feedback'] and new['coefficients']['y']==record['p']
    assert all(new['coefficients'][k]==v for k,v in baseline['coefficients'].items()if k!='y')
    groups=['directions']
    if args.mode=='full':groups+=['regular','durations','variation','obstacle','linearity','mixtures']
    for k in groups:run('crosscheck.py',k,out/f'eval-{k}.jsonl',*(['--keep']if args.cpp and k=='directions'else []))
    if args.mode=='full':run('audit_results.py',out/'eval',out/'summary.csv')
    if args.cpp:run('bridge_test.py','--build','--replay','--paired',out/'cpp.jsonl')
if __name__=='__main__':main()
