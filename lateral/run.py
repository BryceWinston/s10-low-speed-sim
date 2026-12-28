"""Standalone offline replay and optional reproducible searches.
The repository root is always a read-only reference for this program.
"""
import argparse,gzip,json,os,sys,hashlib,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'previous'))
from check_motion import open_inputs,seed,rebuild
from heading_patch import apply
HEADING=(.60,.21,.016,.018,.0007)
def archive():
    items=json.loads((HERE/'search.json').read_text(encoding='utf8'))
    stages={}
    for name in ('precisionA','balanceB'):
        params=items[name]
        with gzip.open(HERE/(name+'.jsonl.gz'),'rb')as f:raw=f.read()
        assert hashlib.sha256(raw).hexdigest()==params['sha256']
        rows=[json.loads(t)for t in raw.splitlines()]
        assert len(rows)==params['trials']and all(q['k']==j for j,q in enumerate(rows))
        stages[name]=rows
    assert min(stages['precisionA'],key=lambda q:q['cost'])['k']==907
    assert min(stages['balanceB'],key=lambda q:q['cost'])['k']==1457
    for k in ('y','g'):assert stages['precisionA'][345][k]==stages['balanceB'][0][k]
    def get(name,k):
        if name=='digest':return items[k]['sha256']
        if name=='spec':return items[k]
        return stages[name][k]
    return get
def build(root,out,inputs,record,chosen):
    init=dict(record)
    init.update(p=chosen['y'],feedback=chosen['g'])
    dst,run=rebuild(root,out,inputs,init)
    apply(dst,HEADING)
    run('controller_f.py');run('export_header.py');run('export_header.py','--verify')
    p=json.loads((dst/'offline-coefficients.json').read_bytes())
    b=json.loads((root/'offline-coefficients.json').read_bytes())
    assert p['heading_feedback']==list(HEADING)
    assert p['y_feedback']==chosen['g'] and p['coefficients']['y']==chosen['y']
    for key in ('yn','r','rn'):assert p['coefficients'][key]==b['coefficients'][key]
    return dst,run
def main():
    if not __debug__:raise RuntimeError('Use ordinary Python with assertions enabled')
    modes=['select','quick','full','holdout','fit-a','fit-b','check-fit','heading','first-study']
    cli=argparse.ArgumentParser()
    cli.add_argument('--sdk',type=Path,required=True)
    cli.add_argument('--out',type=Path,required=True)
    cli.add_argument('--mode',choices=modes,default='quick')
    cli.add_argument('--cpp',action='store_true')
    cli.add_argument('--count',type=int)
    opts=cli.parse_args()
    root=HERE.parent;sdk=opts.sdk.resolve();out=opts.out.resolve()
    if out.is_relative_to(root)or out.is_relative_to(sdk):raise ValueError('Use a new directory outside the source and SDK')
    if opts.count is not None and opts.count<1:raise ValueError('Use a positive count')
    inputs=open_inputs(root,sdk)
    _,e=seed(root)
    get=archive()
    chosen=get('balanceB',1457)
    assert get('precisionA',0)['y']==e['p']and get('precisionA',0)['g']==e['feedback']
    print('Selected',chosen['k'],'score',chosen['cost'],flush=True)
    out.mkdir(parents=True,exist_ok=False)
    if opts.mode in ('fit-a','fit-b'):
        import fit
        os.environ['HEADLESS_FIT']='1'
        name='precisionA'if opts.mode=='fit-a'else 'balanceB'
        spec=get('spec',name)
        initial=get(name,0)
        return fit.explore(name,opts.count or spec['trials'],spec['seed'],out,(initial['y'],initial['g']))
    if opts.mode=='check-fit':
        from check_selection import verify
        os.environ['HEADLESS_FIT']='1'
        return verify(out,get)
    if opts.mode=='first-study':
        from front_study import review
        return review(out,get,opts.count or 108)
    if opts.mode=='heading':
        from heading_grid import run
        return run(out,get)
    if opts.mode=='holdout':
        from held import perform
        return perform(out,get,opts.count or 156)
    _,run=build(root,out,inputs,e,chosen)
    if opts.mode=='select':return
    labels=['directions']
    if opts.mode=='full':
        labels+=['durations','obstacle','regular','variation','mixtures','linearity']
    for k in labels:
        run('crosscheck.py',k,out/f'eval-{k}.jsonl',*(['--keep']if k=='directions'and opts.cpp else[]))
    if opts.mode=='full':run('audit_results.py',out/'eval',out/'summary.csv')
    if opts.cpp:
        run('bridge_test.py','--build','--replay','--paired',out/'cpp.jsonl')
        run('make_replay.py',out/'eval.bin')
if __name__=='__main__':main()
