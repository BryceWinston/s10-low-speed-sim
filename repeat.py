"""Re-run the candidate against the public SDK using only local simulation."""
import argparse,subprocess,sys,os,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--sdk',required=True,help='local, unmodified sdk_deploy checkout, 6032068')
    ap.add_argument('--output',default='local-results')
    ap.add_argument('--all',action='store_true',help='include all 133 paired trials')
    ap.add_argument('--cpp',action='store_true',help='compile and replay the local C++ adapter with g++')
    args=ap.parse_args()
    sdk=Path(args.sdk).resolve()
    s=sdk/'src/S10_sdk_deploy'
    if sha(s/'policy/policy.onnx')!='92db62c118c4ebad3da8bfedb89691f8caAe8803966b472b4ce541e1a32f2d0d'.lower():
        raise ValueError('factory policy mismatch; check the revision')
    if sha(s/'S10_description/s10_mjcf/mjcf/S10.xml')!='78579a9a4538969fb4fdfeb7ef8e81025a770172abd256f36f87f92dbd504d70':
        raise ValueError('scene mismatch; check the revision or line endings')
    out=Path(args.output).resolve();out.mkdir(exist_ok=False)
    env={**os.environ,'S10_SDK':os.path.relpath(sdk,ROOT) if os.name!='nt' or ROOT.drive==sdk.drive else str(sdk),
        'MPLBACKEND':'Agg','HEADLESS_FIT':'0','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}
    def invoke(*cmd):
        subprocess.run([sys.executable,'-B','-u',*map(str,cmd)],cwd=ROOT,env=env,check=True)
    invoke('audit_results.py')
    invoke('recover.py')
    invoke('export_header.py','--verify')
    groups=['directions']
    if args.all:groups+=['regular','durations','variation','obstacle','linearity','mixtures']
    for group in groups:invoke('crosscheck.py',group,out/f'eval-{group}.jsonl')
    if args.all:invoke('audit_results.py',out/'eval',out/'summary.csv')
    if args.cpp:
        invoke('bridge_test.py','--build','--replay','--paired',out/'cpp.jsonl')
        invoke('make_replay.py',out/'eval.bin')
    print('Results written to',out)
if __name__=='__main__':main()
