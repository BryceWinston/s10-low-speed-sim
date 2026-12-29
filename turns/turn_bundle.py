"""Build the positive-turn variant of the offline simulator adapter.
Command transport and the original SDK are outside this test.
"""
import json,argparse,sys,math,hashlib,os
from pathlib import Path as P
def prepare(root,sdk,dst,record):
    root=root.resolve();sdk=sdk.resolve();dst=dst.resolve()
    if dst.is_relative_to(root)or dst.is_relative_to(sdk):
        raise ValueError('Select a new output directory outside both inputs')
    meta=json.loads(record.read_bytes())
    if meta['axis']!='r' or len(meta['values'])!=54 or not all(math.isfinite(v)for v in meta['values']):
        raise ValueError('Unexpected positive-yaw vector')
    sys.path.insert(0,str(root/'obstacles'))
    import passage
    dst.mkdir(parents=True,exist_ok=False)
    params=json.loads((root/'obstacles'/'selected.json').read_bytes())
    folder,run=passage.prepare(root,sdk,dst,params)
    settings=folder/'trialD.json'
    before=json.loads(settings.read_bytes())
    original=json.loads((folder/'offline-coefficients.json').read_bytes())
    assert before==original['coefficients']
    assert before['r']!=meta['values']
    before['r']=meta['values']
    settings.write_text(json.dumps(before,indent=2)+'\n',encoding='utf8')
    run('controller_f.py');run('export_header.py');run('export_header.py','--verify')
    final=json.loads((folder/'offline-coefficients.json').read_bytes())
    original['coefficients']['r']=meta['values']
    assert original==final
    print('Only positive yaw changed. Profile',meta['candidate'],'SHA256',hashlib.sha256(record.read_bytes()).hexdigest(),flush=True)
    return folder,run,passage
def main():
    if not __debug__:raise RuntimeError('Assertions must remain enabled')
    p=argparse.ArgumentParser()
    for key in ('source','sdk','out','profile'):p.add_argument('--'+key,type=P,required=True)
    p.add_argument('--mode',choices=('setup','quick','full','pairs'),default='quick')
    p.add_argument('--episodes',type=P)
    a=p.parse_args()
    out=a.out.resolve();episodes=a.episodes.resolve()if a.episodes else None
    folder,run,h=prepare(a.source.resolve(),a.sdk.resolve(),out,a.profile.resolve())
    if a.mode=='setup':return
    if a.mode=='pairs':
        if not episodes:raise ValueError('Provide test episodes')
        run('bridge_test.py','--build')
        return h.obstacles(folder,out,episodes)
    h.closed(out,run,a.mode=='full')
if __name__=='__main__':main()
