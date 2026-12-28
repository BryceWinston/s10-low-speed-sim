"""Run the generated Python adapter, then save inputs for a C++ consistency check.

Only the local simulator and C++ file reader are used. The replay stream can
be large. It stays in the chosen output directory and is not distributed.
"""
import argparse,os,sys,gc,struct,json
from pathlib import Path
from run import open_inputs,seed,archive,build,HERE

class Capture:
    def __init__(self,lab):
        self.lab=lab
    def test(self,*args,**kw):
        s,trace=self.lab.test(*args,**kw)
        self.obs=trace['obs']
        self.raw=trace['raw']
        import numpy as np
        tor=trace['torque'][:round(1000*kw['seconds'])]
        sq=(tor*tor).mean(axis=0)
        assert abs(float(np.sum(sq))-s['heat_proxy'])<1.e-8
        assert len(sq)==16
        self.joint=sq.tolist()
        return s,trace

def main():
    if not __debug__:raise RuntimeError('Use ordinary Python with assertions enabled')
    cli=argparse.ArgumentParser()
    cli.add_argument('--sdk',required=True,type=Path)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--count',type=int,default=156)
    opt=cli.parse_args()
    root=HERE.parent;sdk=opt.sdk.resolve();out=opt.out.resolve()
    if out.is_relative_to(root)or out.is_relative_to(sdk):raise ValueError('Use an output directory outside both input trees')
    if not 0<=opt.count<=156:raise ValueError('Expected 0 to 156 randomized cases')
    inputs=open_inputs(root,sdk)
    _,initial=seed(root)
    best=archive()('balanceB',1457)
    out.mkdir(parents=True,exist_ok=False)
    dst,_=build(root,out,inputs,initial,best)
    os.chdir(dst)
    sys.path.insert(0,str(dst))
    import numpy as np
    import rig,controller_f,crosscheck
    from held import grid,features
    assert all(Path(m.__file__).resolve().parent==dst for m in (rig,controller_f,crosscheck))
    params=crosscheck.prepare()
    cpp=(dst/'replay_core.cpp').read_text(encoding='utf8')
    for old,new in [('count!=6','count==0||count>158'),('n!=650','n==0||n>4600')]:
        assert cpp.count(old)==1
        cpp=cpp.replace(old,new)
    (dst/'replay_extended.cpp').write_text(cpp,encoding='utf8',newline='\n')
    cases=list(grid(5941271,opt.count))
    count=0
    with (out/'extended.bin').open('xb')as f,(out/'observed.jsonl').open('x',encoding='utf8')as dest:
        f.write(struct.pack('<II',20261228,len(cases)))
        for i,(name,terrain,idle,seconds,options)in enumerate(cases):
            sim=rig.Lab(terrain,settle=idle)
            model=controller_f.Candidate(sim.net,params)
            stock=Capture(sim)
            ref=features(stock,None,seconds,options)
            assert ref is not None
            record=Capture(sim)
            cost=features(record,model,seconds,options)
            if cost is None:raise RuntimeError('Simulation instability in '+name)
            frames=int((seconds+2.)*50)
            assert record.obs.shape==(frames,57)and record.raw.shape==(frames,16)
            base=np.vstack([rig.infer(sim.net,x)for x in record.obs])
            data=np.column_stack((record.obs,base,record.raw)).astype('<f4')
            assert np.isfinite(data).all()
            f.write(struct.pack('<I',frames));f.write(data.tobytes())
            print(json.dumps(dict(i=i,name=name,values=cost,factory=ref,original=stock.joint,proposed=record.joint),allow_nan=False),file=dest,flush=True)
            count+=frames
            if i%10==0:print('checked',name,'frames',count,flush=True)
            del record,stock,model,sim
            gc.collect()
    print(len(cases),'episodes,',count,'frames')
if __name__=='__main__':main()
