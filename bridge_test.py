"""Build our own offline C++ core locally and compare outputs to Python."""
from pathlib import Path
import sys,time,os,subprocess,tempfile,ctypes as ct
import numpy as np,json
from controller_f import Candidate
from rig import session,infer
from export_header import render
def compile_local(path):
    assert Path('motion_coefficients.hpp').read_text(encoding='utf8')==render()
    flags=['g++','-std=c++17','-fno-fast-math','-O2','-Wall','-Wextra','-Werror','-pedantic','-shared']
    if os.name=='nt':flags+=['-static','-static-libstdc++','-static-libgcc']
    else:flags+=['-fPIC']
    subprocess.run(flags+['bridge.cpp','-o',str(path)],check=True)
class Portable:
    so=None
    @classmethod
    def load(cls,lib):
        s=ct.CDLL(str(lib.resolve()))
        T=np.ctypeslib.ndpointer(dtype='float32',flags='C_CONTIGUOUS')
        s.study_create.argtypes=[];s.study_create.restype=ct.c_void_p
        s.study_destroy.argtypes=[ct.c_void_p];s.study_destroy.restype=None
        s.study_infer.argtypes=[ct.c_void_p,T,T,T];s.study_infer.restype=ct.c_int;cls.so=s
    def __init__(self,net,p=None):
        self.net=net
        self.obj=self.so.study_create();self.changes=[]
    def __del__(self):
        if getattr(self,'obj',None):self.so.study_destroy(self.obj)
    def __call__(self,x):
        assert x.shape==(57,)
        a=infer(self.net,x)
        assert a.shape==(16,)
        r=np.empty(16,np.float32)
        if self.so.study_infer(self.obj,np.ascontiguousarray(x),np.ascontiguousarray(a),r):
            raise ValueError('invalid observation')
        return r
def repeat():
    p=session()
    count=0;largest=0.;timings=[]
    for item in sorted(Path('traces').glob('*-adapt.npz')):
        data=np.load(item,allow_pickle=False);x=data['obs'];y=data['raw']
        c=Portable(p);py=Candidate(p)
        t0=time.perf_counter()
        other=np.vstack([c(row)for row in x])
        timespan=time.perf_counter()-t0
        check=np.vstack([py(row)for row in x])
        assert np.max(np.abs(check-y))<1.e-5
        hz=np.max(np.abs(other-y))
        print(item.name,len(x),'max abs',float(hz),'reference plus adapter us/frame',round(timespan*1.e6/len(x),2))
        count+=len(x);largest=max(largest,float(hz))
    assert count==3900
    print('paired policy replay',count,'frames',count*16,'action values, max absolute deviation',largest)
    assert largest<1.e-5
    r=np.random.default_rng(70043)
    ids=0
    for trial in range(9):
        py=Candidate(p);c=Portable(p)
        peak=0.
        for j in range(8):
            cmd=r.uniform(-.095,.095,3)
            if j%4==2:cmd[:]=0.
            if j==5:cmd[0]=.42
            if j==1:cmd[1:]=0.
            if j==7:cmd[:2]=0.
            for k in range(85):
                x=r.normal(0,.035,57).astype(np.float32)
                x[3:6]=[.004,-.012,-.99992];x[6:9]=cmd
                if j==6 and k==7:x[5]=-.84
                yf=c(x)
                z=py(x);v=float(np.max(np.abs(yf-z)));peak=max(peak,v)
                ids+=1
        print('mixed transition group',trial,'max',peak)
        largest=max(largest,peak)
    print('additional transition checks',ids,'max absolute error overall',largest)
    assert largest<1.e-5
if __name__=='__main__':
    target=Path('local-bridge.dll'if os.name=='nt'else'local-bridge.so')
    if '--build' in sys.argv:compile_local(target)
    Portable.load(target)
    if '--replay'in sys.argv:repeat()
    if '--paired'in sys.argv:
        from crosscheck import run
        run('directions',sys.argv[sys.argv.index('--paired')+1],provider=Portable)
