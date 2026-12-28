"""Create the little-endian C++ verification stream from the simulation only."""
from pathlib import Path
import numpy as np
import struct,sys
from rig import session,infer
def create(dest):
    files=sorted(Path('traces').glob('*-adapt.npz'))
    assert len(files)==6
    net=session()
    with Path(dest).open('xb') as f:
        f.write(struct.pack('<II',20261228,len(files)))
        for p in files:
            with np.load(p,allow_pickle=False)as d:
                X=d['obs'];Y=d['raw']
                assert X.shape==(650,57)and Y.shape==(650,16)
                B=np.vstack([infer(net,t)for t in X])
                m=np.column_stack((X,B,Y)).astype('<f4')
                assert np.isfinite(m).all()
                f.write(struct.pack('<I',len(X)))
                f.write(m.tobytes())
    print(len(files),'episodes,',len(files)*650,'frames')
if __name__=='__main__':create(sys.argv[1])
