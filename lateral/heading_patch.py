"""Add the same bounded heading correction to two offline implementations."""
from pathlib import Path as P
def apply(folder,values):
    def replace(file,key,val):
        p=P(folder)/file;data=p.read_text(encoding='utf8')
        assert data.count(key)==1,(file,key)
        p.write_text(data.replace(key,val),encoding='utf8',newline='\n')
    assert len(values)==5
    replace('controller_f.py','class Candidate(Balance):','HEADING='+repr(tuple(values))+'\nclass Candidate(Balance):')
    replace('controller_f.py',"""        return action
    def __call__(self,x):""","""        if self.which=='y':
            if self.count==1:
                self.deviation=0.;self.avg_error=0.
            speed,coupling,smoothing,limit,leak=HEADING
            ny=float(x[4]);nz=float(x[5])
            den=max(1.e-6,ny*ny+nz*nz)
            yaw=-4.*(float(x[1])*ny+float(x[2])*nz)/den
            self.deviation=max(-.17,min(.17,(1.-leak)*self.deviation+.02*(yaw-float(x[8]))))
            self.avg_error+=smoothing*(self.deviation-self.avg_error)
            u=max(-limit,min(limit,-speed*self.avg_error))
            action[8]+=u
            action[6]+=coupling*u
        return action
    def __call__(self,x):""")
    replace('controller_f.py',"'y_feedback':DEFAULTS,","'y_feedback':DEFAULTS,'heading_feedback':HEADING,")
    old="constexpr double leftGain[8]='''+vec(p['y_feedback'])+''';"
    replace('export_header.py',old,old+"\nconstexpr double yawLoop[5]='''+vec(p['heading_feedback'])+''';")
    replace('motion_core.hpp','    double refresh=0.;','    double refresh=0.,deviation=0.,average=0.;')
    replace('motion_core.hpp','        for(int i=0;i<3;++i)x[6+i]=float(request[i]);',"""        const double current=x[8];
        for(int i=0;i<3;++i)x[6+i]=float(request[i]);
        if(left){
            const double ny=x[4],nz=x[5],den=std::max(1.e-6,ny*ny+nz*nz);
            const double yaw=-4.*(x[1]*ny+x[2]*nz)/den;
            deviation=bound((1.-yawLoop[4])*deviation+.02*(yaw-current),-.17,.17);
            average+=yawLoop[2]*(deviation-average);
            const double limit=yawLoop[3],u=bound(-yawLoop[0]*average,-limit,limit);
            x[8]=float(x[8]+u);
            x[6]=float(x[6]+yawLoop[1]*u);
        }""")
