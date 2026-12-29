"""Build the extra experiment only inside a newly generated simulator adapter."""
from pathlib import Path
import shutil,json
HERE=Path(__file__).resolve().parent
def apply(dst,parameters):
    assert len(parameters)==13 and parameters[1]>=8 and parameters[5]>0
    def update(file,old,new):
        f=dst/file;s=f.read_text(encoding='utf8')
        if s.count(old)!=1:raise RuntimeError('Controller mismatch at '+file+' '+old[:28])
        f.write_text(s.replace(old,new),encoding='utf8',newline='\n')
    trial=(HERE/'gentler.py').read_text(encoding='utf8')
    trial=trial.replace('self.frames=0','self.forward_frames=0')
    start=trial.index('            prev=self.which\n')
    trial=trial[:start]+'''            previous=self.forward_frames
            raw=super().__call__(x)
            straight=abs(float(x[7]))<=.001 and abs(float(x[8]))<=.001
            self.forward_frames=min(500,previous+1) if self.which=='roll' and straight and float(x[6])>.008 else 0
            self.request=x
            return self.response(x,raw,previous>=20)
    return Measured
'''
    trial=trial.replace('corr=original.copy();corr[6]=v*(1.-self.idle*standby)', 'corr=original.copy();corr[6]=v*(1.-self.idle*standby);self.request=corr')
    trial=trial.replace('abs(original[7])>.001 or abs(original[8])>.001 or original[5]>-.959','abs(float(original[7]))>.001 or abs(float(original[8]))>.001 or float(original[5])>-.959')
    (dst/'transition.py').write_text(trial,encoding='utf8',newline='\n')
    banner='from transition import trial_type\nHAND_BACK='+repr(tuple(parameters))+'\nCandidate=trial_type(Candidate,HAND_BACK)\n'
    update('controller_f.py','def bundle(output):',banner+'def bundle(output):')
    update('controller_f.py',"'heading_feedback':HEADING,","'heading_feedback':HEADING,'handback':HAND_BACK,")
    base="constexpr double yawLoop[5]='''+vec(p['heading_feedback'])+''';"
    update('export_header.py',base,base+"\nconstexpr double handbackParams[13]='''+vec(p['handback'])+''';")
    extra=(HERE/'tilt_aware.inc').read_text(encoding='utf8')
    update('motion_core.hpp','struct Adapter{',extra+'''struct Adapter{
    Handback transfer;
    Obs query(Obs input)const{
        const auto next=classify(input,mode);
        Handback copy=transfer;
        input[6]=copy.step(input,next,next==mode?ticks+1:1);
        return input;
    }''')
    update('motion_core.hpp','        ++ticks;', '        ++ticks;\n        transfer.step(x,mode,ticks);')
    update('motion_core.hpp','        for(float v:y)if(!std::isfinite(v))return false;',
           '        transfer.apply(y,x);\n        for(float v:y)if(!std::isfinite(v))return false;')
    update('motion_core.hpp','Supply both the 57-element observation and the original network prediction.',
           'Supply the original observation and the network result on query(observation).')
    update('bridge.cpp','EXPORTED int study_infer',r'''EXPORTED int study_query(void*p,const float*x,float*q){
    if(!p||!x||!q)return -1;
    s10study::Obs input{};std::copy_n(x,input.size(),input.begin());
    for(float v:input)if(!std::isfinite(v))return -2;
    auto next=static_cast<s10study::Adapter*>(p)->query(input);
    std::copy(next.begin(),next.end(),q);
    return 0;
}
EXPORTED int study_infer''')
    update('bridge_test.py','        s.study_infer.argtypes=','''        s.study_query.argtypes=[ct.c_void_p,T,T];s.study_query.restype=ct.c_int
        s.study_infer.argtypes=''')
    update('bridge_test.py','        a=infer(self.net,x)','''        self.request=np.empty(57,np.float32)
        if self.so.study_query(self.obj,np.ascontiguousarray(x),self.request):
            raise ValueError('invalid input query')
        a=infer(self.net,self.request)''')
