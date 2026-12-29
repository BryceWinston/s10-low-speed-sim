// Handback from forward rolling to the unmodified simulator network.
// The caller gives that network the observation returned by query().
// A copy previews the query. Only simulate() advances the history.
struct Handback {
    int holds=0,phase=-1,positive=0;
    double speed=0.,last=0.,idle=0.,pulse=0.;
    bool armed=false,moving=false;
    float step(const Obs&x,Mode mode,int ticks){
        const auto &p=handbackParams;
        const double v=x[6];
        const bool straight=std::abs(double(x[7]))<=.001&&std::abs(double(x[8]))<=.001;
        const int prior=positive;
        positive=(mode==Mode::Roll&&straight&&v>.008)?std::min(500,positive+1):0;
        pulse=0.;
        if(mode!=Mode::Factory||!(v>.30&&v<.83)||!straight||double(x[5])>-.959){
            armed=false;return x[6];
        }
        if(prior>=20){
            armed=true;moving=false;
            speed=0.;holds=0;phase=-1;last=v;idle=0.;
        }
        if(!armed)return x[6];
        if(std::abs(v-last)>.02||ticks>253){armed=false;return x[6];}
        const double frontSpeed=-.81*double(x[37]+x[38]);
        const double rearSpeed=-.81*double(x[39]+x[40]);
        const double rate=.5*(frontSpeed+rearSpeed);
        speed+=.26*(rate-speed);
        if(speed>.73*v)moving=true;
        if(!moving||ticks<18)return x[6];
        if((.63*rate+.37*frontSpeed<p[0]*v&&speed<.93*v)||std::min(frontSpeed,rearSpeed)<p[12]*v)++holds;
        else holds=std::max(0,holds-1);
        if(phase<0&&holds>int(p[6]))phase=0;
        if(phase<0)return x[6];
        const int age=phase++,duration=int(p[1]);
        if(age<duration){
            pulse=ease((age+1)/std::max(3.,.34*duration))*ease((duration-age)/std::max(4.,.42*duration));
            pulse*=ease((-double(x[5])-.963)/.028);
            const double gx=x[3],gy=x[4],gz=x[5];
            const double wx=4.*x[0],wy=4.*x[1],wz=4.*x[2];
            const double tip=gx+p[9]*(wz*gy-wy*gz),bank=gy+p[9]*(wx*gz-wz*gx);
            if(p[4]>0.)pulse*=ease((p[4]-std::max(std::abs(tip),std::abs(gx)))/p[5]);
            if(p[10]>0.)pulse*=ease((p[10]-std::max(std::abs(bank),std::abs(gy)))/(.5*p[10]));
            return x[6];
        }
        if(age>=duration+int(p[7])&&holds>=21)idle=std::min(1.,idle+.06);
        else idle=std::max(0.,idle-.04);
        return float(v*(1.-idle*p[8]));
    }
    void apply(Output&out,const Obs&x)const{
        if(pulse<=0.)return;
        for(int j=0;j<4;++j){
            double delta=j<2?handbackParams[2]:-handbackParams[3];
            double factor=1.;
            if(handbackParams[11]>0.)for(int k=1;k<=2;++k){
                const double error=.25*out[3*j+k]-x[9+3*j+k];
                const double step=pulse*(k==1?-.5*delta:delta);
                if(std::abs(step)>1.e-12&&error*step>=0.)
                    factor=std::min(factor,std::max(0.,(handbackParams[11]-std::abs(error))/std::abs(step)));
            }
            out[3*j+1]=float(double(out[3*j+1])-2.*delta*pulse*factor);
            out[3*j+2]=float(double(out[3*j+2])+4.*delta*pulse*factor);
        }
    }
};
