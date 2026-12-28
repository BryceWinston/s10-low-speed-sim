// Independent simulation adapter for comparing S10 observations and actions.
// No ROS, DDS, device API, file access or direct actuation.
// Supply both the 57-element observation and the original network prediction.
// One instance represents one simulated episode in the policy phase, at 50 Hz.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "motion_coefficients.hpp"
namespace s10study {
using Obs=std::array<float,57>;
using Output=std::array<float,16>;
using Vec=std::array<double,3>;
enum class Mode {Left,Right,Turn,Reverse,Roll,Hold,Factory};
inline bool gait(Mode m){return int(m)<4;}
inline double bound(double x,double l,double h){return std::min(h,std::max(l,x));}
inline double ease(double t){t=bound(t,0,1);return t*t*(3-2*t);}
inline double front(int u){return u<2?1.:-1.;}
inline double side(int u){return u%2?-1.:1.;}
inline Mode classify(const Obs&o,Mode old){
    const double x=std::abs(o[6]),y=std::abs(o[7]),r=std::abs(o[8]);
    if(x>.17||y>.113||r>.16||o[5]>-.96)return Mode::Factory;
    if(std::max({x,y,r})<.004)return old==Mode::Factory?Mode::Factory:Mode::Hold;
    if(y>.006&&y>.29*r)return o[7]>0?Mode::Left:Mode::Right;
    if(r>.011)return o[8]>0?Mode::Turn:Mode::Reverse;
    return Mode::Roll;
}
inline Output blend(const Output&from,const Output&to,double pct){
    const float a=float(ease(pct)),b=float(1.-ease(pct));Output val;
    for(int i=0;i<16;++i)val[i]=b*from[i]+a*to[i];
    return val;
}
inline void leg(Output&out,int i,double abduction,double pitch,double knee,double wheel){
    out[3*i]=float((abduction-.05f*side(i))/.125);
    out[3*i+1]=float((pitch+.35f*front(i))/.25);
    out[3*i+2]=float((knee-.65f*front(i))/.25);
    out[12+i]=float(wheel/5.);
}
inline Output rolling(double u,bool stop){
    Output result{};
    for(int i=0;i<4;++i)
        leg(result,i,.017*side(i)+.0118,-.325*front(i),.65*front(i),stop?0.:(-u+.18*side(i)*.008)/.081);
    return result;
}
inline Output oscillate(const Obs&x,Mode mode,int age){
    const double *p=coefficients[int(mode)];
    const double *h=p+34;
    double theta=age*p[2]*.02*2*3.14159265358979323846+p[18];
    double s=std::sin(theta),c=std::cos(theta),ss=2*s*c,cc=2*c*c-1;
    double offset=std::cos(theta+p[6]);
    double steer=p[28]*s+p[29]*c+p[30]*ss+p[31]*cc;
    double advance=p[32]*s+p[33]*c;
    const double gyro=p[19]*(x[8]-4.*x[2]);
    float wheel_sum=x[37]+x[38]+x[39]+x[40];
    const double adjust=p[20]*(x[6]+.081*wheel_sum*5.);
    Output out{};
    for(int i=0;i<4;i++){
        double a=side(i),f=front(i),d=a*f;
        double step=p[3]*d*s*(x[7]+f*x[8]*.228)/.05;
        double tilt=p[0]*a+step+p[7]+p[10]*d*c+p[16]*std::sin(theta+p[6]);
        double bend=p[1]+a*p[8]-p[4]*d*offset*(1+a*p[12])+p[5]*a*step+p[13]*(2*offset*offset-1)+p[17]*a*offset;
        leg(out,i,tilt,f*(-.5*bend+p[14])+p[9],f*bend,
            -(x[6]+p[15]-.181*a*(x[8]+p[11]))/.081);
        out[12+i]+=float(bound((-adjust+a*.18*gyro)/.405,-2.3,2.3));
        out[3*i]+=float((p[22]*x[4]-p[21]*4.*x[0]+p[27]*a*ss)/.125);
        out[3*i+1]+=float((-p[24]*x[3]-p[23]*4.*x[1])/.25);
        out[3*i+2]+=float(a*(p[25]*ss+p[26]*cc)/.25);
        double hip=a*(h[0]*s+h[1]*c)+f*(h[2]*s+h[3]*c)+h[4]*ss+h[5]*cc;
        double pitch=h[6]*s+h[7]*c+a*(h[8]*s+h[9]*c)+f*(h[10]*s+h[11]*c);
        double knee=f*(h[12]*s+h[13]*c)+d*(h[14]*s+h[15]*c)+(h[16]*s+h[17]*c)+d*(h[18]*ss+h[19]*cc);
        out[3*i]+=float(hip/.125);
        out[3*i+1]+=float(pitch/.25);
        out[3*i+2]+=float(knee/.25);
        out[12+i]+=float((.181*a*steer-advance)/.405);
    }
    return out;
}
// Estimated velocity in the yaw-only frame. Contact selection uses the
// predicted height of the lower cylinder rim. No simulator pose is available.
inline Vec velocity(const Obs&x){
    const double wx=4.*x[0],wy=4.*x[1],wz=4.*x[2],gx=x[3],gy=x[4],gz=x[5];
    double height[4],u[4],v[4],w[4],highest=-1.e3;
    for(int j=0;j<4;j++){
        const double a=side(j),f=front(j);int i=3*j;
        double hx=x[9+i]+.05*a,hy=x[10+i]-.35*f,kn=x[11+i]+.65*f;
        double d0=20.*x[25+i],d1=20.*x[26+i],d2=20.*x[27+i],d3=20.*x[37+j];
        double c=std::cos(hx),s=std::sin(hx),dot=gy*c-gz*s;
        double factor=.081/std::sqrt(std::max(1.e-6,gx*gx+gy*gy+gz*gz-dot*dot));
        double edge=(dot>=0?.0185:-.0185)-dot*factor;
        double dx=factor*gx,dy=factor*gy+c*edge,dz=factor*gz-s*edge;
        double ax=.2277*f,ay=.0574*a,by=ay+.0779*a*c,bz=-.0779*a*s;
        double tx=ax+.18*std::sin(hy),ty=by-.18*std::cos(hy)*s,tz=bz-.18*std::cos(hy)*c;
        double rx=tx+.18*std::sin(hy+kn)+dx;
        double ry=ty+.045891*a*c-.18*std::cos(hy+kn)*s+dy;
        double rz=tz-.045891*a*s-.18*std::cos(hy+kn)*c+dz;
        double ex=d1*(rx-ax)+d2*(rx-tx)+d3*dx;
        double ey=d1*(ry-by)+d2*(ry-ty)+d3*dy;
        double ez=d1*(rz-bz)+d2*(rz-tz)+d3*dz;
        u[j]=-(wy*rz-wz*ry-c*ez-s*ey);
        v[j]=-(wz*rx-wx*rz+d0*rz+s*ex);
        w[j]=-(wx*ry-wy*rx-d0*(ry-ay)+c*ex);
        height[j]=gx*rx+gy*ry+gz*rz;highest=std::max(highest,height[j]);
    }
    double U=0,V=0,W=0,total=0;
    for(int j=0;j<4;j++){
        double k=std::max(0.,1.-(highest-height[j])/.0003);
        U+=u[j]*k;V+=v[j]*k;W+=w[j]*k;total+=k;
    }
    double cp=std::sqrt(std::max(.00001,gy*gy+gz*gz)),sr=-gy/cp,cr=-gz/cp;
    return {{(cp*U+gx*(sr*V+cr*W))/total,(cr*V-sr*W)/total,(wy*sr+wz*cr)/cp}};
}
inline double lat(Mode m,double v){
    const double pos[]={0,.012,.025,.04,.055,.07,.095,.13};
    const double left[]={0,.035,.0405,.046,.052,.061,.081,.104};
    const double neg[]={0,.020,.035,.044,.055,.065,.085,.12};
    const double right[]={0,.005,.015,.034,.059,.084,.104,.113};
    const bool f=m==Mode::Left;
    const double *x=f?pos:neg,*y=f?left:right;
    double h=std::abs(v),k=f?1.:-1.;
    for(int i=1;i<8;i++)if(h<=x[i])return k*(y[i-1]+(y[i]-y[i-1])*(h-x[i-1])/(x[i]-x[i-1]));
    return k*y[7];
}
struct Observer {
    std::array<Vec,128> ring{};
    Vec total{},trim{},integral{},target{};
    double refresh=0.;
    void update(Obs &x,Mode m,int count){
        const double period=50./coefficients[int(m)][2];const int n=int(period);
        if(n<2||n+1>int(ring.size()))return;
        if(count==1)refresh=std::nearbyint(period)+35.;
        auto q=velocity(x);
        bool left=m==Mode::Left,right=m==Mode::Right;
        const double *cfg=leftGain;
        if(left){q[1]+=.0028*cfg[3];q[2]+=.0021*cfg[4];}
        else if(right){q[1]-=.0008;q[2]+=.0013;}
        else{q[1]+=.00075;q[2]+=m==Mode::Turn?.0006:-.0006;}
        int at=(count-1)%(n+1);
        for(int i=0;i<3;i++){total[i]+=q[i];if(count>n+1)total[i]-=ring[at][i];}
        ring[at]=q;
        if((left&&count>=refresh)||(!left&&count>=n+23)){
            if(left)refresh+=period;
            Vec err{};
            for(int i=0;i<3;i++){
                err[i]=x[6+i]-(total[i]-(n+1-period)*ring[count%(n+1)][i])/period;
                if(left)err[i]=std::copysign(std::max(0.,std::abs(err[i])-cfg[7]),err[i]);
            }
            double a=err[0],b=err[1],z=err[2];
            if(left){
                b*=.45;z=(z+1.6*b)*.8;a+=.34*b+.21*z;
                b*=cfg[5];z*=cfg[6];
            }else if(right){b*=1.43;z=1.65*(z-.12*b);a-=.16*z;}
            else{z*=1.18;a-=.116*z;}
            Vec u={{a,b,z}},limit=left?Vec{{.014,.008,.045}}:Vec{{.021,.019,.065}};
            for(int i=0;i<3;i++){
                double l=limit[i];
                integral[i]=bound((left?.945:.999)*integral[i]+(left?cfg[1]*period*.02:.57*.02)*u[i],-l,l);
                target[i]=bound(integral[i]+(left?cfg[0]:.29)*u[i],-l,l);
            }
        }
        Vec request={{x[6],x[7],x[8]}};
        if(left||right)request[1]=lat(m,x[7]);
        else if(m==Mode::Turn)request[2]*=1.04;
        for(int i=0;i<3;i++){
            trim[i]+=(left?cfg[2]:.20)*(target[i]-trim[i]);request[i]+=trim[i];
        }
        if(left)request[1]=bound(request[1],.008,.104);
        if(right)request[1]=bound(request[1],-.116,-.004);
        if(left||right)request[1]=bound(request[1],-.057,.057);
        for(int i=0;i<3;++i)x[6+i]=float(request[i]);
    }
};
struct Adapter{
    Mode mode=Mode::Factory,previous=Mode::Factory;
    int ticks=0,previousAge=0,soft=0,brake=0;
    Observer obs;
    Output start{};
    Vec cmd{};
    void reset(){*this=Adapter{};}
    // False reports an invalid simulator observation. The harness aborts
    // that trial. Inputs are the unscaled network observation and its own
    // 16-vector output. The simulator applies the normal action scales.
    bool simulate(Obs x,const Output &standard,Output &y){
        for(float v:x)if(!std::isfinite(v))return false;
        for(float v:standard)if(!std::isfinite(v))return false;
        Mode next=classify(x,mode);
        if(next!=mode){
            previous=mode;previousAge=ticks;
            brake=gait(previous)&&next==Mode::Hold?stopAt[int(previous)]:0;
            soft=next==Mode::Hold?22:next==Mode::Factory?9:mode==Mode::Factory?29:20;
            mode=next;ticks=0;obs=Observer{};
            for(int i=0;i<16;i++)start[i]=x[41+i];
        }
        ++ticks;
        if(mode!=Mode::Hold)cmd={{x[6],x[7],x[8]}};
        if(mode==Mode::Factory)y=standard;
        else if(mode==Mode::Roll||mode==Mode::Hold)y=rolling(x[6],mode==Mode::Hold);
        else{obs.update(x,mode,ticks);y=oscillate(x,mode,ticks-1);}
        if(brake){
            if(ticks<brake){
                for(int j=0;j<3;j++)x[6+j]=float(cmd[j]);
                y=blend(oscillate(x,previous,previousAge+ticks-1),y,double(ticks)/brake);
            }
        }else if(ticks<soft)y=blend(start,y,double(ticks)/soft);
        for(float v:y)if(!std::isfinite(v))return false;
        return true;
    }
};
}
