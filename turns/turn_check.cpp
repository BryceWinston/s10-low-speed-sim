// Accept the additional 90s turn records and three seconds to settle.
// Offline comparison with the Python simulator's query and output trace.
#include "motion_core.hpp"
#include <cstdio>
#include <cmath>
#include <limits>
#include <algorithm>
using namespace s10study;
template<class T> static bool get(FILE*f,T&v){return std::fread(&v,sizeof(v),1,f)==1;}
int main(int argc,char**argv){
    if(argc!=2||sizeof(float)!=4||!std::numeric_limits<float>::is_iec559)return 1;
    std::FILE*f=std::fopen(argv[1],"rb");if(!f)return 2;
    std::uint32_t magic=0,count=0;
    if(!get(f,magic)||magic!=2041707||!get(f,count)||!count||count>2048)return 3;
    unsigned long frames=0,active=0;double dq=0.,dy=0.;
    for(unsigned e=0;e<count;++e){
        Adapter session;
        std::uint32_t n=0;
        if(!get(f,n)||n>5000||!n)return 4;
        for(unsigned i=0;i<n;++i){
            Obs in{},request{};Output standard{},truth{},output{};
            if(!get(f,in)||!get(f,request)||!get(f,standard)||!get(f,truth))return 5;
            Obs q=session.query(in);
            if(!session.simulate(in,standard,output))return 6;
            for(int j=0;j<57;++j){
                double gap=std::abs(double(q[j])-request[j]);
                if(!std::isfinite(gap)||gap>1.e-6){
                    std::fprintf(stderr,"request mismatch %u %u %d %.9g\n",e,i,j,gap);return 7;
                }
                dq=std::max(dq,gap);
            }
            for(int j=0;j<16;++j){
                double gap=std::abs(double(output[j])-truth[j]);
                if(!std::isfinite(gap)||gap>1.e-5){
                    std::fprintf(stderr,"output mismatch %u %u %d %.9g\n",e,i,j,gap);return 8;
                }
                dy=std::max(dy,gap);
            }
            ++frames;if(q[6]!=in[6])++active;
        }
    }
    if(std::fgetc(f)!=EOF)return 9;
    std::fclose(f);
    std::printf("PASS %u episodes %lu frames, %lu outputs, %lu adjusted references, query max %.11g, output max %.11g\n",count,frames,16*frames,active,dq,dy);
    return 0;
}
