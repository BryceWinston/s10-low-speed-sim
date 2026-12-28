// Independent comparison of simulated actions. Requires no ONNX or MuJoCo.
#include "motion_core.hpp"
#include <cstdint>
#include <cstdio>
#include <limits>
using namespace s10study;
template<typename T> static bool get(FILE*file,T&v){
    return std::fread(&v,sizeof(v),1,file)==1;
}
int main(int argc,char**argv){
    if(argc!=2||sizeof(float)!=4||!std::numeric_limits<float>::is_iec559)return 1;
    FILE *f=std::fopen(argv[1],"rb");if(!f)return 2;
    std::uint32_t signature=0,count=0;
    if(!get(f,signature)||signature!=20261228||!get(f,count)||count!=6)return 3;
    long frames=0;double largest=0;
    for(unsigned i=0;i<count;i++){
        Adapter core;
        std::uint32_t n=0;if(!get(f,n)||n!=650)return 4;
        for(unsigned t=0;t<n;t++){
            Obs input{};Output standard{},truth{},actual{};
            if(!get(f,input)||!get(f,standard)||!get(f,truth))return 5;
            if(!core.simulate(input,standard,actual))return 6;
            for(int j=0;j<16;j++){
                double delta=std::abs(double(truth[j])-actual[j]);
                if(!std::isfinite(delta)||delta>=1.e-5){
                    std::fprintf(stderr,"Mismatch in episode %u frame %u axis %d\n",i,t,j);return 7;
                }
                largest=std::max(largest,delta);
            }
            ++frames;
        }
    }
    if(std::fgetc(f)!=EOF)return 8;
    std::fclose(f);
    std::printf("PASS %ld offline frames, %ld outputs, max abs %.11g\n",frames,16*frames,largest);
    return 0;
}
