// Plain simulation interface for Python differential tests.
#include "motion_core.hpp"
#ifdef _WIN32
#define EXPORTED extern "C" __declspec(dllexport)
#else
#define EXPORTED extern "C" __attribute__((visibility("default")))
#endif
EXPORTED void* study_create(){return new s10study::Adapter;}
EXPORTED void study_destroy(void*p){delete static_cast<s10study::Adapter*>(p);}
EXPORTED int study_infer(void*p,const float* x,const float* ref,float* y){
    if(!p||!x||!ref||!y)return -1;
    s10study::Obs in{};s10study::Output r{},out{};
    std::copy_n(x,in.size(),in.begin());std::copy_n(ref,r.size(),r.begin());
    if(!static_cast<s10study::Adapter*>(p)->simulate(in,r,out))return -2;
    std::copy(out.begin(),out.end(),y);return 0;
}
