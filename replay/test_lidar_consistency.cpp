#include "lidar_consistency.hpp"
#include <cassert>
#include <cmath>
using namespace lidar_consistency;
int main(){
    History h;
    assert(!h.mean(100,200,50));
    h.push(100,1.);h.push(150,3.);h.push(250,99.);
    assert(std::abs(*h.mean(100,200,50)-2.)<1e-12);
    assert(!h.mean(100,210,50));
    assert(!h.mean(90,200,100));
    Reference r;
    auto a=1000000000LL,b=a+100000000;
    assert(r.compare(a,b,{1.,2.,3.}).scale==1.);
    for(auto t=a;t<=b;t+=10000000){r.wheel(t,0.2,{});r.gyro(t,.1);}
    auto ok=r.compare(a,b,{.2,50.,.1});
    assert(ok.axes==2&&std::abs(ok.scale-1.)<1e-12); // no invented differential lateral evidence
    auto conflict=r.compare(a,b,{.4,0.,.1});
    assert(conflict.axes==2&&std::abs(conflict.scale-5.)<1e-12);
    assert(r.compare(a,b,{200.,0.,.1}).scale==100.);
    assert(r.compare(b+200000000,b+300000000,{10.,0.,.1}).axes==0);
    Reference omni;
    for(auto t=a;t<=b;t+=10000000)omni.wheel(t,.2,.3);
    auto lateral=omni.compare(a,b,{.2,.6,0.});
    assert(lateral.axes==2&&std::abs(lateral.scale-10.)<1e-12);
}
