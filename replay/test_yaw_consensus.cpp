#include "yaw_consensus.hpp"
#include <cassert>
using namespace yaw_consensus;
int main(){
    assert(classify(.1,.35,.11)==Culprit::gyro);
    assert(classify(.35,.1,.11)==Culprit::wheel);
    assert(classify(.1,.11,.35)==Culprit::lidar);
    assert(classify(.1,.11,.12)==Culprit::none);
    assert(classify(-.3,0.,.3)==Culprit::none);
    assert(classify(0.,.1,.2)==Culprit::none);
    constexpr Time a=1000000000,b=a+100000000;
    Policy p({"front","rear"});
    for(auto t=a;t<=b;t+=10000000){p.wheel(t,.1);p.gyro(t,.35);}
    p.lidar("front",a,b,.11);
    assert(p.culprit(b)==Culprit::none); // no double-count, no quorum yet
    p.lidar("rear",a,b,.35);
    assert(p.culprit(b)==Culprit::none); // contradictory family
    p.lidar("rear",a,b,.11);
    assert(p.culprit(b)==Culprit::gyro);
    assert(p.scale(b,Culprit::gyro)==10000.);
    assert(p.scale(b,Culprit::wheel)==1.);
    assert(p.culprit(b+300000001)==Culprit::none);
    for(auto t=b+10000000;t<=b+100000000;t+=10000000){p.wheel(t,.1);p.gyro(t,.1);}
    p.lidar("front",b+10000000,b+100000000,.11);
    p.lidar("rear",b+10000000,b+100000000,.11);
    assert(p.culprit(b+100000000)==Culprit::none);
    Policy cam({"front"});
    for(auto t=a;t<=b;t+=10000000){cam.wheel(t,.1);cam.gyro(t,.35);}
    cam.camera(a,b,.11);
    assert(cam.culprit(b)==Culprit::gyro); // no lidar, independent image yaw
    cam.lidar("front",a,b,.35);
    assert(cam.culprit(b)==Culprit::none); // conflicting external votes
    assert(cam.culprit(b+300000001)==Culprit::none);
    Policy good({"front"});
    for(auto t=a;t<=b;t+=10000000){good.wheel(t,.1);good.gyro(t,.11);}
    good.camera(a,b,.35);
    assert(good.culprit(b)==Culprit::none); // camera alone is the outlier
    good.lidar("front",a,b,.1);
    assert(good.culprit(b)==Culprit::none);
    Policy missing({"front"});missing.lidar("front",a,b,100.);
    assert(missing.culprit(b)==Culprit::none);
}
