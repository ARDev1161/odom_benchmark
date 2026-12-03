#include "three_source_policy.hpp"
#include <cassert>
int main(){
    using namespace three_source;
    assert(classify(0,.25,0)=="imu");
    assert(classify(.25,0,0)=="wheel");
    assert(classify(0,0,.25)=="flow");
    assert(classify(0,.12,.25).empty());
    Policy p;const Time a=1000000000,b=a+50000000;
    p.camera(a,b,0);assert(p.blame(b).empty());
    for(Time t=a;t<=b;t+=10000000){p.wheel(t,0);p.gyro(t,.25);}
    p.camera(a,b,0);assert(p.blame(b)=="imu");
    assert(p.blame(b-1).empty());assert(p.blame(b+250000001).empty());
    p.camera(b,b+50000000,0);assert(p.blame(b+50000000).empty());
    std::vector<double> c{1,.2,.2,4};inflate_yaw(c,2,100.);
    assert(c[0]==1&&c[1]==2&&c[2]==2&&c[3]==400);
}
