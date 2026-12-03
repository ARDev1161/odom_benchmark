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
    Policy q;
    for(Time t=a;t<=b;t+=10000000){q.wheel(t,0);q.gyro(t,.25);}
    q.camera(a,b,0);assert(q.blame(b)=="imu");
    assert(q.blame(b-1).empty());assert(q.blame(b+250000001).empty());
    q.camera(b,b+50000000,0);assert(q.blame(b+50000000).empty());
    Policy r;
    for(Time t=a;t<=b;t+=10000000){r.wheel(t,.25);r.gyro(t,0);}
    r.camera(a,b,0);assert(r.wheel_blocked());
    assert(r.blame(b+250000001).empty()&&r.wheel_blocked());
    for(int k=0;k<3;++k){
        const Time lo=b+10000000+k*50000000,hi=lo+40000000;
        for(Time t=lo;t<=hi;t+=10000000){r.wheel(t,0);r.gyro(t,0);}
        r.camera(lo,hi,0);assert(r.wheel_blocked()==(k<2));
    }
    std::vector<double> c{1,.2,.2,4};inflate_yaw(c,2,100.);
    assert(c[0]==1&&c[1]==2&&c[2]==2&&c[3]==400);
}
