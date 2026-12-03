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
    Policy latch(3000000000LL);
    for(Time t=a;t<=b;t+=10000000){latch.wheel(t,0);latch.gyro(t,.25);}
    latch.camera(a,b,0);assert(latch.blame(b+1000000000)=="imu");
    assert(latch.blame(b-1).empty()&&latch.blame(b+3000000001LL).empty());
    latch.camera(b+500000000,b+550000000,0);assert(latch.blame(b+550000000)=="imu");
    for(int k=0;k<3;++k){
        const Time lo=b+600000000+k*50000000,hi=lo+40000000;
        for(Time t=lo;t<=hi;t+=10000000){latch.wheel(t,0);latch.gyro(t,0);}
        latch.camera(lo,hi,0);assert(latch.blame(hi)==(k<2?"imu":""));
    }
    Policy conflict(3000000000LL);
    for(Time t=a;t<=b;t+=10000000){conflict.wheel(t,0);conflict.gyro(t,.25);}
    conflict.camera(a,b,0);assert(conflict.blame(b)=="imu");
    for(Time t=b+10000000;t<=b+50000000;t+=10000000){conflict.wheel(t,.25);conflict.gyro(t,0);}
    conflict.camera(b+10000000,b+50000000,0);assert(conflict.blame(b+50000000).empty());
    std::vector<double> c{1,.2,.2,4};inflate_yaw(c,2,100.);
    assert(c[0]==1&&c[1]==2&&c[2]==2&&c[3]==400);
}
