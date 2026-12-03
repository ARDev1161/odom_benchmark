#include "linear_trust.hpp"
#include <cassert>
int main(){
    using namespace linear_trust;
    Policy p;const Time t=1000000000;
    for(Time a=t;a<=t+50000000;a+=10000000)p.wheel(a,.2,0);
    p.camera(t,t+50000000,0,0,0);assert(!p.disagree(t+50000000));
    for(Time a=t+60000000;a<=t+110000000;a+=10000000)p.wheel(a,.2,0);
    p.camera(t+60000000,t+110000000,0,0,0);assert(p.disagree(t+110000000));
    assert(!p.disagree(t+360000001));
    for(int i=0;i<3;++i){
        Time a=t+120000000+i*60000000,b=a+50000000;
        for(Time j=a;j<=b;j+=10000000)p.wheel(j,.2,0);
        p.camera(a,b,.2,0,0);
        assert(p.disagree(b)==(i<2));
    }
    std::vector<double> c{1,.2,.2,4};inflate_vx(c,2,100.);
    assert(c[0]==100&&c[1]==2&&c[2]==2&&c[3]==4);
}
