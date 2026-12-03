#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>
#include <vector>
namespace linear_trust {
using Time=std::int64_t;
struct Sample{Time t;double vx,wz;};
class Policy {
    std::deque<Sample> w_;
    Time last_camera_=0,last_bad_=0;unsigned bad_=0,good_=0;
    bool active_=false;
    std::optional<double> mean(Time a,Time b)const{
        if(b<=a||w_.empty()||w_.front().t>a)return {};
        auto i=std::upper_bound(w_.begin(),w_.end(),a,[](Time t,const Sample& s){return t<s.t;});
        if(i==w_.begin())return {};
        --i;double integral=0.;const Time lo=a;
        while(a<b){
            auto n=i+1;Time end=n==w_.end()?b:std::min(b,n->t);
            if(end<=a||end-i->t>100000000)return {};
            integral+=(end-a)*i->vx;a=end;
            if(a<b)i=n;
        }
        return integral/(b-lo);
    }
public:
    void wheel(Time t,double v,double w){
        if(t<=0||!std::isfinite(v)||!std::isfinite(w)||(!w_.empty()&&t<=w_.back().t))throw std::runtime_error("wheel history");
        w_.push_back({t,v,w});
        while(w_.size()>1&&w_[1].t<t-500000000)w_.pop_front();
    }
    void camera(Time a,Time b,double vx,double wz,double ry){
        if(a<=0||b<=a||a<=last_camera_||!std::isfinite(vx)||!std::isfinite(wz)||!std::isfinite(ry))throw std::runtime_error("camera interval");
        if(last_camera_&&a-last_camera_>250000000){bad_=good_=0;}
        last_camera_=b;
        auto v=mean(a,b);if(!v){bad_=good_=0;return;}
        const double dt=(b-a)*1e-9;
        const double base=vx+2*std::sin(wz*dt/2)/dt*ry;
        const double residual=std::abs(*v-base);
        if(residual>.05){good_=0;if(bad_<2)++bad_;if(bad_>=2){active_=true;last_bad_=b;}}
        else if(residual<.025){bad_=0;if(good_<3)++good_;if(good_>=3)active_=false;}
        else bad_=good_=0;
    }
    bool disagree(Time t)const{return active_&&t>=last_bad_&&t-last_bad_<=250000000;}
};
inline void inflate_vx(std::vector<double>& c,std::size_t n,double scale){
    if(!n||c.size()!=n*n||!std::isfinite(scale)||scale<1.)throw std::runtime_error("covariance scale");
    const double s=std::sqrt(scale);
    for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j)c[i*n+j]*=(i==0?s:1.)*(j==0?s:1.);
}
}
