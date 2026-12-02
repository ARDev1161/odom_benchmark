#pragma once
// Experimental replay-only policy. No reference pose, no filter state,
// no future samples. A disagreement is not proof that LiDAR is wrong.
// Compare actual wheel/gyro observations over the LiDAR acquisition interval.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
namespace lidar_consistency {
using Time=std::int64_t;
struct Sample { Time stamp; double value; };
class History {
    std::deque<Sample> samples_;
public:
    void push(Time t,double v) {
        if(!std::isfinite(v)||t<=0||(!samples_.empty()&&t<=samples_.back().stamp))return;
        samples_.push_back({t,v});
        while(samples_.size()>1&&samples_[1].stamp<t-500000000)samples_.pop_front();
    }
    std::optional<double> mean(Time a,Time b,Time max_age)const {
        if(a<=0||b<=a||max_age<=0||samples_.empty())return {};
        auto it=std::upper_bound(samples_.begin(),samples_.end(),a,
            [](Time t,const Sample& s){return t<s.stamp;});
        if(it==samples_.begin())return {};
        --it;auto t=a;double sum=0.;
        while(t<b){
            const auto next=std::next(it);
            Time end=next==samples_.end()?b:std::min(b,next->stamp);
            if(end<t||end-it->stamp>max_age)return {};
            sum+=it->value*static_cast<double>(end-t);
            t=end;if(t<b)it=next;
        }
        return sum/static_cast<double>(b-a);
    }
};
struct Result { double scale{1.}; unsigned axes{}; double disagreement{}; };
class Reference {
    History vx_,vy_,wz_;
public:
    void wheel(Time t,double x,std::optional<double> y){
        vx_.push(t,x);if(y)vy_.push(t,*y);
    }
    void gyro(Time t,double w){wz_.push(t,w);}
    Result compare(Time a,Time b,const std::array<double,3>& v)const{
        const std::array<std::optional<double>,3> mean={vx_.mean(a,b,100000000),
            vy_.mean(a,b,100000000),wz_.mean(a,b,30000000)};
        // Fixed, exploratory velocity scales, not calibration or likelihood.
        // Bounded smooth inflation rather than quarantine. A differential
        // drive contributes no lateral observation. No evidence -> unchanged.
        const std::array<double,3> scale={.10,.10,.15};
        Result r;
        for(unsigned i=0;i<3;++i)if(mean[i]){
            ++r.axes;
            r.disagreement=std::max(r.disagreement,std::abs(v[i]-*mean[i])/scale[i]);
        }
        r.scale=1.+std::min(99.,r.disagreement*r.disagreement);
        return r;
    }
};
}
