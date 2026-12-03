#pragma once
// Replay-only three-family angular agreement. Input histories are raw causal
// evidence, not posterior estimates. No vote without common interval support.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>
#include <stdexcept>
namespace three_source {
using Time=std::int64_t;
struct Sample{Time t;double v;};
class History{
    std::deque<Sample> q_;
public:
    void push(Time t,double v){
        if(t<=0||!std::isfinite(v)||(!q_.empty()&&t<=q_.back().t))throw std::runtime_error("history order");
        q_.push_back({t,v});
        while(q_.size()>1&&q_[1].t<t-500000000)q_.pop_front();
    }
    std::optional<double> integral(Time a,Time b,Time age)const{
        if(a<=0||b<=a||q_.empty())return {};
        auto i=std::upper_bound(q_.begin(),q_.end(),a,[](Time t,const Sample& s){return t<s.t;});
        if(i==q_.begin())return {};
        --i;double total=0.;
        while(a<b){
            auto next=i+1;const Time end=next==q_.end()?b:std::min(b,next->t);
            if(end<=a||end-i->t>age)return {};
            total+=(end-a)*i->v;a=end;
            if(a<b)i=next;
        }
        // Divide by the original interval duration at the call site.
        return total;
    }
};
inline std::string classify(double w,double g,double c){
    if(!std::isfinite(w)||!std::isfinite(g)||!std::isfinite(c))return {};
    const double wg=std::abs(w-g),wc=std::abs(w-c),gc=std::abs(g-c);
    if(wg<=.08&&wc>=.15&&gc>=.15)return "flow";
    if(wc<=.08&&wg>=.15&&gc>=.15)return "imu";
    if(gc<=.08&&wg>=.15&&wc>=.15)return "wheel";
    return {};
}
class Policy{
    History wheel_,gyro_;
    Time stamp_=0;std::string culprit_;
    bool wheel_blocked_=false;unsigned good_=0;
    Time hold_ns_=0,corroborated_=0;std::string latched_;unsigned recovery_=0;
public:
    explicit Policy(Time hold_ns=0):hold_ns_(hold_ns){if(hold_ns<0)throw std::runtime_error("negative hold");}
    void wheel(Time t,double w){wheel_.push(t,w);}
    void gyro(Time t,double w){gyro_.push(t,w);}
    void camera(Time a,Time b,double w){
        if(b<=stamp_)throw std::runtime_error("camera interval order");
        if(stamp_&&b-stamp_>250000000)recovery_=0;
        stamp_=b;culprit_.clear();
        auto x=wheel_.integral(a,b,100000000),y=gyro_.integral(a,b,30000000);
        if(!x||!y||b<=a||!std::isfinite(w)){good_=0;recovery_=0;return;}
        const double v=*x/(b-a),g=*y/(b-a);
        culprit_=classify(v,g,w);
        const bool agreement=std::max({std::abs(v-g),std::abs(v-w),std::abs(g-w)})<=.08;
        if(hold_ns_){
            if(!culprit_.empty()){
                recovery_=0;
                if(!latched_.empty()&&b-corroborated_<=hold_ns_&&latched_!=culprit_){
                    // Contradictory attribution: abstain, never accuse two sources.
                    latched_.clear();corroborated_=0;
                }else{latched_=culprit_;corroborated_=b;}
            }else if(agreement){
                if(recovery_<3)++recovery_;
                if(recovery_>=3){latched_.clear();corroborated_=0;}
            }else recovery_=0;
        }
        if(culprit_=="wheel"){wheel_blocked_=true;good_=0;}
        else if(std::max({std::abs(v-g),std::abs(v-w),std::abs(g-w)})<=.08){
            if(good_<3)++good_;
            if(good_>=3)wheel_blocked_=false;
        }else good_=0;
    }
    bool wheel_blocked()const{return wheel_blocked_;}
    std::string blame(Time now)const{
        if(hold_ns_)return corroborated_>0&&now>=corroborated_&&now-corroborated_<=hold_ns_?latched_:std::string{};
        return stamp_>0&&now>=stamp_&&now-stamp_<=250000000?culprit_:std::string{};
    }
};
inline void inflate_yaw(std::vector<double>& c,std::size_t n,double scale){
    if(!n||c.size()!=n*n||!std::isfinite(scale)||scale<1.)throw std::runtime_error("covariance scale");
    // Congruence D R D: preserve positive definiteness and correlation,
    // rather than only inflating diagonal and silently changing correlations.
    const double s=std::sqrt(scale);
    for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j)
        c[i*n+j]*=(i==n-1?s:1.)*(j==n-1?s:1.);
}
}
