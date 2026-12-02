#pragma once
// Replay-only experiment: attribution requires two agreeing independent
// source families and a third disagreeing family on the same interval.
// Two LiDARs are one family, not two votes. No truth or future observations.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <string>
namespace yaw_consensus {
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

enum class Culprit {none,wheel,gyro,lidar};
inline Culprit classify(double wheel,double gyro,double lidar){
    if(!std::isfinite(wheel)||!std::isfinite(gyro)||!std::isfinite(lidar))return Culprit::none;
    // Fixed exploratory angular velocity bands, not fitted to test truth.
    constexpr double agree=.08, disagree=.15;
    const double wg=std::abs(wheel-gyro),wl=std::abs(wheel-lidar),gl=std::abs(gyro-lidar);
    if(wg<=agree&&wl>=disagree&&gl>=disagree)return Culprit::lidar;
    if(wl<=agree&&wg>=disagree&&gl>=disagree)return Culprit::gyro;
    if(gl<=agree&&wg>=disagree&&wl>=disagree)return Culprit::wheel;
    return Culprit::none;
}
class Policy {
    History wheel_,gyro_;
    struct Verdict {Time stamp;Culprit culprit;};
    std::map<std::string,Verdict> votes_;
    std::set<std::string> lidars_;
    struct CameraVerdict { Time stamp; Culprit culprit; bool all_agree; };
    std::optional<CameraVerdict> camera_;
public:
    explicit Policy(std::set<std::string> lidars):lidars_(std::move(lidars)){}
    void wheel(Time t,double w){wheel_.push(t,w);}
    void gyro(Time t,double w){gyro_.push(t,w);}
    void lidar(const std::string& id,Time a,Time b,double w){
        if(!lidars_.count(id))return;
        const auto wheel=wheel_.mean(a,b,100000000),gyro=gyro_.mean(a,b,30000000);
        votes_[id]={b,wheel&&gyro?classify(*wheel,*gyro,w):Culprit::none};
    }
    void camera(Time a,Time b,double w){
        const auto wheel=wheel_.mean(a,b,100000000),gyro=gyro_.mean(a,b,30000000);
        if(!wheel||!gyro||!std::isfinite(w)){camera_.reset();return;}
        const bool agree=std::max({std::abs(*wheel-*gyro),std::abs(*wheel-w),std::abs(*gyro-w)})<=.08;
        camera_=CameraVerdict{b,classify(*wheel,*gyro,w),agree};
    }
    std::optional<Culprit> lidar_verdict(Time now)const {
        if(lidars_.empty())return {};
        std::optional<Culprit> c;
        for(const auto& id:lidars_){
            const auto it=votes_.find(id);
            if(it==votes_.end()||now<it->second.stamp||now-it->second.stamp>300000000)return {};
            if(c&&*c!=it->second.culprit)return {};
            c=it->second.culprit;
        }
        return c;
    }
    Culprit culprit(Time now)const {
        auto l=lidar_verdict(now);
        if(!camera_||now<camera_->stamp||now-camera_->stamp>250000000)return l.value_or(Culprit::none);
        const auto c=camera_->culprit;
        // Camera is a third physical family when LiDAR evidence is absent.
        // If both external families have current evidence, require agreement
        // on wheel/gyro blame. Camera disagreement alone never downweights
        // its correlated translational flow or masquerades as a LiDAR vote.
        if(c==Culprit::wheel||c==Culprit::gyro)
            return !l||*l==c?c:Culprit::none;
        if(camera_->all_agree&&l&&*l==Culprit::lidar)return Culprit::lidar;
        return Culprit::none;
    }
    double scale(Time now,Culprit family)const {
        // Modify angular covariance only. No suppression of the independent
        // translational components. Expire/clear on loss of consensus.
        return family!=Culprit::none&&culprit(now)==family?10000.:1.;
    }
};
}
