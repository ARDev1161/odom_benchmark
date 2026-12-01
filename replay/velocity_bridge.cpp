// Prediction experiment only: no truth, wheel, command or fusion correction input.
#include "odom/inertial_velocity_bridge.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace odom;
namespace {
void check(bool v,const char* s){if(!v)throw std::runtime_error(s);}
std::vector<std::string> fields(const std::string& line){
    std::vector<std::string> v;std::istringstream in(line);std::string s;
    while(std::getline(in,s,','))v.push_back(s);
    return v;
}
Eigen::Vector2d anchor_velocity(const VelocityBridgePrediction& p){
    const double c=std::cos(p.relative_yaw_rad),s=std::sin(p.relative_yaw_rad);
    return {c*p.body_velocity.x()-s*p.body_velocity.y(),s*p.body_velocity.x()+c*p.body_velocity.y()};
}
// Diagnostic displacement uses the actual integration grid, never truth.
bool step(InertialVelocityBridge& bridge,Eigen::Vector2d& position,const AxleImuSample& sample){
    auto a=bridge.prediction();
    if(!a||!a->usable||!bridge.advance(sample))return false;
    auto b=bridge.prediction();
    if(!b||!b->usable)return false;
    position+=.5*((b->stamp-a->stamp)*1e-9)*(anchor_velocity(*a)+anchor_velocity(*b));
    return position.allFinite();
}
struct Raw {Stamp stamp{};int epoch{};std::optional<AxleImuSample> sample;};
AxleImuSample interp(const AxleImuSample& a,const AxleImuSample& b,Stamp t){
    if(a.stamp==b.stamp)return a;
    double u=double(t-a.stamp)/double(b.stamp-a.stamp);
    return {t,a.ax+u*(b.ax-a.ax),a.ay+u*(b.ay-a.ay),a.wz+u*(b.wz-a.wz)};
}
}
int main(int argc,char** argv){
 try{
    check(argc==5,"usage: velocity_bridge imu.csv anchors.csv ahrs|gyro_coast output.jsonl");
    std::string mode=argv[3];check(mode=="ahrs"||mode=="gyro_coast","attitude");
    std::ifstream imu(argv[1]),anchors(argv[2]);std::ofstream out(argv[4]);check(imu&&anchors&&out,"open");
    out<<std::setprecision(17)<<std::boolalpha;
    std::string line;std::getline(imu,line);
    check(line=="stamp_ns,valid,epoch,fx,fy,fz,wx,wy,wz,alphax,alphay,alphaz,qw,qx,qy,qz,coast_w,coast_x,coast_y,coast_z","imu header");
    std::vector<Raw> samples;
    while(std::getline(imu,line)){
        auto v=fields(line);check(v.size()==20,"imu fields");
        Raw r{std::stoll(v[0]),std::stoi(v[2]),{}};
        check(r.stamp>0&&(samples.empty()||r.stamp>samples.back().stamp),"imu order");
        if(v[1]=="1"){
            auto val=[&](int i){return std::stod(v[i]);};
            Eigen::Vector3d f(val(3),val(4),val(5)),w(val(6),val(7),val(8)),alpha(val(9),val(10),val(11));
            const int i=mode=="ahrs"?12:16;
            Eigen::Quaterniond q(val(i),val(i+1),val(i+2),val(i+3));
            const auto a=axle_linear_acceleration(f,w,alpha,{- .032,0.,.068},q);
            if(a&&(q*Eigen::Vector3d::UnitZ()).z()>.9848)
                r.sample=AxleImuSample{r.stamp,a->x(),a->y(),w.z()};
        }
        samples.push_back(r);
    }
    std::getline(anchors,line);check(line=="kind,stamp_ns,vx,vy,error_m_s","anchor header");
    const auto lower=[&](Stamp t){return std::lower_bound(samples.begin(),samples.end(),t,[](const Raw& r,Stamp t){return r.stamp<t;});};
    const std::array<Stamp,5> horizons{100000000,250000000,500000000,1000000000,2000000000};
    std::size_t count=0,valid=0;
    while(std::getline(anchors,line)){
        auto v=fields(line);check(v.size()==5&&(v[0]=="rolling"||v[0]=="dropout"),"anchor fields");
        VelocityBridgeAnchor a{std::stoll(v[1]),{std::stod(v[2]),std::stod(v[3])},std::stod(v[4])};
        check(a.stamp>0&&a.body_velocity.allFinite(),"anchor value");
        auto right=lower(a.stamp),left=right;
        if(right!=samples.end()&&right->stamp>a.stamp&&right!=samples.begin())--left;
        InertialVelocityBridge bridge;bool ok=false;int epoch=0;
        if(right!=samples.end()&&left->stamp<=a.stamp&&right->stamp-left->stamp<=20000000&&
           left->sample&&right->sample&&left->epoch==right->epoch){
            epoch=left->epoch;ok=bridge.reset(a,interp(*left->sample,*right->sample,a.stamp));
        }
        auto next=right;
        if(next!=samples.end()&&next->stamp==a.stamp)++next;
        Stamp previous=a.stamp;
        Eigen::Vector2d position=Eigen::Vector2d::Zero();
        for(auto h:horizons){
            const Stamp target=a.stamp+h;
            // Propagate through every intervening sample. Interpolate target
            // only with an observed right bracket and preserve its availability.
            while(ok&&next!=samples.end()&&next->stamp<=target){
                if(!next->sample||next->epoch!=epoch){ok=false;break;}
                ok=step(bridge,position,*next->sample);previous=next->stamp;++next;
            }
            // A copy is used for interpolated reporting; never feed an artificial
            // endpoint back into the ongoing actual-sample integration.
            auto report=bridge;auto report_position=position;Stamp available=previous;
            bool ready=ok;
            if(ready&&previous<target){
                if(next==samples.end()||next==samples.begin()||!next->sample||!(next-1)->sample||
                   next->epoch!=epoch||(next-1)->epoch!=epoch||next->stamp-(next-1)->stamp>20000000||
                   (next-1)->stamp!=previous)ready=false;
                else {ready=step(report,report_position,interp(*(next-1)->sample,*next->sample,target));available=next->stamp;}
            }
            auto pred=report.prediction();ready=ready&&pred&&pred->usable&&pred->stamp==target;
            ++count;valid+=ready;
            out<<"{\"kind\":\""<<v[0]<<"\",\"anchor_ns\":"<<a.stamp<<",\"stamp_ns\":"<<target
               <<",\"horizon_ns\":"<<h<<",\"valid\":"<<ready<<",\"anchor_vx\":"<<a.body_velocity.x()<<",\"anchor_vy\":"<<a.body_velocity.y();
            if(ready)out<<",\"available_ns\":"<<available<<",\"vx\":"<<pred->body_velocity.x()<<",\"vy\":"<<pred->body_velocity.y()
                <<",\"error_budget_m_s\":"<<pred->velocity_error_m_s
                <<",\"dx_m\":"<<report_position.x()<<",\"dy_m\":"<<report_position.y()<<",\"dyaw_rad\":"<<pred->relative_yaw_rad;
            out<<"}\n";
        }
    }
    check(count>=5,"no anchors");
    std::cout<<"VELOCITY_BRIDGE {\"attitude\":\""<<mode<<"\",\"predictions\":"<<count<<",\"valid\":"<<valid<<"}\n";
    return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
