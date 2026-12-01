// Diagnostic-only comparison; no reference truth, command or simulator orientation.
#include "odom/differential_consistency.hpp"
#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace odom;
namespace {
void check(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}
std::vector<std::string> fields(const std::string& line){
    std::vector<std::string> out;std::istringstream in(line);std::string s;
    while(std::getline(in,s,','))out.push_back(s);
    return out;
}
struct Sample {
    Stamp stamp{};bool valid{};int epoch{};
    AxleImuSample a{},b{};
};
AxleImuSample interp(const AxleImuSample& a,const AxleImuSample& b,Stamp t){
    if(a.stamp==b.stamp)return a;
    double u=double(t-a.stamp)/double(b.stamp-a.stamp);
    return {t,a.ax+u*(b.ax-a.ax),a.ay+u*(b.ay-a.ay),a.wz+u*(b.wz-a.wz)};
}
void print_result(std::ostream& out,const DifferentialConsistency& r){
    out<<"{\"longitudinal\":"<<r.longitudinal_residual_m_s<<",\"lateral\":"<<r.lateral_residual_m_s
       <<",\"yaw\":"<<r.yaw_residual_rad<<",\"longitudinal_disagreement\":"<<r.longitudinal_disagreement
       <<",\"lateral_disagreement\":"<<r.lateral_disagreement<<",\"angular_disagreement\":"<<r.angular_disagreement
       <<",\"max_wheel_accel\":"<<r.max_wheel_accel_m_s2<<",\"max_wheel_turn\":"<<r.max_wheel_turn_rad_s
       <<",\"max_wheel_angular_accel\":"<<r.max_wheel_angular_accel_rad_s2
       <<",\"longitudinal_risk\":"<<r.longitudinal_risk_scale<<",\"angular_risk\":"<<r.angular_risk_scale
       <<",\"lateral_risk\":"<<r.lateral_risk_scale<<"}";
}
}
int main(int argc,char** argv){
 try{
    check(argc==4,"usage: slip_monitor raw.csv imu.csv output.jsonl");
    std::ifstream raw(argv[1]),in(argv[2]);std::ofstream out(argv[3]);check(raw&&in&&out,"open");
    out<<std::boolalpha<<std::setprecision(17);
    std::string line;std::getline(raw,line);check(line=="stamp_ns,kind,v0,v1","raw header");
    std::vector<WheelKinematicSample> wheel;
    while(std::getline(raw,line)){
        auto v=fields(line);check(v.size()==4,"raw fields");
        if(v[1]!="wheel")continue;
        Stamp t=std::stoll(v[0]);double a=std::stod(v[2])*.033,b=std::stod(v[3])*.033;
        check(t>0&&(wheel.empty()||t>wheel.back().stamp)&&std::isfinite(a)&&std::isfinite(b),"wheel samples");
        wheel.push_back({t,.5*(a+b),(b-a)/.287});
    }
    std::getline(in,line);check(line=="stamp_ns,valid,epoch,fx,fy,fz,wx,wy,wz,alphax,alphay,alphaz,qw,qx,qy,qz,coast_w,coast_x,coast_y,coast_z","IMU header");
    std::vector<Sample> imu;
    while(std::getline(in,line)){
        auto v=fields(line);check(v.size()==20,"IMU fields");Sample s;
        s.stamp=std::stoll(v[0]);s.valid=v[1]=="1";s.epoch=std::stoi(v[2]);
        check(s.stamp>0&&(imu.empty()||s.stamp>imu.back().stamp),"IMU order");
        if(s.valid){
            auto val=[&](int i){return std::stod(v[i]);};
            Eigen::Vector3d f(val(3),val(4),val(5)),w(val(6),val(7),val(8)),alpha(val(9),val(10),val(11)),r(-.032,0.,.068);
            Eigen::Quaterniond q(val(12),val(13),val(14),val(15)),coast(val(16),val(17),val(18),val(19));
            auto a=axle_linear_acceleration(f,w,alpha,r,q),b=axle_linear_acceleration(f,w,alpha,r,coast);
            // A planar yaw approximation is explicitly bounded by tilt.
            s.valid=a&&b&&(q*Eigen::Vector3d::UnitZ()).z()>.9848&&(coast*Eigen::Vector3d::UnitZ()).z()>.9848;
            if(s.valid){s.a={s.stamp,a->x(),a->y(),w.z()};s.b={s.stamp,b->x(),b->y(),w.z()};}
        }
        imu.push_back(s);
    }
    check(wheel.size()>20&&imu.size()>20,"insufficient observations");
    const auto lower=[&](Stamp t){return std::lower_bound(imu.begin(),imu.end(),t,[](const Sample& a,Stamp t){return a.stamp<t;});};
    std::size_t windows=0,valid=0;Stamp prev_used=0;
    for(std::size_t i=0;i+1<wheel.size();){
        std::size_t j=i+1;
        while(j<wheel.size()&&wheel[j].stamp-wheel[i].stamp<200000000)++j;
        if(j==wheel.size())break;
        const auto lo=wheel[i].stamp,hi=wheel[j].stamp;auto a=lower(lo),b=lower(hi);
        ++windows;std::vector<WheelKinematicSample> w(wheel.begin()+i,wheel.begin()+j+1);
        i=j+1; // no shared wheel endpoints
        auto begin=a;
        if(a!=imu.end()&&a->stamp>lo&&a!=imu.begin())--begin;
        bool ok=a!=imu.end()&&b!=imu.end()&&begin->stamp<=lo&&begin->stamp>prev_used;
        if(ok){
            const auto epoch=begin->epoch;
            for(auto p=begin;p<=b;++p){
                if(!p->valid||p->epoch!=epoch||(p!=begin&&p->stamp-(p-1)->stamp>20000000)){ok=false;break;}
            }
        }
        double ds=0.,dyaw=0.;
        for(std::size_t k=1;k<w.size();++k){double dt=(w[k].stamp-w[k-1].stamp)*1e-9;ds+=.5*dt*(w[k].vx+w[k-1].vx);dyaw+=.5*dt*(w[k].wz+w[k-1].wz);}
        std::optional<DifferentialConsistency> x,y;
        if(ok){
            std::vector<AxleImuSample> ah,co;
            const auto add=[&](const Sample& l,const Sample& r,Stamp t){ah.push_back(interp(l.a,r.a,t));co.push_back(interp(l.b,r.b,t));};
            add(*begin,*a,lo);
            for(auto p=a;p<b;++p)if(p->stamp>lo){ah.push_back(p->a);co.push_back(p->b);}
            const auto left=b->stamp==hi?b:b-1;
            add(*left,*b,hi);
            x=differential_consistency(w,ah);y=differential_consistency(w,co);
            prev_used=b->stamp; // no shared raw bracket samples
        }
        const bool available=x&&y;valid+=available;
        out<<"{\"start_ns\":"<<lo<<",\"stamp_ns\":"<<hi<<",\"valid\":"<<available
           <<",\"wheel_ds_m\":"<<ds<<",\"wheel_dyaw_rad\":"<<dyaw;
        if(available){
            out<<",\"available_ns\":"<<b->stamp<<",\"ahrs\":";print_result(out,*x);
            out<<",\"gyro_coast\":";print_result(out,*y);
        }
        out<<"}\n";
    }
    check(windows>=10&&valid>=5,"insufficient synchronized valid windows");
    std::cout<<"SLIP_MONITOR {\"windows\":"<<windows<<",\"valid\":"<<valid<<"}\n";
    return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
