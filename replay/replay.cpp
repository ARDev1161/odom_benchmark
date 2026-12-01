// Direct core replay of actual normalized MCAP wheel/gyro streams.
// No truth input. No implicit lateral no-slip constraint.
#include "odom/backends/mherb.hpp"
#include "odom/processors/encoder.hpp"
#include "odom/fusion.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/resource.h>
using namespace odom;
struct Frames final : ITransformProvider {
    std::optional<Transform> lookup(const FrameId& p,const FrameId& c,Stamp)const override{
        if(p!="base")return {};
        Transform t;
        if(c=="base")return t;
        // Pinned Waffle Pi: IMU sensor/link pose, not its fixed joint pose.
        if(c=="imu")return t;
        return {};
    }
};
void check(bool b,const char* why){if(!b)throw std::runtime_error(why);}
int main(int argc,char** argv){
    try{
        check(argc==5||argc==6,"usage: replay input.csv mask backend output.jsonl [nonholonomic]");
        const bool constraint=argc==6&&std::string(argv[5])=="nonholonomic";
        check(argc==5||constraint,"unknown profile");
        std::string mask=argv[2],backend_id=argv[3];
        check(mask=="all"||mask=="wheel"||mask=="imu"||mask=="none","invalid mask");
        const bool wheel=mask=="all"||mask=="wheel",gyro=mask=="all"||mask=="imu";
        BackendRegistry registry;
        check(register_mherb_ekf(registry)==Status::ok,"register EKF");
        check(register_mherb_ukf(registry)==Status::ok,"register UKF");
        auto backend=registry.create(backend_id);check(bool(backend),"backend missing");
        Fusion fusion("base",std::move(backend),std::make_shared<Frames>());
        if(wheel){SourceConfig c{"wheel","wheel_twist","base","odom"};c.freshness_timeout_ns=100000000;
            check(fusion.add_source(c)==Status::ok,"wheel configure");}
        if(gyro){SourceConfig c{"imu","gyro_z","imu","odom"};c.freshness_timeout_ns=100000000;
            check(fusion.add_source(c)==Status::ok,"gyro configure");}
        if(constraint){SourceConfig c{"constraint","nonholonomic_lateral","base","odom"};c.freshness_timeout_ns=100000000;
            check(fusion.add_source(c)==Status::ok,"constraint configure");}
        EncoderOptions enc;enc.radius_m={.033,.033};enc.track_m=.287;enc.max_wheel_rad_s=30.;
        auto processor=make_encoder_processor(enc);
        std::ifstream in(argv[1]);std::ofstream out(argv[4]);check(bool(in)&&bool(out),"open");
        out<<std::setprecision(17)<<std::boolalpha;
        std::string line;std::getline(in,line);check(line=="stamp_ns,kind,v0,v1","CSV header");
        std::map<std::string,std::uint64_t> seq,attempted,accepted,rejected;
        Stamp last=0;size_t ticks=0,valid=0,vx=0,wz=0,vy=0,supported_vy=0;bool observed=false;
        auto start=std::chrono::steady_clock::now();
        while(std::getline(in,line)){
            std::istringstream ss(line);std::string ts,kind,a,b;
            check(bool(std::getline(ss,ts,','))&&bool(std::getline(ss,kind,','))&&bool(std::getline(ss,a,','))&&bool(std::getline(ss,b,',')),"bad row");
            Stamp t=std::stoll(ts);double v0=std::stod(a),v1=std::stod(b);
            check(t>=last&&t>0&&std::isfinite(v0)&&std::isfinite(v1),"bad order/value");last=t;
            if(kind=="clock"){
                if(constraint&&observed){++attempted["constraint"];
                    const auto st=fusion.submit({*fusion.source("constraint"),t,{},++seq["constraint"],{0.},{.0025}});
                    if(st==Status::ok)++accepted["constraint"];else ++rejected["constraint"];
                }
                if(observed)fusion.advance(t);
                auto e=fusion.snapshot();
                bool fresh=e.local_valid&&e.stamp==t;
                ++ticks;valid+=fresh;
                bool x=false,y=false,z=false,sy=false;unsigned rank=0,srank=0;
                if(e.planar_observability){auto o=*e.planar_observability;
                    x=o.physical_axes[3];y=o.physical_axes[4];z=o.physical_axes[5];rank=o.physical_rank;srank=o.supported_rank;sy=o.supported_axes[4];}
                vx+=x;vy+=y;wz+=z;supported_vy+=sy;
                // Invalid output contains diagnostic metadata, not a fake pose.
                out<<"{\"stamp_ns\":"<<t<<",\"estimate_stamp_ns\":"<<e.stamp
                   <<",\"valid\":"<<fresh<<",\"vx_observed\":"<<x<<",\"vy_observed\":"<<y
                   <<",\"wz_observed\":"<<z<<",\"physical_rank\":"<<rank
                   <<",\"vy_supported\":"<<sy<<",\"supported_rank\":"<<srank
                   <<",\"prediction_held\":"<<e.prediction_held<<",\"trajectory_gap\":"<<e.trajectory_gap;
                if(fresh){auto p=e.odom_from_base.translation;auto q=e.odom_from_base.rotation_xyzw;
                    out<<",\"xyz\":["<<p[0]<<","<<p[1]<<","<<p[2]<<"],\"quat_xyzw\":["
                       <<q[0]<<","<<q[1]<<","<<q[2]<<","<<q[3]<<"]";}
                out<<"}\n";
                continue;
            }
            check(kind=="wheel"||kind=="imu","unknown event");
            if((kind=="wheel"&&!wheel)||(kind=="imu"&&!gyro))continue;
            ++attempted[kind];auto h=*fusion.source(kind);Status status=Status::invalid_measurement;
            if(kind=="wheel"){
                NumericSample s{h,t,{},++seq[kind],wheel_rate_schema,{v0,v1},{.01,0.,0.,.01}};
                auto p=processor->process(s);
                if(p&&p->observation)status=fusion.submit(*p->observation);
            }else status=fusion.submit({h,t,{},++seq[kind],{v0},{4e-8}});
            if(status==Status::ok){++accepted[kind];observed=true;}else ++rejected[kind];
        }
        auto elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        rusage usage{};getrusage(RUSAGE_SELF,&usage);
        check(ticks>5,"no clock ticks");check(!wheel||accepted["wheel"]>0,"no accepted wheel");
        check(!gyro||accepted["imu"]>0,"no accepted gyro");
        check(vy==0,"false physical lateral observability");
        if(!constraint||!wheel)check(valid==0,"false complete motion validity");
        if(constraint&&wheel){check(valid>ticks/2&&supported_vy>ticks/2,"expected nominal modeled validity");check(accepted["constraint"]>0,"no constraint accepted");}
        std::cout<<"{\"mask\":\""<<mask<<"\",\"backend\":\""<<backend_id<<"\",\"ticks\":"<<ticks
                 <<",\"valid_ticks\":"<<valid<<",\"vx_observed_ticks\":"<<vx<<",\"vy_observed_ticks\":"<<vy
                 <<",\"wz_observed_ticks\":"<<wz<<",\"wheel_attempted\":"<<attempted["wheel"]
                 <<",\"wheel_accepted\":"<<accepted["wheel"]<<",\"wheel_rejected\":"<<rejected["wheel"]
                 <<",\"imu_attempted\":"<<attempted["imu"]<<",\"imu_accepted\":"<<accepted["imu"]
                 <<",\"imu_rejected\":"<<rejected["imu"]<<",\"replay_wall_ms_including_io\":"<<elapsed
                 <<",\"profile\":\""<<(constraint?"nonholonomic":"strict")<<"\",\"vy_supported_ticks\":"<<supported_vy
                 <<",\"constraint_accepted\":"<<accepted["constraint"]<<",\"constraint_rejected\":"<<rejected["constraint"]
                 <<",\"peak_rss_kib\":"<<usage.ru_maxrss<<"}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
