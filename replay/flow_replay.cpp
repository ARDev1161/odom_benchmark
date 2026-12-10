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
        if(c=="flow"){t.translation={.17,0.,.09};return t;}
        return {};
    }
};
void check(bool b,const char* why){if(!b)throw std::runtime_error(why);}
int main(int argc,char** argv){
    try{
        check(argc==5||argc==6,"usage: replay input.csv mask backend output.jsonl [recovered variance scale]");
        double recovered_scale=1.;
        if(argc==6){
            std::size_t consumed=0;
            recovered_scale=std::stod(argv[5],&consumed);
            check(consumed==std::string(argv[5]).size()&&std::isfinite(recovered_scale)&&
                  recovered_scale>=1.&&recovered_scale<=100.,"invalid recovered variance scale");
        }
        std::size_t recovered_attempted=0,recovered_accepted=0;
        std::string mask=argv[2],backend_id=argv[3];
        check(mask=="all"||mask=="wheel"||mask=="imu"||mask=="flow"||mask=="wheel_imu"||mask=="wheel_flow"||mask=="imu_flow"||mask=="none","invalid mask");
        const bool wheel=mask=="all"||mask=="wheel"||mask=="wheel_imu"||mask=="wheel_flow";
        const bool gyro=mask=="all"||mask=="imu"||mask=="wheel_imu"||mask=="imu_flow";
        const bool flow=mask=="all"||mask=="flow"||mask=="wheel_flow"||mask=="imu_flow";
        BackendRegistry registry;
        check(register_mherb_ekf(registry)==Status::ok,"register EKF");
        check(register_mherb_ukf(registry)==Status::ok,"register UKF");
        auto backend=registry.create(backend_id);check(bool(backend),"backend missing");
        Fusion fusion("base",std::move(backend),std::make_shared<Frames>());
        if(wheel){SourceConfig c{"wheel","wheel_twist","base","odom"};c.freshness_timeout_ns=100000000;
            check(fusion.add_source(c)==Status::ok,"wheel configure");}
        if(gyro){SourceConfig c{"imu","gyro_z","imu","odom"};c.freshness_timeout_ns=100000000;
            check(fusion.add_source(c)==Status::ok,"gyro configure");}
        if(flow){SourceConfig c{"flow","floor_flow_xy","flow","odom"};c.freshness_timeout_ns=250000000;
            check(fusion.add_source(c)==Status::ok,"flow configure");}
        EncoderOptions enc;enc.radius_m={.033,.033};enc.track_m=.287;enc.max_wheel_rad_s=30.;
        auto processor=make_encoder_processor(enc);
        std::ifstream in(argv[1]);std::ofstream out(argv[4]);check(bool(in)&&bool(out),"open");
        out<<std::setprecision(17)<<std::boolalpha;
        std::string line;std::getline(in,line);check(line=="stamp_ns,kind,v0,v1","CSV header");
        std::map<std::string,std::uint64_t> seq,attempted,accepted,rejected;
        Stamp last=0;size_t ticks=0,valid=0,vx=0,wz=0,vy=0;bool observed=false;
        auto start=std::chrono::steady_clock::now();
        while(std::getline(in,line)){
            std::istringstream ss(line);std::string ts,kind,a,b;
            check(bool(std::getline(ss,ts,','))&&bool(std::getline(ss,kind,','))&&bool(std::getline(ss,a,','))&&bool(std::getline(ss,b,',')),"bad row");
            Stamp t=std::stoll(ts);double v0=std::stod(a),v1=std::stod(b);
            check(t>=last&&t>0&&std::isfinite(v0)&&std::isfinite(v1),"bad order/value");last=t;
            if(kind=="clock"){
                if(observed)fusion.advance(t);
                auto e=fusion.snapshot();
                bool fresh=e.local_valid&&e.stamp==t;
                ++ticks;valid+=fresh;
                bool x=false,y=false,z=false;unsigned rank=0;
                if(e.planar_observability){auto o=*e.planar_observability;
                    x=o.physical_axes[3];y=o.physical_axes[4];z=o.physical_axes[5];rank=o.physical_rank;}
                vx+=x;vy+=y;wz+=z;
                // Invalid output contains diagnostic metadata, not a fake pose.
                out<<"{\"stamp_ns\":"<<t<<",\"estimate_stamp_ns\":"<<e.stamp
                   <<",\"valid\":"<<fresh<<",\"vx_observed\":"<<x<<",\"vy_observed\":"<<y
                   <<",\"wz_observed\":"<<z<<",\"physical_rank\":"<<rank
                   <<",\"prediction_held\":"<<e.prediction_held<<",\"trajectory_gap\":"<<e.trajectory_gap;
                if(fresh){auto p=e.odom_from_base.translation;auto q=e.odom_from_base.rotation_xyzw;
                    out<<",\"xyz\":["<<p[0]<<","<<p[1]<<","<<p[2]<<"],\"quat_xyzw\":["
                       <<q[0]<<","<<q[1]<<","<<q[2]<<","<<q[3]<<"]";}
                out<<"}\n";
                continue;
            }
            const bool recovered=kind=="flow_recovered";
            if(recovered){check(argc==6,"recovered events require an explicit variance scale");kind="flow";}
            check(kind=="wheel"||kind=="imu"||kind=="flow","unknown event");
            if((kind=="wheel"&&!wheel)||(kind=="imu"&&!gyro)||(kind=="flow"&&!flow))continue;
            recovered_attempted+=recovered;
            ++attempted[kind];auto h=*fusion.source(kind);Status status=Status::invalid_measurement;
            if(kind=="wheel"){
                NumericSample s{h,t,{},++seq[kind],wheel_rate_schema,{v0,v1},{.01,0.,0.,.01}};
                auto p=processor->process(s);
                if(p&&p->observation)status=fusion.submit(*p->observation);
            }else if(kind=="imu")status=fusion.submit({h,t,{},++seq[kind],{v0},{4e-8}});
            else {
                const double variance=.0025*(recovered?recovered_scale:1.);
                status=fusion.submit({h,t,{},++seq[kind],{v0,v1},{variance,0.,0.,variance}});
                if(recovered&&status==Status::ok)++recovered_accepted;
            }
            if(status==Status::ok){++accepted[kind];observed=true;}else ++rejected[kind];
        }
        auto elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        rusage usage{};getrusage(RUSAGE_SELF,&usage);
        check(ticks>5,"no clock ticks");check(!wheel||accepted["wheel"]>0,"no accepted wheel");
        check(!gyro||accepted["imu"]>0,"no accepted gyro");
        check(!flow||accepted["flow"]>0,"no accepted flow");
        if(!flow)check(valid==0&&vy==0,"false complete motion validity or lateral observability");
        if(!wheel&&!gyro)check(valid==0,"false full rank without angular evidence");
        std::cout<<"{\"mask\":\""<<mask<<"\",\"backend\":\""<<backend_id<<"\",\"ticks\":"<<ticks
                 <<",\"valid_ticks\":"<<valid<<",\"vx_observed_ticks\":"<<vx<<",\"vy_observed_ticks\":"<<vy
                 <<",\"wz_observed_ticks\":"<<wz<<",\"wheel_attempted\":"<<attempted["wheel"]
                 <<",\"wheel_accepted\":"<<accepted["wheel"]<<",\"wheel_rejected\":"<<rejected["wheel"]
                 <<",\"imu_attempted\":"<<attempted["imu"]<<",\"imu_accepted\":"<<accepted["imu"]
                 <<",\"imu_rejected\":"<<rejected["imu"]<<",\"flow_attempted\":"<<attempted["flow"]
                 <<",\"flow_accepted\":"<<accepted["flow"]<<",\"flow_rejected\":"<<rejected["flow"]<<",\"replay_wall_ms_including_io\":"<<elapsed
                 <<",\"peak_rss_kib\":"<<usage.ru_maxrss;
        if(argc==6)std::cout<<",\"recovered_variance_scale\":"<<recovered_scale
                          <<",\"recovered_attempted\":"<<recovered_attempted
                          <<",\"recovered_accepted\":"<<recovered_accepted;
        std::cout<<"}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
