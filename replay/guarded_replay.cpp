// Direct core replay of actual normalized MCAP wheel/gyro streams.
// No truth input. No implicit lateral no-slip constraint.
#include "odom/backends/mherb.hpp"
#include "odom/processors/encoder.hpp"
#include "odom/fusion.hpp"
#include "odom/adaptive_noise.hpp"
#include "odom/differential_fallback.hpp"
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
        check(argc==7,"usage: guarded_replay input.csv mask backend output.jsonl policy monitor.csv");
        const std::string fallback="guarded";
        struct Window {Stamp start{},end{},available{};std::optional<DifferentialConsistency> result;};
        std::ifstream monitor(argv[6]);check(bool(monitor),"open monitor");
        std::vector<Window> windows;std::string monitor_line;
        std::getline(monitor,monitor_line);
        check(monitor_line=="start_ns,end_ns,available_ns,valid,longitudinal,lateral,yaw,long_disagree,lat_disagree,yaw_disagree,lateral_risk","monitor header");
        while(std::getline(monitor,monitor_line)){
            std::vector<std::string> v;std::istringstream stream(monitor_line);std::string field;
            while(std::getline(stream,field,','))v.push_back(field);
            check(v.size()==11,"monitor fields");Window w{std::stoll(v[0]),std::stoll(v[1]),std::stoll(v[2]),{}};
            check(w.start<w.end&&w.end<=w.available&&w.available-w.end<=20000000&&
                (windows.empty()||(w.start>windows.back().end&&w.available>windows.back().available)),"monitor order");
            check(v[3]=="0"||v[3]=="1","monitor validity");
            if(v[3]=="1"){
                DifferentialConsistency d;d.duration_s=(w.end-w.start)*1e-9;
                d.longitudinal_residual_m_s=std::stod(v[4]);d.lateral_residual_m_s=std::stod(v[5]);d.yaw_residual_rad=std::stod(v[6]);
                d.longitudinal_disagreement=v[7]=="1";d.lateral_disagreement=v[8]=="1";d.angular_disagreement=v[9]=="1";
                d.lateral_risk_scale=std::stod(v[10]);w.result=d;
            }
            windows.push_back(w);
        }
        check(windows.size()>5,"monitor windows");
        DifferentialFallbackSupervisor supervisor;
        std::size_t window_index=0;std::map<int,std::uint64_t> mode_counts;
        std::string policy=argv[5];check(policy=="fixed"||policy=="gated"||policy=="adaptive","policy");
        auto setup=[&](SourceConfig& c,double threshold){
            c.report_innovation=true;
            if(policy!="fixed")c.innovation_gate_nis=threshold;
            if(policy=="adaptive"){
                auto a=std::make_shared<AdaptiveNoisePolicy>();a->max_scale=16.;a->bad_after=2;a->good_after=3;
                a->baseline_nis=NoiseThresholds{threshold/4.,threshold,true};c.adaptive_noise=a;
            }
        };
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
        if(wheel){SourceConfig c{"wheel","wheel_twist","base","odom"};c.freshness_timeout_ns=100000000;setup(c,9.21034);
            check(fusion.add_source(c)==Status::ok,"wheel configure");}
        if(gyro){SourceConfig c{"imu","gyro_z","imu","odom"};c.freshness_timeout_ns=100000000;setup(c,6.63490);
            check(fusion.add_source(c)==Status::ok,"gyro configure");}
        if(flow){SourceConfig c{"flow","floor_flow_xy","flow","odom"};c.freshness_timeout_ns=250000000;setup(c,9.21034);
            check(fusion.add_source(c)==Status::ok,"flow configure");}
        if(fallback!="strict"){
            SourceConfig c{"constraint","nonholonomic_lateral","base","odom"};
            c.freshness_timeout_ns=100000000;
            check(fusion.add_source(c)==Status::ok,"constraint configure");
        }
        // Explicit differential-drive prior; not an independent sensor.
        std::optional<Stamp> wheel_stamp,gyro_stamp,flow_stamp,prior_stamp,prev_wheel_stamp;
        double prev_v=0.,prev_w=0.,wheel_w=0.,gyro_w=0.,risk=1.;
        size_t constraint_ticks=0,modeled_ticks=0,physical_ticks=0;
        double max_prior_variance=0.;
        EncoderOptions enc;enc.radius_m={.033,.033};enc.track_m=.287;enc.max_wheel_rad_s=30.;
        auto processor=make_encoder_processor(enc);
        std::ifstream in(argv[1]);std::ofstream out(argv[4]);check(bool(in)&&bool(out),"open");
        out<<std::setprecision(17)<<std::boolalpha;
        std::string line;std::getline(in,line);check(line=="stamp_ns,kind,v0,v1","CSV header");
        std::map<std::string,std::uint64_t> seq,attempted,accepted,rejected,masked_accepted,baseline_rejected_effective_pass,baseline_checked;
        Stamp last=0;size_t ticks=0,valid=0,vx=0,wz=0,vy=0;bool observed=false;
        auto start=std::chrono::steady_clock::now();
        while(std::getline(in,line)){
            std::istringstream ss(line);std::string ts,kind,a,b;
            check(bool(std::getline(ss,ts,','))&&bool(std::getline(ss,kind,','))&&bool(std::getline(ss,a,','))&&bool(std::getline(ss,b,',')),"bad row");
            Stamp t=std::stoll(ts);double v0=std::stod(a),v1=std::stod(b);
            check(t>=last&&t>0&&std::isfinite(v0)&&std::isfinite(v1),"bad order/value");last=t;
            if(kind=="clock"){
                // No pseudo updates during a complete physical outage. Do not
                // refresh wheel/gyro health, or substitute a model for wheel speed.
                const bool wheel_fresh=wheel_stamp&&t-*wheel_stamp<=100000000;
                const bool gyro_fresh=gyro_stamp&&t-*gyro_stamp<=100000000;
                const bool flow_fresh=flow_stamp&&t-*flow_stamp<=250000000;
                // Do not consume a window before the last actual IMU bracket
                // (or bounded timeout for an unusable window) has arrived.
                while(window_index<windows.size()&&windows[window_index].available<=t){
                    const auto& w=windows[window_index++];
                    check(supervisor.observe(w.start,w.end,w.available,w.result),"invalid monitor vote");
                }
                auto decision=supervisor.decide(t,wheel_fresh,gyro_fresh,flow_fresh);
                ++mode_counts[static_cast<int>(decision.mode)];
                if(prior_stamp&&!decision.lateral_variance){
                    check(fusion.reset_source("constraint")==Status::ok,"retire stale fallback prior");
                    prior_stamp.reset();
                }
                if(decision.lateral_variance&&(!prior_stamp||t-*prior_stamp>=50000000)){
                    const double variance=*decision.lateral_variance;
                    max_prior_variance=std::max(max_prior_variance,variance);
                    prior_stamp=t;
                    if(fusion.submit({*fusion.source("constraint"),t,{},++seq["constraint"],{0.},{variance}})==Status::ok)++constraint_ticks;
                }
                if(observed)fusion.advance(t);
                auto e=fusion.snapshot();
                bool fresh=e.local_valid&&e.stamp==t;
                ++ticks;valid+=fresh;
                bool x=false,y=false,z=false;unsigned rank=0;
                bool model_y=false;
                if(e.planar_observability){auto o=*e.planar_observability;
                    x=o.physical_axes[3];y=o.physical_axes[4];z=o.physical_axes[5];rank=o.physical_rank;model_y=o.supported_axes[4]&&!y;}
                modeled_ticks+=fresh&&model_y;physical_ticks+=fresh&&x&&y&&z;
                if(fresh&&model_y)check(decision.lateral_variance.has_value(),"modeled validity without guarded admission");
                vx+=x;vy+=y;wz+=z;
                // Invalid output contains diagnostic metadata, not a fake pose.
                out<<"{\"stamp_ns\":"<<t<<",\"estimate_stamp_ns\":"<<e.stamp
                   <<",\"valid\":"<<fresh<<",\"vx_observed\":"<<x<<",\"vy_observed\":"<<y
                   <<",\"wz_observed\":"<<z<<",\"physical_rank\":"<<rank
                   <<",\"fallback_mode\":"<<static_cast<int>(decision.mode)<<",\"monitor_latched\":"<<decision.disagreement_latched<<",\"monitor_good_windows\":"<<decision.good_windows<<",\"modeled_vy\":"<<model_y<<",\"wheel_fresh\":"<<wheel_fresh<<",\"gyro_fresh\":"<<gyro_fresh<<",\"flow_fresh\":"<<flow_fresh<<",\"prediction_held\":"<<e.prediction_held<<",\"trajectory_gap\":"<<e.trajectory_gap;
                if(fresh){auto p=e.odom_from_base.translation;auto q=e.odom_from_base.rotation_xyzw;
                    out<<",\"xyz\":["<<p[0]<<","<<p[1]<<","<<p[2]<<"],\"quat_xyzw\":["
                       <<q[0]<<","<<q[1]<<","<<q[2]<<","<<q[3]<<"]";}
                out<<",\"sources\":{";
                bool first=true;
                for(const auto& d:fusion.diagnostics()){
                    if(!first)out<<",";first=false;
                    out<<"\""<<d.source.id<<"\":{\"accepted\":"<<d.accepted<<",\"rejected\":"<<d.rejected
                       <<",\"innovation_rejections\":"<<d.innovation_rejections
                       <<",\"adaptive_scale\":"<<d.adaptive_noise_scale<<",\"last_applied_scale\":"<<d.last_applied_noise_scale
                       <<",\"trust\":"<<d.trust<<",\"health\":"<<static_cast<int>(d.health)
                       <<",\"freshness\":"<<static_cast<int>(d.freshness)
                       <<",\"last_accepted_stamp_ns\":";
                    if(d.last_accepted_stamp)out<<*d.last_accepted_stamp;else out<<"null";
                    out<<"}";
                }
                out<<"}}\n";
                continue;
            }
            check(kind=="wheel"||kind=="imu"||kind=="flow","unknown event");
            if((kind=="wheel"&&!wheel)||(kind=="imu"&&!gyro)||(kind=="flow"&&!flow))continue;
            ++attempted[kind];auto h=*fusion.source(kind);Status status=Status::invalid_measurement;
            if(kind=="wheel"){
                NumericSample s{h,t,{},++seq[kind],wheel_rate_schema,{v0,v1},{.01,0.,0.,.01}};
                auto p=processor->process(s);
                if(p&&p->observation){
                    const auto& m=*p->observation;
                    // Raw maneuver intensity is available even if the measurement
                    // later fails admission. Never use it to refresh physical health.
                    if(prev_wheel_stamp&&t>*prev_wheel_stamp&&t-*prev_wheel_stamp<=100000000){
                        const double dt=(t-*prev_wheel_stamp)*1e-9;
                        const double a=(m.value[0]-prev_v)/dt/.5;
                        const double wdot=(m.value[1]-prev_w)/dt;
                        risk=std::min(16.,1.+a*a+wdot*wdot);
                    }else risk=16.; // no justified low-risk derivative
                    prev_wheel_stamp=t;prev_v=m.value[0];prev_w=m.value[1];
                    status=fusion.submit(m);
                    if(status==Status::ok){wheel_stamp=t;wheel_w=m.value[1];}
                }
            }else if(kind=="imu")status=fusion.submit({h,t,{},++seq[kind],{v0},{4e-8}});
            else status=fusion.submit({h,t,{},++seq[kind],{v0,v1},{.0025,0.,0.,.0025}});
            // The diagnostic sequence identifies this exact measurement, not
            // the previous accepted observation. A/B audit, not a timing benchmark.
            const double gamma=kind=="imu"?6.63490:9.21034;
            for(const auto& d:fusion.diagnostics())if(d.source.id==kind&&d.last_innovation_sequence==seq[kind]&&d.last_baseline_innovation.statistics&&d.last_innovation.statistics){
                ++baseline_checked[kind];
                if(d.last_baseline_innovation.statistics->nis>gamma&&d.last_innovation.statistics->nis<=gamma){
                    if(status==Status::ok)++masked_accepted[kind];
                    if(status==Status::outlier)++baseline_rejected_effective_pass[kind];
                }
            }
            if(status==Status::ok){
                ++accepted[kind];observed=true;
                if(kind=="imu"){gyro_stamp=t;gyro_w=v0;}
                if(kind=="flow")flow_stamp=t;
            }else ++rejected[kind];
        }
        auto elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        rusage usage{};getrusage(RUSAGE_SELF,&usage);
        check(ticks>5,"no clock ticks");check(!wheel||accepted["wheel"]>0,"no accepted wheel");
        check(!gyro||accepted["imu"]>0,"no accepted gyro");
        check(!flow||accepted["flow"]>0,"no accepted flow");
        if(!flow)check(vy==0&&(fallback!="strict"||valid==0),"false physical lateral observability or strict validity");
        if(!wheel&&!gyro)check(valid==0,"false full rank without angular evidence");
        std::cout<<"{\"policy\":\""<<policy<<"\",\"mask\":\""<<mask<<"\",\"backend\":\""<<backend_id<<"\",\"ticks\":"<<ticks
                 <<",\"valid_ticks\":"<<valid<<",\"vx_observed_ticks\":"<<vx<<",\"vy_observed_ticks\":"<<vy
                 <<",\"wz_observed_ticks\":"<<wz<<",\"wheel_attempted\":"<<attempted["wheel"]
                 <<",\"wheel_accepted\":"<<accepted["wheel"]<<",\"wheel_rejected\":"<<rejected["wheel"]
                 <<",\"imu_attempted\":"<<attempted["imu"]<<",\"imu_accepted\":"<<accepted["imu"]
                 <<",\"imu_rejected\":"<<rejected["imu"]<<",\"flow_attempted\":"<<attempted["flow"]
                 <<",\"flow_accepted\":"<<accepted["flow"]<<",\"flow_rejected\":"<<rejected["flow"]<<",\"replay_wall_ms_including_io\":"<<elapsed
                 <<",\"peak_rss_kib\":"<<usage.ru_maxrss<<"}\n";
        std::cout<<"GUARD_MODES {";
        bool first_mode=true;
        for(const auto& [k,v]:mode_counts){if(!first_mode)std::cout<<",";first_mode=false;std::cout<<"\""<<k<<"\":"<<v;}
        std::cout<<"}\n";
        std::cout<<"FALLBACK_SUMMARY {\"fallback\":\""<<fallback<<"\",\"constraint_updates\":"<<constraint_ticks
                 <<",\"modeled_valid_ticks\":"<<modeled_ticks<<",\"physical_valid_ticks\":"<<physical_ticks
                 <<",\"max_prior_variance\":"<<max_prior_variance<<"}\n";
        std::cout<<"ADMISSION_AUDIT {";
        bool first_audit=true;
        for(const std::string kind:{"wheel","imu","flow"}){
            if(!first_audit)std::cout<<",";first_audit=false;
            std::cout<<"\""<<kind<<"\":{\"checked\":"<<baseline_checked[kind]
                     <<",\"masked_accepted\":"<<masked_accepted[kind]
                     <<",\"baseline_rejected_effective_pass\":"<<baseline_rejected_effective_pass[kind]<<"}";
        }
        std::cout<<"}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
