// Offline real libodom EKF/UKF pilot. No truth, commands or controller odometry.
// Covariances are predeclared exploratory tuning, not calibrated estimates.
// LiDAR intervals were mapped to average twist; endpoint use is approximate.
#include "odom/backends/mherb.hpp"
#include "odom/fusion.hpp"
#include "linear_trust.hpp"
#include <cmath>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <sys/resource.h>
using namespace odom;
struct Frames final : ITransformProvider {
    std::optional<Transform> flow_mount;
    std::optional<Transform> lookup(const FrameId& p,const FrameId& c,Stamp) const override {
        if(p=="base"&&c=="base") return Transform{};
        if(p=="base"&&c=="flow") return flow_mount;
        return {};
    }
};
void require(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
std::vector<std::string> split(const std::string& line){
    std::vector<std::string> v;std::size_t a=0;
    for(;;){auto b=line.find(',',a);v.push_back(line.substr(a,b==std::string::npos?b:b-a));if(b==std::string::npos)return v;a=b+1;}
}
double scalar(const std::string& s){std::size_t n=0;double x=std::stod(s,&n);require(n==s.size()&&std::isfinite(x),"invalid scalar");return x;}
struct Event{Stamp t,start;std::string id,model;std::vector<double> v;};
Event parse(const std::string& line){
    auto f=split(line);require(f.size()==7,"event schema");
    Event e{std::stoll(f[0]),std::stoll(f[3]),f[1],f[2],{}};
    require(e.t>0,"invalid acquisition stamp");
    if(e.id=="clock"){require(e.model=="clock"&&e.start==0,"clock schema");return e;}
    if(e.id=="wheel"&&e.model=="wheel_twist"){
        require(f[5].empty()&&e.start==0,"differential lateral payload");e.v={scalar(f[4]),scalar(f[6])};
    }else if(e.id=="wheel"&&e.model=="wheel_planar_twist"){
        require(e.start==0,"wheel interval");e.v={scalar(f[4]),scalar(f[5]),scalar(f[6])};
    }else if(e.id=="imu"&&e.model=="gyro_z"){
        require(f[4].empty()&&f[5].empty()&&e.start==0,"gyro payload");e.v={scalar(f[6])};
    }else if((e.id=="lidar2d_0_laser"||e.id=="lidar2d_1_laser"||e.id=="lidar_base_scan")&&e.model=="lidar_twist_se2"){
        require(e.start>0&&e.t-e.start>=50000000&&e.t-e.start<=200000000,"LiDAR interval");
        e.v={scalar(f[4]),scalar(f[5]),scalar(f[6])};
    }else if(e.id=="flow"&&e.model=="camera_twist_se2"){
        require(e.start>0&&e.t-e.start>=25000000&&e.t-e.start<=150000000,"joint camera interval");
        e.v={scalar(f[4]),scalar(f[5]),scalar(f[6])};
    }else if(e.id=="flow"&&e.model=="floor_flow_xy"){
        require(e.start>0&&e.t-e.start>=25000000&&e.t-e.start<=150000000&&f[6].empty(),"flow interval/payload");
        e.v={scalar(f[4]),scalar(f[5])};
    }else throw std::runtime_error("unknown source/model");
    return e;
}
std::vector<double> noise(const Event& e){
    // A deliberately fixed pilot profile; do not fit any route truth.
    if(e.model=="gyro_z")return {0.0001};
    if(e.model=="floor_flow_xy")return {.0025,0.,0.,.0025};
    if(e.model=="wheel_twist")return {.0025,0.,0.,.01};
    if(e.model=="wheel_planar_twist")return {.0025,0.,0.,0.,.0025,0.,0.,0.,.01};
    return {.01,0.,0.,0.,.01,0.,0.,0.,.01};
}
int main(int argc,char** argv){
    try{
        require(argc==7||argc==10||argc==19||argc==20,"usage: clearpath_replay events.csv mask backend ungated|lidar_nis output.jsonl summary.json [flow_x flow_y flow_z [nine row-major camera covariance entries]]");
        std::string mask=argv[2],backend_id=argv[3],profile=argv[4];
        const bool inertial=profile=="linear_inertial";
        const bool linear=profile=="linear_wheel"||profile=="linear_symmetric"||inertial;
        require((argc==20)==inertial,"explicit inertial evidence file required");
        require(profile=="ungated"||profile=="lidar_nis"||linear,"profile");
        std::set<std::string> enabled;
        if(mask!="none")for(auto& s:split(mask))require(!s.empty()&&enabled.insert(s).second,"duplicate mask source");
        std::ifstream in(argv[1]);std::ofstream out(argv[5]),summary(argv[6]);
        require(bool(in)&&bool(out)&&bool(summary),"open files");
        std::string line;std::getline(in,line);require(line=="stamp_ns,source,model,start_ns,vx,vy,wz","header");
        std::vector<Event> events;std::map<std::string,std::string> models;
        std::map<std::string,Stamp> last_source;
        Stamp last=0;bool clock_seen=false;
        while(std::getline(in,line)){
            auto e=parse(line);
            require(e.t>=last,"event order");
            if(e.t!=last)clock_seen=false;
            require(!clock_seen,"clock must be final at stamp");
            last=e.t;clock_seen=e.id=="clock";
            require(e.t>last_source[e.id],"nonincreasing source stamp");last_source[e.id]=e.t;
            if(e.id!="clock"){auto p=models.emplace(e.id,e.model);require(p.first->second==e.model,"model changed");}
            events.push_back(std::move(e));
        }
        for(auto& id:enabled)require(models.count(id)>0,"mask source absent");
        BackendRegistry registry;
        require(register_mherb_ekf(registry)==Status::ok&&register_mherb_ukf(registry)==Status::ok,"register");
        auto backend=registry.create(backend_id);require(bool(backend),"backend");
        auto frames=std::make_shared<Frames>();
        const bool joint=models.count("flow")&&models.at("flow")=="camera_twist_se2";
        require(bool(models.count("flow"))==(argc>=10),"explicit flow mount required only for flow-bearing capture");
        require(joint==(argc>=19),"explicit joint camera covariance required");
        std::vector<double> camera_cov;
        if(joint){
            for(int i=10;i<19;++i)camera_cov.push_back(scalar(argv[i]));
            const auto& c=camera_cov;
            require(c[1]==c[3]&&c[2]==c[6]&&c[5]==c[7],"camera covariance symmetry");
            const double minor=c[0]*c[4]-c[1]*c[1];
            const double det=c[0]*(c[4]*c[8]-c[5]*c[5])-c[1]*(c[1]*c[8]-c[5]*c[2])+c[2]*(c[1]*c[5]-c[4]*c[2]);
            require(c[0]>0&&minor>0&&det>0&&std::isfinite(det),"camera covariance positive definite");
        }
        if(argc>=10){
            Transform t;
            t.translation={scalar(argv[7]),scalar(argv[8]),scalar(argv[9])};
            frames->flow_mount=t;
        }
        if(linear)require(joint&&enabled==std::set<std::string>{"flow","imu","wheel"}&&models.at("wheel")=="wheel_twist","linear experiment requires three differential sources");
        linear_trust::Policy trust;
        std::vector<std::pair<Stamp,std::string>> decisions;
        if(inertial){
            std::ifstream evidence(argv[19]);require(bool(evidence),"open inertial evidence");
            std::string l;std::getline(evidence,l);require(l=="available_ns,culprit","evidence header");
            while(std::getline(evidence,l)){
                auto v=split(l);require(v.size()==2,"evidence row");
                Stamp t=std::stoll(v[0]);require(t>0&&(decisions.empty()||t>decisions.back().first),"evidence order");
                require(v[1]=="wheel"||v[1]=="flow"||v[1]=="none","evidence culprit");
                decisions.emplace_back(t,v[1]);
            }
        }
        std::size_t next_decision=0;
        Stamp last_decision=0;std::string culprit="none";
        std::map<std::string,std::uint64_t> scaled;
        Fusion fusion("base",std::move(backend),frames);
        std::vector<SourceConfig> configs;
        for(const auto& id:enabled){
            SourceConfig c{id,models.at(id),id=="flow"?"flow":"base","odom"};
            c.freshness_timeout_ns=c.model=="lidar_twist_se2"?300000000:(id=="flow"?250000000:150000000);
            if(c.model=="lidar_twist_se2"){
                c.report_innovation=true;
                if(profile=="lidar_nis")c.innovation_gate_nis=11.3448667301; // chi-square(3), 99%; pilot only
            }
            configs.push_back(c);
        }
        require(fusion.configure_sources(configs)==Status::ok,"source config");
        std::map<std::string,std::uint64_t> seq,accepted,rejected,outliers;
        std::map<std::string,std::map<int,std::uint64_t>> statuses;
        Stamp initial=0;std::size_t ticks=0,valid=0,physical_vy=0;
        out<<std::setprecision(17)<<std::boolalpha;
        auto begin=std::chrono::steady_clock::now();
        for(const auto& e:events){
            if(e.id!="clock"){
                if(!enabled.count(e.id))continue;
                auto handle=fusion.source(e.id);require(bool(handle),"source handle");
                auto cov=e.model=="camera_twist_se2"?camera_cov:noise(e);
                if(inertial){
                    while(next_decision<decisions.size()&&decisions[next_decision].first<=e.t){
                        last_decision=decisions[next_decision].first;culprit=decisions[next_decision].second;++next_decision;
                    }
                    if(last_decision&&e.t-last_decision<=1000000000LL&&e.id==culprit){
                        linear_trust::inflate_vx(cov,e.v.size(),100.);++scaled[e.id];
                    }
                }else if(linear){
                    if(e.id=="wheel")trust.wheel(e.t,e.v[0],e.v[1]);
                    if(e.id=="flow"){
                        trust.camera(e.start,e.t,e.v[0],e.v[2],scalar(argv[8]));
                    }
                    if(trust.disagree(e.t)&&(e.id=="wheel"||(profile=="linear_symmetric"&&e.id=="flow"))){
                        linear_trust::inflate_vx(cov,e.v.size(),100.);
                        ++scaled[e.id];
                    }
                }
                auto s=fusion.submit({*handle,e.t,{},++seq[e.id],e.v,cov});
                ++statuses[e.id][static_cast<int>(s)];
                if(s==Status::ok){++accepted[e.id];if(!initial)initial=e.t;}
                else {++rejected[e.id];if(s==Status::outlier)++outliers[e.id];}
                continue;
            }
            if(initial)fusion.advance(e.t);
            auto est=fusion.snapshot();
            bool fresh=initial&&est.local_valid&&est.stamp==e.t;
            bool vy=est.planar_observability&&est.planar_observability->physical_axes[4];
            ++ticks;valid+=fresh;physical_vy+=vy;
            out<<"{\"stamp_ns\":"<<e.t<<",\"valid\":"<<fresh<<",\"vy_observed\":"<<vy
               <<",\"trajectory_gap\":"<<est.trajectory_gap;
            if(fresh){
                const auto p=est.odom_from_base.translation;const auto q=est.odom_from_base.rotation_xyzw;
                out<<",\"xyz\":["<<p[0]<<','<<p[1]<<','<<p[2]<<"],\"quat_xyzw\":["<<q[0]<<','<<q[1]<<','<<q[2]<<','<<q[3]<<']';
            }
            out<<"}\n";
        }
        require(ticks>5,"clock absent");
        require(!enabled.empty()||(!initial&&!valid&&!physical_vy),"empty mask produced observation");
        for(auto& id:enabled)require(seq[id]>0,"mask not exercised");
        // No lateral evidence in a differential+gyro-only mask.
        const bool lidar=enabled.count("lidar2d_0_laser")||enabled.count("lidar2d_1_laser")||enabled.count("lidar_base_scan");
        if(!lidar&&!enabled.count("flow")&&
           !(enabled.count("wheel")&&models.at("wheel")=="wheel_planar_twist"))
            require(!physical_vy&&!valid,"false lateral observation/validity");
        if(enabled.size()==1&&enabled.count("flow")&&!joint)
            require(!valid,"flow-only lacks independent angular observation");
        rusage usage{};getrusage(RUSAGE_SELF,&usage);
        auto elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
        summary<<std::setprecision(17)<<"{\"mask\":\""<<mask<<"\",\"backend\":\""<<backend_id
               <<"\",\"profile\":\""<<profile<<"\",\"initial_stamp_ns\":"<<initial<<",\"ticks\":"<<ticks
               <<",\"valid_ticks\":"<<valid<<",\"physical_vy_ticks\":"<<physical_vy
               <<",\"wall_ms_including_output\":"<<elapsed<<",\"peak_rss_kib\":"<<usage.ru_maxrss
               <<",\"covariance_status\":\"uncalibrated_pilot\",\"sources\":{";
        bool comma=false;
        for(const auto& id:enabled){
            if(comma)summary<<',';comma=true;
            summary<<'"'<<id<<"\":{\"attempted\":"<<seq[id]<<",\"accepted\":"<<accepted[id]
                   <<",\"rejected\":"<<rejected[id]<<",\"outliers\":"<<outliers[id]<<",\"vx_scaled\":"<<scaled[id]<<",\"status_codes\":{";
            bool sep=false;for(const auto& p:statuses[id]){if(sep)summary<<',';sep=true;summary<<'"'<<p.first<<"\":"<<p.second;}
            summary<<"}}";
        }
        summary<<"}}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
