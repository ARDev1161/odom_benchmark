// Actual libodom backend, no truth data loaded. Core IMU required.
#include "odom/backends/inertial.hpp"
#include "odom/fusion.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <sys/resource.h>
using namespace odom;
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
SourceConfig config(const char* id,const char* model){
    SourceConfig c{id,model,"base","odom"};
    auto p=std::make_shared<SourceProvenance>();p->complete=true;p->physical_sources={id};c.provenance=p;return c;
}
int main(int argc,char** argv){
    try{
        if(argc!=5)throw std::runtime_error("usage: inertial_replay initial events mask output");
        std::string mask=argv[3];
        bool imu=mask=="all"||mask=="imu"||mask=="all_ungated"||mask=="imu_dropout";
        bool gps=mask=="all"||mask=="gps"||mask=="all_ungated"||mask=="imu_dropout";
        if(!imu&&!gps&&mask!="none")throw std::runtime_error("mask");
        InertialBackendOptions o;
        o.session.core_imu_stream="imu";o.session.independent_correction_streams={"gps"};
        o.session.noise.gravity<<0,0,-9.8;
        // Provisional, explicit continuous densities, not ROS sample variance.
        o.session.noise.accelerometer=Eigen::Matrix3d::Identity()*1e-4;
        o.session.noise.gyro=Eigen::Matrix3d::Identity()*1e-6;
        o.initial.mean.reference_from_base.translation={0,0,.24};
        o.initial.covariance=InertialCovariance::Identity()*.01;
        o.initial.covariance.diagonal().segment<3>(3).setConstant(.25);
        std::ifstream init(argv[1]),in(argv[2]);std::ofstream out(argv[4]);
        if(!init||!in||!out)throw std::runtime_error("open");
        init>>o.initial.stamp;for(auto& x:o.initial.mean.reference_from_base.rotation_xyzw)init>>x;
        if(!init)throw std::runtime_error("initial row");
        Fusion fusion("base",make_inertial_backend(o),std::make_shared<TF>());
        auto ci=config("imu","inertial_imu_interval");
        auto cg=config("gps","inertial_position");cg.report_innovation=true;
        if(mask!="all_ungated")cg.innovation_gate_nis=11.34486673; // chi2(3), 99%
        std::vector<SourceConfig> sources{ci};
        if(gps)sources.push_back(cg);
        if(fusion.configure_sources(sources)!=Status::ok)throw std::runtime_error("configure");
        out<<std::setprecision(17);
        Stamp current=o.initial.stamp;std::uint64_t seqi=0,seqg=0;
        std::map<Status,size_t> imu_status,gps_status;size_t ticks=0,valid=0,nis_count=0,explicit_gaps=0;
        double nis_sum=0;
        auto write=[&](){
            auto s=fusion.snapshot();
            bool ok=imu&&s.local_valid&&s.stamp==current&&!s.trajectory_gap;
            ++ticks;valid+=ok;
            out<<"{\"stamp_ns\":"<<current<<",\"valid\":"<<(ok?"true":"false")
               <<",\"trajectory_gap\":"<<(s.trajectory_gap?"true":"false")<<",\"xyz\":[";
            for(int i=0;i<3;++i)out<<(i?",":"")<<s.odom_from_base.translation[i];
            out<<"],\"quat_xyzw\":[";
            for(int i=0;i<4;++i)out<<(i?",":"")<<s.odom_from_base.rotation_xyzw[i];
            out<<"]";
            if(s.inertial_status){
                out<<",\"velocity\":[";
                for(int i=0;i<3;++i)out<<(i?",":"")<<s.inertial_status->reference_velocity[i];
                out<<"]";
            }
            out<<"}\n";
        };
        auto begin=std::chrono::steady_clock::now();
        std::string line,kind;bool pending=false;
        while(std::getline(in,line)){
            std::istringstream row(line);row>>kind;
            if(kind=="imu"||kind=="gap"){
                if(pending)write();
                Stamp start=current,t;std::vector<double> v(6);
                if(kind=="imu"){row>>start>>t;for(auto& x:v)row>>x;}
                else row>>t;
                if(!row||start!=current||t<=current)throw std::runtime_error("interval order");
                current=t;pending=true;
                if(kind=="gap"){++explicit_gaps;fusion.reset_source("imu");fusion.advance(t);continue;}
                if(!imu||(mask=="imu_dropout"&&t-o.initial.stamp>=3'000'000'000LL&&t-o.initial.stamp<6'000'000'000LL)){
                    fusion.advance(t);continue;
                }
                Measurement m;m.source=*fusion.source("imu");m.start_stamp=start;m.stamp=t;
                m.sequence=++seqi;m.evidence_ids={{"imu",1,seqi}};m.value=v;m.covariance.assign(36,0);
                for(int i=0;i<6;++i)m.covariance[7*i]=i<3?1e-4:1e-6;
                ++imu_status[fusion.submit(m)];
            }else if(kind=="gps"){
                Stamp t;row>>t;std::vector<double> v(3),cov(9);
                for(auto& x:v)row>>x;for(auto& x:cov)row>>x;
                if(!row||t!=current||!pending)throw std::runtime_error("gps time");
                if(!gps)continue;
                Measurement m;m.source=*fusion.source("gps");m.stamp=t;m.sequence=++seqg;
                m.evidence_ids={{"gps",1,seqg}};m.value=v;m.covariance=cov;
                auto status=fusion.submit(m);++gps_status[status];
                for(auto& d:fusion.diagnostics())if(d.source.id=="gps"&&d.last_innovation_sequence==seqg&&d.last_innovation.statistics){
                    ++nis_count;nis_sum+=d.last_innovation.statistics->nis;
                }
            }else throw std::runtime_error("event kind");
        }
        if(pending)write();
        if(ticks<10||(!imu&&valid))throw std::runtime_error("invalid replay coverage");
        if(imu&&!valid)throw std::runtime_error("no inertial propagation");
        if(mask=="imu_dropout"&&fusion.snapshot().local_valid)throw std::runtime_error("false recovery after missing IMU");
        rusage usage{};getrusage(RUSAGE_SELF,&usage);
        std::cout<<"INERTIAL_REPLAY {\"mask\":\""<<mask<<"\",\"ticks\":"<<ticks<<",\"valid\":"<<valid
            <<",\"imu_accepted\":"<<imu_status[Status::ok]<<",\"gps_accepted\":"<<gps_status[Status::ok]
            <<",\"gps_outliers\":"<<gps_status[Status::outlier]<<",\"gps_attempted\":"<<seqg
            <<",\"gap_events\":"<<explicit_gaps<<",\"nis_count\":"<<nis_count<<",\"mean_nis\":"<<(nis_count?nis_sum/nis_count:0)
            <<",\"wall_ms\":"<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count()
            <<",\"rss_kib\":"<<usage.ru_maxrss<<"}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
