// Real raw fixes through the existing libodom numerical GNSS processor.
#include "odom/processors/gnss.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <map>
using namespace odom;
int main(int argc,char** argv){
    try{
        if(argc!=3)throw std::runtime_error("usage: gnss_probe fix.txt observations.jsonl");
        auto p=make_gnss_processor({{45.,20.,100.}});
        std::ifstream in(argv[1]);std::ofstream out(argv[2]);
        if(!in||!out)throw std::runtime_error("open");
        out<<std::setprecision(17);
        std::map<std::string,size_t> counts;
        std::string line;Stamp last=0;uint64_t seq=0;
        while(std::getline(in,line)){
            std::istringstream s(line);std::string lat,lon,alt;double status;Stamp t;size_t n;
            if(!(s>>t>>lat>>lon>>alt>>status>>n)||t<=last||(n!=0&&n!=9))throw std::runtime_error("fix row");
            last=t;std::vector<double> cov;std::string token;
            for(size_t i=0;i<n;++i){if(!(s>>token))throw std::runtime_error("covariance row");cov.push_back(std::stod(token));}
            if(s>>token)throw std::runtime_error("extra fields");
            NumericSample sample{{"gps",1},t,{},++seq,gnss_fix_schema,{std::stod(lat),std::stod(lon),std::stod(alt),status},cov};
            auto z=p->process(sample);
            std::string kind=!z?"rejected":z->observation?"observation":status==-1?"no_fix":"unknown_covariance";
            ++counts[kind];out<<"{\"stamp_ns\":"<<t<<",\"kind\":\""<<kind<<"\"";
            if(z&&z->observation){
                auto& m=*z->observation;
                out<<",\"xy\":["<<m.value[0]<<","<<m.value[1]<<"],\"covariance\":[";
                for(size_t i=0;i<m.covariance.size();++i)out<<(i?",":"")<<m.covariance[i];
                out<<"]";
            }
            out<<"}\n";
        }
        if(seq<5)throw std::runtime_error("no real fixes");
        std::cout<<"GNSS_PROCESSOR {\"total\":"<<seq;
        for(auto& k:counts)std::cout<<",\""<<k.first<<"\":"<<k.second;
        std::cout<<"}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
