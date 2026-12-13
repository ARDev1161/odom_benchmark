// SPDX-License-Identifier: GPL-3.0-or-later
// Separate offline RF2O executable, no link to libodom. Uncalibrated pair survey only.
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <optional>
#include <stdexcept>
using Scan=sensor_msgs::msg::LaserScan;
using Stamp=int64_t;
struct Item{Stamp t{};Scan s;};
int main(int argc,char** argv){
  if(argc!=3 && argc!=4)return 2;
  const bool native=argc==4 && std::string(argv[3])=="--native";
  if(argc==4 && !native)return 2;
  const Stamp min_ns=native ? 1LL : 50000000LL;
  const Stamp max_ns=native ? 50000000LL : 200000000LL;
  rclcpp::init(3,argv);
  try{
    std::ifstream in(argv[1]);std::ofstream out(argv[2]);
    if(!in||!out)throw std::runtime_error("open");
    out<<"start_ns,end_ns,status,dx,dy,dyaw\n"<<std::setprecision(17);
    rf2o::CLaserOdometry2D core;core.pair_local=true;core.setLaserPose(rf2o::Pose3d::Identity());
    geometry_msgs::msg::Pose origin;origin.orientation.w=1.;
    std::optional<Item> first;std::string line;Stamp last=0;size_t attempts=0,accepted=0;
    while(std::getline(in,line)){
      std::istringstream ss(line);Item x;size_t n;
      if(!(ss>>x.t>>n>>x.s.angle_min>>x.s.angle_increment>>x.s.angle_max>>x.s.range_min>>x.s.range_max)||n<64||n>8192||x.t<=last)
        throw std::runtime_error("malformed scan");
      last=x.t;x.s.header.stamp.sec=x.t/1000000000LL;x.s.header.stamp.nanosec=x.t%1000000000LL;x.s.header.frame_id="base_scan";
      x.s.ranges.resize(n);for(auto& b:x.s.ranges)if(!(ss>>b)||!std::isfinite(b)||b<0)throw std::runtime_error("bad beam");
      if(!first){first=std::move(x);continue;}
      ++attempts;
      auto a=std::move(*first);first.reset();
      out<<a.t<<','<<x.t<<',';
      if(x.t-a.t>max_ns||x.t-a.t<min_ns){out<<"gap,,,\n";continue;}
      core.init(a.s,origin);
      if(!core.odometryCalculation(x.s)){out<<"rejected,,,\n";continue;}
      const auto& z=core.getIncrement();
      const double dx=z.translation().x(),dy=z.translation().y(),da=rf2o::getYaw(z.rotation());
      if(!std::isfinite(dx)||!std::isfinite(dy)||!std::isfinite(da)){out<<"nonfinite,,,\n";continue;}
      ++accepted;out<<"ok,"<<dx<<','<<dy<<','<<da<<'\n';
    }
    if(attempts<1)throw std::runtime_error("no pairs");
    std::cout<<"RF2O_ACTUAL_PAIR_SURVEY attempted="<<attempts<<" accepted="<<accepted<<std::endl;
    rclcpp::shutdown();return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}
}
