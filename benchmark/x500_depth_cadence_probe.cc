// Gazebo-side observer. Log only acquisition and same-host monotonic callback times.
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <cstdint>
#include <fstream>
#include <time.h>
#include <unistd.h>

int main() {
  std::ofstream output("smoke/native-stamps.csv");
  if (!output) return 1;
  auto log = [&output](const gz::msgs::Image &image) {
    const auto &header = image.header().stamp();
    timespec now{};
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) return;
    output << (std::int64_t(header.sec()) * 1000000000 + header.nsec()) << ','
           << (std::int64_t(now.tv_sec) * 1000000000 + now.tv_nsec) << std::endl;
  };
  gz::transport::Node node;
  if (!node.Subscribe<gz::msgs::Image>("/depth_camera", log)) return 2;
  while (true) pause();
}
