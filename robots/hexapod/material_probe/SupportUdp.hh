#pragma once
// Instrumentation for a local Gazebo benchmark only, not a robot interface.
#include <array>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace m11
{
class SupportUdp
{
  int fd{-1};
  sockaddr_in address{};
public:
  ~SupportUdp() { if (fd >= 0) ::close(fd); }
  SupportUdp() = default;
  SupportUdp(const SupportUdp &) = delete;
  SupportUdp &operator=(const SupportUdp &) = delete;
  bool Open(const char *port)
  {
    if (!port || fd >= 0) return false;
    unsigned value = 0;
    const auto end = port + std::strlen(port);
    auto result = std::from_chars(port, end, value);
    if (result.ec != std::errc{} || result.ptr != end || value == 0 || value > 65535)
      return false;
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(static_cast<uint16_t>(value));
    fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    return fd >= 0;
  }
  bool Active() const { return fd >= 0; }
  void Send(int64_t ns, const std::array<char,6> &feet) const
  {
    if (!Active()) return;
    using namespace std::chrono;
    const auto now = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
    char data[96]{};
    const int length = std::snprintf(data, sizeof data, "%lld %lld %.*s",
      static_cast<long long>(ns), static_cast<long long>(now), 6, feet.data());
    if (length > 0 && length < static_cast<int>(sizeof data))
      (void)::sendto(fd, data, length, 0, reinterpret_cast<const sockaddr *>(&address), sizeof address);
  }
};
}  // namespace m11
