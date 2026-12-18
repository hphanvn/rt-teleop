#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace teleop::transport
{

[[nodiscard]] inline bool make_ipv4_endpoint(
  const std::string & ip, uint16_t port, sockaddr_in & out_addr) noexcept
{
  std::memset(&out_addr, 0, sizeof(out_addr));
  out_addr.sin_family = AF_INET;
  out_addr.sin_port = htons(port);
  return ::inet_pton(AF_INET, ip.c_str(), &out_addr.sin_addr) == 1;
}

/// Non-blocking POSIX UDP socket wrapper (RAII, move-only, zero heap allocations on I/O).
class UdpSocket
{
public:
  UdpSocket() = default;

  ~UdpSocket() { close(); }

  UdpSocket(const UdpSocket &) = delete;
  UdpSocket & operator=(const UdpSocket &) = delete;

  UdpSocket(UdpSocket && other) noexcept : fd_(other.fd_) { other.fd_ = -1; }

  UdpSocket & operator=(UdpSocket && other) noexcept
  {
    if (this != &other) {
      close();
      fd_ = other.fd_;
      other.fd_ = -1;
    }
    return *this;
  }

  bool open_nonblocking() noexcept
  {
    close();
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
      return false;
    }
    int reuse = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    const int flags = ::fcntl(fd_, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
      close();
      return false;
    }
    return true;
  }

  bool bind_ipv4(const std::string & bind_ip, uint16_t port) noexcept
  {
    if (!is_open() && !open_nonblocking()) {
      return false;
    }
    sockaddr_in addr{};
    if (!make_ipv4_endpoint(bind_ip, port, addr)) {
      return false;
    }
    return ::bind(fd_, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) == 0;
  }

  void close() noexcept
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  [[nodiscard]] bool is_open() const noexcept { return fd_ >= 0; }
  [[nodiscard]] int fd() const noexcept { return fd_; }

  bool send_to(const sockaddr_in & dest, const void * data, std::size_t len) const noexcept
  {
    if (fd_ < 0) {
      return false;
    }
    const ssize_t n = ::sendto(
      fd_, data, len, 0,
      reinterpret_cast<const sockaddr *>(&dest), sizeof(dest));
    return n == static_cast<ssize_t>(len);
  }

  /// Returns bytes received (>0), 0 if EAGAIN/EWOULDBLOCK, or -1 on socket error.
  ssize_t recv_from(
    void * buf, std::size_t max_len, sockaddr_in * out_src = nullptr) const noexcept
  {
    if (fd_ < 0) {
      return -1;
    }
    socklen_t src_len = sizeof(sockaddr_in);
    const ssize_t n = ::recvfrom(
      fd_, buf, max_len, 0,
      out_src != nullptr ? reinterpret_cast<sockaddr *>(out_src) : nullptr,
      out_src != nullptr ? &src_len : nullptr);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return 0;
      }
      return -1;
    }
    return n;
  }

private:
  int fd_{-1};
};

struct WanChaosConfig
{
  bool enabled{false};
  double base_delay_ms{0.0};
  double jitter_ms{0.0};
  double packet_loss_prob{0.0};
  uint64_t seed{0x9E3779B97F4A7C15ULL};
};

/// Zero-allocation in-process WAN impairment emulator (delay, jitter, loss, timed blackout).
class WanChaosEmitter
{
public:
  static constexpr std::size_t kQueueCapacity = 256U;
  static constexpr std::size_t kMaxPayloadBytes = 512U;

  explicit WanChaosEmitter(const WanChaosConfig & cfg = WanChaosConfig{}) noexcept
  : cfg_(cfg)
  {
    rng_state_ = (cfg_.seed != 0U) ? cfg_.seed : 0x9E3779B97F4A7C15ULL;
  }

  void configure(const WanChaosConfig & cfg) noexcept
  {
    cfg_ = cfg;
    rng_state_ = (cfg_.seed != 0U) ? cfg_.seed : 0x9E3779B97F4A7C15ULL;
  }

  void set_enabled(bool enabled) noexcept { cfg_.enabled = enabled; }
  [[nodiscard]] bool is_enabled() const noexcept { return cfg_.enabled; }

  void set_manual_blackout(bool active) noexcept
  {
    manual_blackout_ = active;
    if (active) {
      for (auto & slot : slots_) {
        slot.occupied = false;
      }
    }
  }

  [[nodiscard]] bool manual_blackout() const noexcept { return manual_blackout_; }

  [[nodiscard]] const WanChaosConfig & config() const noexcept { return cfg_; }

  void trigger_blackout(uint64_t now_ns, uint64_t duration_ns) noexcept
  {
    blackout_until_ns_ = now_ns + duration_ns;
  }

  [[nodiscard]] bool in_blackout(uint64_t now_ns) const noexcept
  {
    return manual_blackout_ || (now_ns < blackout_until_ns_);
  }

  /// Enqueue a packet (or send immediately if chaos & blackout are inactive).
  bool enqueue(
    const UdpSocket & sock,
    const sockaddr_in & dest,
    const void * data,
    std::size_t len,
    uint64_t now_ns) noexcept
  {
    if (len > kMaxPayloadBytes) {
      return false;
    }
    if (in_blackout(now_ns)) {
      ++dropped_count_;
      return true;
    }
    if (!cfg_.enabled) {
      ++sent_count_;
      return sock.send_to(dest, data, len);
    }
    if (next_uniform() < std::clamp(cfg_.packet_loss_prob, 0.0, 1.0)) {
      ++dropped_count_;
      return true;
    }

    const double jitter_offset = (next_uniform() * 2.0 - 1.0) * std::max(0.0, cfg_.jitter_ms);
    const double delay_ms = std::max(0.0, cfg_.base_delay_ms + jitter_offset);
    const uint64_t deliver_ns = now_ns + static_cast<uint64_t>(delay_ms * 1e6);

    if (deliver_ns <= now_ns) {
      ++sent_count_;
      return sock.send_to(dest, data, len);
    }

    for (auto & slot : slots_) {
      if (!slot.occupied) {
        slot.occupied = true;
        slot.deliver_ns = deliver_ns;
        slot.dest = dest;
        slot.len = len;
        std::memcpy(slot.payload.data(), data, len);
        return true;
      }
    }
    ++dropped_count_;
    return false;
  }

  /// Transmit any queued packets whose scheduled delivery timestamp <= now_ns.
  std::size_t flush(const UdpSocket & sock, uint64_t now_ns) noexcept
  {
    if (manual_blackout_) {
      return 0U;
    }
    std::size_t flushed = 0U;
    for (auto & slot : slots_) {
      if (slot.occupied && slot.deliver_ns <= now_ns) {
        if (sock.send_to(slot.dest, slot.payload.data(), slot.len)) {
          ++sent_count_;
          ++flushed;
        }
        slot.occupied = false;
      }
    }
    return flushed;
  }

  [[nodiscard]] uint64_t sent_count() const noexcept { return sent_count_; }
  [[nodiscard]] uint64_t dropped_count() const noexcept { return dropped_count_; }

private:
  struct Slot
  {
    bool occupied{false};
    uint64_t deliver_ns{0U};
    sockaddr_in dest{};
    std::size_t len{0U};
    std::array<uint8_t, kMaxPayloadBytes> payload{};
  };

  double next_uniform() noexcept
  {
    uint64_t x = rng_state_;
    x ^= x >> 12U;
    x ^= x << 25U;
    x ^= x >> 27U;
    rng_state_ = x;
    const uint64_t val = (x * 0x2545F4914F6CDD1DULL) >> 11U;
    return static_cast<double>(val) * (1.0 / 9007199254740992.0);
  }

  WanChaosConfig cfg_{};
  uint64_t rng_state_{0x9E3779B97F4A7C15ULL};
  uint64_t blackout_until_ns_{0U};
  bool manual_blackout_{false};
  uint64_t sent_count_{0U};
  uint64_t dropped_count_{0U};
  std::array<Slot, kQueueCapacity> slots_{};
};

}  // namespace teleop::transport
