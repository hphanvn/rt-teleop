#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/joystick.h>
#endif

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "transport/udp_socket.hpp"
#include "wan_teleop_packet.hpp"

namespace
{

std::atomic<bool> g_stop{false};

void on_sig(int /*sig*/)
{
  g_stop.store(true, std::memory_order_relaxed);
}

uint64_t monotonic_now_ns() noexcept
{
  struct timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

struct TerminalRawGuard
{
  bool active{false};
  struct termios old_tio{};

  void enable()
  {
    if (!::isatty(STDIN_FILENO)) {
      return;
    }
    if (::tcgetattr(STDIN_FILENO, &old_tio) == 0) {
      struct termios raw = old_tio;
      raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
      raw.c_cc[VMIN] = 0;
      raw.c_cc[VTIME] = 0;
      if (::tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
        const int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
        if (flags >= 0) {
          ::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
        }
        active = true;
      }
    }
  }

  ~TerminalRawGuard()
  {
    if (active) {
      ::tcsetattr(STDIN_FILENO, TCSANOW, &old_tio);
    }
  }
};

struct ClientConfig
{
  std::string robot_ip{"127.0.0.1"};
  uint16_t wan_cmd_port{teleop::proto::kDefaultWanCmdPort};
  uint16_t wan_telemetry_port{teleop::proto::kDefaultWanTelemetryPort};
  int rate_hz{60};
  std::string joystick_dev{};
  bool demo_figure8{false};
  double demo_blackout_sec{-1.0};
  double demo_blackout_ms{450.0};
  double duration_sec{0.0};
  double chaos_delay_ms{0.0};
  double chaos_jitter_ms{0.0};
  double chaos_loss{0.0};
  bool hud{true};
};

const char * watchdog_name(uint8_t s)
{
  switch (s) {
    case 0: return "IDLE";
    case 1: return "ACTIVE";
    case 2: return "FAULT_STOP";
    case 3: return "REQUIRE_RECLUTCH";
    default: return "UNKNOWN";
  }
}

void print_usage(const char * prog)
{
  std::cout << "Usage: " << prog << " [options]\n"
            << "  --robot-ip <ip>            Robot daemon IP (default: 127.0.0.1)\n"
            << "  --wan-cmd-port <port>      Daemon WAN command port (default: 9100)\n"
            << "  --wan-telemetry-port <p>   Local telemetry listen port (default: 9101)\n"
            << "  --rate <hz>                Operator stream rate (default: 60)\n"
            << "  --joystick <dev>           Linux joystick device (e.g. /dev/input/js0)\n"
            << "  --demo-figure8             Scripted SE(3) figure-8 trajectory\n"
            << "  --demo-blackout-sec <t>    Trigger blackout at t sec in demo mode\n"
            << "  --demo-blackout-ms <ms>    Blackout duration in ms (default: 450)\n"
            << "  --duration <sec>           Auto-exit after N seconds\n"
            << "  --chaos-delay-ms <ms>      Simulated WAN command one-way delay\n"
            << "  --chaos-jitter-ms <ms>     Simulated WAN command jitter\n"
            << "  --chaos-loss <prob>        Simulated WAN command loss [0..1]\n"
            << "  --no-hud                   Disable ANSI terminal HUD\n";
}

bool parse_args(int argc, char ** argv, ClientConfig & cfg)
{
  try {
    for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto need_val = [&](const char * name) -> const char * {
      if (i + 1 >= argc) {
        std::cerr << "Missing value for " << name << "\n";
        return nullptr;
      }
      return argv[++i];
    };
    if (arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      std::exit(0);
    } else if (arg == "--robot-ip") {
      const char * v = need_val("--robot-ip");
      if (!v) return false;
      cfg.robot_ip = v;
    } else if (arg == "--wan-cmd-port") {
      const char * v = need_val("--wan-cmd-port");
      if (!v) return false;
      cfg.wan_cmd_port = static_cast<uint16_t>(std::stoi(v));
    } else if (arg == "--wan-telemetry-port") {
      const char * v = need_val("--wan-telemetry-port");
      if (!v) return false;
      cfg.wan_telemetry_port = static_cast<uint16_t>(std::stoi(v));
    } else if (arg == "--rate") {
      const char * v = need_val("--rate");
      if (!v) return false;
      cfg.rate_hz = std::clamp(std::stoi(v), 10, 250);
    } else if (arg == "--joystick") {
      const char * v = need_val("--joystick");
      if (!v) return false;
      cfg.joystick_dev = v;
    } else if (arg == "--demo-figure8") {
      cfg.demo_figure8 = true;
    } else if (arg == "--demo-blackout-sec") {
      const char * v = need_val("--demo-blackout-sec");
      if (!v) return false;
      cfg.demo_blackout_sec = std::stod(v);
    } else if (arg == "--demo-blackout-ms") {
      const char * v = need_val("--demo-blackout-ms");
      if (!v) return false;
      cfg.demo_blackout_ms = std::stod(v);
    } else if (arg == "--duration") {
      const char * v = need_val("--duration");
      if (!v) return false;
      cfg.duration_sec = std::stod(v);
    } else if (arg == "--chaos-delay-ms") {
      const char * v = need_val("--chaos-delay-ms");
      if (!v) return false;
      cfg.chaos_delay_ms = std::stod(v);
    } else if (arg == "--chaos-jitter-ms") {
      const char * v = need_val("--chaos-jitter-ms");
      if (!v) return false;
      cfg.chaos_jitter_ms = std::stod(v);
    } else if (arg == "--chaos-loss") {
      const char * v = need_val("--chaos-loss");
      if (!v) return false;
      cfg.chaos_loss = std::stod(v);
    } else if (arg == "--no-hud") {
      cfg.hud = false;
    } else {
      std::cerr << "Unknown option: " << arg << "\n";
      return false;
    }
  }
  return true;
  } catch (const std::exception & e) {
    std::cerr << "Invalid argument value: " << e.what() << "\n";
    return false;
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, on_sig);
  std::signal(SIGTERM, on_sig);

  ClientConfig cfg{};
  if (!parse_args(argc, argv, cfg)) {
    return 1;
  }

  teleop::transport::UdpSocket sock{};
  if (!sock.bind_ipv4("0.0.0.0", cfg.wan_telemetry_port)) {
    std::cerr << "[operator_client] Failed to bind UDP port " << cfg.wan_telemetry_port << "\n";
    return 1;
  }
  sockaddr_in robot_addr{};
  if (!teleop::transport::make_ipv4_endpoint(cfg.robot_ip, cfg.wan_cmd_port, robot_addr)) {
    std::cerr << "[operator_client] Invalid robot IP: " << cfg.robot_ip << "\n";
    return 1;
  }

  teleop::transport::WanChaosConfig chaos_cfg{};
  chaos_cfg.enabled =
    (cfg.chaos_delay_ms > 0.0 || cfg.chaos_jitter_ms > 0.0 || cfg.chaos_loss > 0.0);
  chaos_cfg.base_delay_ms = cfg.chaos_delay_ms;
  chaos_cfg.jitter_ms = cfg.chaos_jitter_ms;
  chaos_cfg.packet_loss_prob = cfg.chaos_loss;
  chaos_cfg.seed = 0x123456789ABCDEF0ULL;
  teleop::transport::WanChaosEmitter chaos_tx(chaos_cfg);

  int js_fd = -1;
  if (!cfg.joystick_dev.empty()) {
    js_fd = ::open(cfg.joystick_dev.c_str(), O_RDONLY | O_NONBLOCK);
    if (js_fd < 0) {
      std::cerr << "[operator_client] Warning: could not open joystick " << cfg.joystick_dev << "\n";
    }
  }

  TerminalRawGuard tty_guard;
  if (!cfg.demo_figure8) {
    tty_guard.enable();
  }

  Eigen::Vector3d op_pos(0.0, 0.0, 0.0);
  Eigen::Vector3d op_rpy(0.0, 0.0, 0.0);
  bool clutch_engaged = cfg.demo_figure8;
  bool estop = false;
  bool reset_fault = false;
  bool cautious_mode = false;
  float gripper_target = 0.0F;
  float motion_scale = 1.0F;
  bool blackout_triggered = false;

  teleop::proto::WanTelemetryPacket last_telem{};
  bool has_telem = false;
  uint32_t seq_num = 1U;
  uint64_t rx_telem_count = 0U;
  constexpr std::size_t kMaxRttSamples = 65536U;
  std::vector<double> rtt_samples_ms;
  rtt_samples_ms.reserve(kMaxRttSamples);
  std::size_t rtt_write_idx = 0U;
  double max_rtt_ms = 0.0;

  const uint64_t start_ns = monotonic_now_ns();
  const uint64_t duration_ns =
    (cfg.duration_sec > 0.0) ? static_cast<uint64_t>(cfg.duration_sec * 1e9) : 0ULL;
  const auto tick_period = std::chrono::microseconds(1'000'000 / cfg.rate_hz);
  const double dt_sec = 1.0 / static_cast<double>(cfg.rate_hz);
  uint64_t last_hud_ns = 0U;
  auto next_tick = std::chrono::steady_clock::now();

  std::cout << "[operator_client] Streaming to " << cfg.robot_ip << ":" << cfg.wan_cmd_port
            << " at " << cfg.rate_hz << " Hz"
            << (cfg.demo_figure8 ? " (demo-figure8)" : " (interactive)") << "\n";

  while (!g_stop.load(std::memory_order_relaxed)) {
    const uint64_t now_ns = monotonic_now_ns();
    const double elapsed_sec = static_cast<double>(now_ns - start_ns) * 1e-9;
    if (duration_ns > 0U && (now_ns - start_ns) >= duration_ns) {
      break;
    }

    if (cfg.demo_figure8) {
      constexpr double kTwoPi = 6.283185307179586;
      const double w = kTwoPi * 0.25;  // 4 s per cycle
      op_pos.x() = 0.08 * std::sin(w * elapsed_sec);
      op_pos.y() = 0.12 * std::sin(2.0 * w * elapsed_sec);
      op_pos.z() = 0.05 * std::cos(w * elapsed_sec);
      op_rpy.z() = 0.15 * std::sin(w * elapsed_sec);
      gripper_target = static_cast<float>(0.5 + 0.5 * std::sin(w * elapsed_sec));

      if (!blackout_triggered && cfg.demo_blackout_sec >= 0.0 &&
        elapsed_sec >= cfg.demo_blackout_sec)
      {
        blackout_triggered = true;
        chaos_tx.trigger_blackout(
          now_ns, static_cast<uint64_t>(std::max(50.0, cfg.demo_blackout_ms) * 1e6));
      }

      // Automatic re-clutch sequence when daemon latches REQUIRE_RECLUTCH (state == 3).
      if (has_telem && last_telem.watchdog_state == 3U) {
        clutch_engaged = false;
      } else if (has_telem && last_telem.watchdog_state == 0U && !chaos_tx.in_blackout(now_ns)) {
        clutch_engaged = true;
      }
    } else {
      // Non-blocking keyboard input.
      char ch = 0;
      while (::read(STDIN_FILENO, &ch, 1) > 0) {
        constexpr double kStepPos = 0.012;
        constexpr double kStepRot = 0.04;
        switch (ch) {
          case ' ': clutch_engaged = !clutch_engaged; break;
          case 'w': case 'W': op_pos.x() += kStepPos; break;
          case 's': case 'S': op_pos.x() -= kStepPos; break;
          case 'a': case 'A': op_pos.y() += kStepPos; break;
          case 'd': case 'D': op_pos.y() -= kStepPos; break;
          case 'r': case 'R': op_pos.z() += kStepPos; break;
          case 'f': case 'F': op_pos.z() -= kStepPos; break;
          case 'i': case 'I': op_rpy.y() += kStepRot; break;
          case 'k': case 'K': op_rpy.y() -= kStepRot; break;
          case 'j': case 'J': op_rpy.z() += kStepRot; break;
          case 'l': case 'L': op_rpy.z() -= kStepRot; break;
          case 'u': case 'U': op_rpy.x() -= kStepRot; break;
          case 'o': case 'O': op_rpy.x() += kStepRot; break;
          case 'g': case 'G': gripper_target = (gripper_target < 0.5F) ? 1.0F : 0.0F; break;
          case 'm': case 'M': cautious_mode = !cautious_mode; break;
          case '+': case '=': motion_scale = std::min(2.0F, motion_scale + 0.1F); break;
          case '-': case '_': motion_scale = std::max(0.2F, motion_scale - 0.1F); break;
          case 'e': case 'E': estop = true; clutch_engaged = false; break;
          case 'c': case 'C': estop = false; reset_fault = true; break;
          case 'b': case 'B': chaos_tx.trigger_blackout(now_ns, 500'000'000ULL); break;
          case 'q': case 'Q': g_stop.store(true, std::memory_order_relaxed); break;
          default: break;
        }
      }

#ifdef __linux__
      if (js_fd >= 0) {
        struct js_event ev{};
        while (::read(js_fd, &ev, sizeof(ev)) == sizeof(ev)) {
          if (ev.type == JS_EVENT_BUTTON && ev.value == 1) {
            if (ev.number == 0) clutch_engaged = !clutch_engaged;
            if (ev.number == 1) { estop = true; clutch_engaged = false; }
            if (ev.number == 2) { estop = false; reset_fault = true; }
          } else if (ev.type == JS_EVENT_AXIS) {
            const double norm = static_cast<double>(ev.value) / 32767.0;
            const double dead = (std::abs(norm) < 0.12) ? 0.0 : norm;
            if (ev.number == 1) op_pos.x() -= dead * 0.25 * dt_sec;
            if (ev.number == 0) op_pos.y() -= dead * 0.25 * dt_sec;
            if (ev.number == 3) op_pos.z() -= dead * 0.25 * dt_sec;
          }
        }
      }
#else
      (void)dt_sec;
#endif
    }

    const Eigen::Quaterniond q_op =
      Eigen::AngleAxisd(op_rpy.z(), Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(op_rpy.y(), Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(op_rpy.x(), Eigen::Vector3d::UnitX());

    teleop::proto::WanCommandPacket pkt{};
    pkt.seq_num = seq_num++;
    pkt.operator_send_time_ns = now_ns;
    pkt.flags = 0U;
    if (clutch_engaged) pkt.flags |= teleop::proto::kFlagClutchEngaged;
    if (estop) pkt.flags |= teleop::proto::kFlagEstop;
    if (reset_fault) pkt.flags |= teleop::proto::kFlagResetFault;
    if (cautious_mode) pkt.flags |= teleop::proto::kFlagCautiousMode;
    reset_fault = false;

    pkt.pos[0] = op_pos.x();
    pkt.pos[1] = op_pos.y();
    pkt.pos[2] = op_pos.z();
    pkt.quat[0] = q_op.w();
    pkt.quat[1] = q_op.x();
    pkt.quat[2] = q_op.y();
    pkt.quat[3] = q_op.z();
    pkt.gripper_target = gripper_target;
    pkt.motion_scale = motion_scale;
    teleop::proto::finalize_packet(pkt);

    (void)chaos_tx.enqueue(sock, robot_addr, &pkt, sizeof(pkt), now_ns);
    (void)chaos_tx.flush(sock, now_ns);

    // Drain incoming telemetry.
    for (int i = 0; i < 16; ++i) {
      teleop::proto::WanTelemetryPacket tpkt{};
      const ssize_t n = sock.recv_from(&tpkt, sizeof(tpkt));
      if (n <= 0) {
        break;
      }
      if (static_cast<std::size_t>(n) == sizeof(tpkt) && teleop::proto::validate_packet(tpkt)) {
        last_telem = tpkt;
        has_telem = true;
        ++rx_telem_count;
        if (tpkt.echoed_operator_time_ns > 0U && now_ns >= tpkt.echoed_operator_time_ns) {
          const double rtt_ms =
            static_cast<double>(now_ns - tpkt.echoed_operator_time_ns) * 1e-6;
          if (rtt_ms < 5000.0) {
            max_rtt_ms = std::max(max_rtt_ms, rtt_ms);
            if (rtt_samples_ms.size() < kMaxRttSamples) {
              rtt_samples_ms.push_back(rtt_ms);
            } else {
              rtt_samples_ms[rtt_write_idx] = rtt_ms;
              rtt_write_idx = (rtt_write_idx + 1U) % kMaxRttSamples;
            }
          }
        }
      }
    }

    if (cfg.hud && (now_ns - last_hud_ns) >= 100'000'000ULL) {
      last_hud_ns = now_ns;
      const double last_rtt = rtt_samples_ms.empty() ? 0.0 : rtt_samples_ms.back();
      std::cout << "\r[HUD] state=" << (has_telem ? watchdog_name(last_telem.watchdog_state) : "WAIT")
                << " dof=" << (has_telem ? static_cast<unsigned>(last_telem.dof) : 0U)
                << " clutch=" << (clutch_engaged ? "ON" : "OFF")
                << " scale=" << std::fixed << std::setprecision(1) << motion_scale
                << " rtt=" << std::setprecision(1) << last_rtt << "ms"
                << " jitter=" << (has_telem ? last_telem.loop_jitter_us : 0.0F) << "us"
                << " ee=(" << std::setprecision(3)
                << (has_telem ? last_telem.ee_pos[0] : 0.0) << ","
                << (has_telem ? last_telem.ee_pos[1] : 0.0) << ","
                << (has_telem ? last_telem.ee_pos[2] : 0.0) << ")"
                << (has_telem && last_telem.workspace_clamped ? " [CLAMP]" : "")
                << (has_telem && last_telem.singularity_damped ? " [DAMP]" : "")
                << "    " << std::flush;
    }

    next_tick += tick_period;
    std::this_thread::sleep_until(next_tick);
  }

  // Send a graceful clutch-release packet on clean exit when not in blackout/e-stop.
  {
    const uint64_t exit_ns = monotonic_now_ns();
    if (!estop && !chaos_tx.in_blackout(exit_ns)) {
      teleop::proto::WanCommandPacket bye{};
      bye.seq_num = seq_num++;
      bye.operator_send_time_ns = exit_ns;
      bye.flags = 0U;
      bye.pos[0] = op_pos.x();
      bye.pos[1] = op_pos.y();
      bye.pos[2] = op_pos.z();
      bye.quat[0] = 1.0;
      bye.gripper_target = gripper_target;
      bye.motion_scale = motion_scale;
      teleop::proto::finalize_packet(bye);
      (void)sock.send_to(robot_addr, &bye, sizeof(bye));
    }
  }

  if (js_fd >= 0) {
    ::close(js_fd);
  }
  if (cfg.hud) {
    std::cout << "\n";
  }

  double p50 = 0.0, p95 = 0.0, p99 = 0.0, pmax = 0.0;
  if (!rtt_samples_ms.empty()) {
    std::sort(rtt_samples_ms.begin(), rtt_samples_ms.end());
    auto pct = [&](double q) {
      return rtt_samples_ms[static_cast<std::size_t>(q * static_cast<double>(rtt_samples_ms.size() - 1))];
    };
    p50 = pct(0.50);
    p95 = pct(0.95);
    p99 = pct(0.99);
    pmax = max_rtt_ms;
  }

  std::cout << "[operator_client] Summary: sent=" << chaos_tx.sent_count()
            << ", dropped_local=" << chaos_tx.dropped_count()
            << ", rx_telem=" << rx_telem_count
            << ", rtt_ms(p50/p95/p99/max)=" << std::fixed << std::setprecision(2)
            << p50 << "/" << p95 << "/" << p99 << "/" << pmax << "\n";
  return 0;
}
