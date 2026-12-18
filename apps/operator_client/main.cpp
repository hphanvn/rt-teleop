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
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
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
  int old_flags{0};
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
        old_flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
        if (old_flags >= 0) {
          ::fcntl(STDIN_FILENO, F_SETFL, old_flags | O_NONBLOCK);
        }
        active = true;
      }
    }
  }

  ~TerminalRawGuard()
  {
    if (active) {
      if (old_flags >= 0) {
        ::fcntl(STDIN_FILENO, F_SETFL, old_flags);
      }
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
  bool demo_script{false};
  double demo_blackout_sec{-1.0};
  double demo_blackout_ms{450.0};
  double duration_sec{0.0};
  bool duration_explicit{false};
  double chaos_delay_ms{0.0};
  double chaos_jitter_ms{0.0};
  double chaos_loss{0.0};
  std::string summary_json_path{};
  bool hud{true};
};

double smoothstep(double u) noexcept
{
  const double c = std::clamp(u, 0.0, 1.0);
  return c * c * (3.0 - 2.0 * c);
}

const char * watchdog_name(uint8_t s) noexcept
{
  switch (s) {
    case 0: return "IDLE";
    case 1: return "ACTIVE";
    case 2: return "FAULT_STOP";
    case 3: return "REQUIRE_RECLUTCH";
    default: return "UNKNOWN";
  }
}

std::string watchdog_badge(bool has_telem, uint8_t s)
{
  if (!has_telem) {
    return "\033[1;33m[   CONNECTING   ]\033[0m";
  }
  switch (s) {
    case 0: return "\033[1;36m[      IDLE      ]\033[0m";
    case 1: return "\033[1;42;30m[     ACTIVE     ]\033[0m";
    case 2: return "\033[1;41;97m[   FAULT_STOP   ]\033[0m";
    case 3: return "\033[1;43;30m[REQUIRE_RECLUTCH]\033[0m";
    default: return "\033[1;35m[    UNKNOWN     ]\033[0m";
  }
}

std::string clutch_badge(bool engaged)
{
  return engaged
    ? "\033[1;42;30m[   ENGAGED   ]\033[0m"
    : "\033[1;36m[ DISENGAGED  ]\033[0m";
}

std::string workspace_badge(bool has_telem, uint8_t clamped, uint8_t damped)
{
  if (!has_telem) {
    return "\033[2m[   --   ]\033[0m";
  }
  std::string out = clamped
    ? "\033[1;43;30m[  CLAMPED  ]\033[0m"
    : "\033[1;32m[    OK     ]\033[0m";
  if (damped) {
    out += " \033[1;33m[SINGULARITY DAMPED]\033[0m";
  }
  return out;
}

std::string demo_phase_label(double t_sec)
{
  if (t_sec < 1.0) {
    return "[1/4] Engaging clutch & stabilizing...";
  }
  if (t_sec < 10.0) {
    return "[1/4] Smooth SE(3) figure-8 under WAN chaos";
  }
  if (t_sec < 18.0) {
    return "[2/4] Virtual table clamp test (z_min = 0.05 m)";
  }
  if (t_sec < 22.0) {
    return "[3/4] Centering & active motion before link cut";
  }
  if (t_sec < 25.0) {
    return "[3/4] WAN BLACKOUT! Watchdog FAULT_STOP -> REQUIRE_RECLUTCH";
  }
  if (t_sec < 28.0) {
    return "[4/4] Link resumed: proving safety lock in REQUIRE_RECLUTCH";
  }
  if (t_sec < 30.5) {
    return "[4/4] Releasing & re-engaging clutch for recovery";
  }
  if (t_sec < 41.5) {
    return "[4/4] Resumed smooth teleoperation";
  }
  return "[4/4] Returning to neutral & disengaging clutch";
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
            << "  --demo-script              45s choreographed demo (chaos + clamp + blackout + recovery)\n"
            << "  --demo-blackout-sec <t>    Trigger blackout at t sec in demo mode\n"
            << "  --demo-blackout-ms <ms>    Blackout duration in ms (default: 450)\n"
            << "  --duration <sec>           Auto-exit after N seconds\n"
            << "  --sim-latency-ms <ms>      Simulated WAN one-way latency (alias: --chaos-delay-ms)\n"
            << "  --sim-jitter-ms <ms>       Simulated WAN jitter (alias: --chaos-jitter-ms)\n"
            << "  --sim-drop-rate <prob>     Simulated WAN packet loss [0..1] (alias: --chaos-loss)\n"
            << "  --summary-json <path>      Write end-of-run WAN RTT/loss summary JSON\n"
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
      } else if (arg == "--demo-script") {
        cfg.demo_script = true;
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
        cfg.duration_explicit = true;
      } else if (arg == "--chaos-delay-ms" || arg == "--sim-latency-ms") {
        const char * v = need_val(arg.c_str());
        if (!v) return false;
        cfg.chaos_delay_ms = std::max(0.0, std::stod(v));
      } else if (arg == "--chaos-jitter-ms" || arg == "--sim-jitter-ms") {
        const char * v = need_val(arg.c_str());
        if (!v) return false;
        cfg.chaos_jitter_ms = std::max(0.0, std::stod(v));
      } else if (arg == "--chaos-loss" || arg == "--sim-drop-rate") {
        const char * v = need_val(arg.c_str());
        if (!v) return false;
        cfg.chaos_loss = std::clamp(std::stod(v), 0.0, 1.0);
      } else if (arg == "--summary-json") {
        const char * v = need_val("--summary-json");
        if (!v) return false;
        cfg.summary_json_path = v;
      } else if (arg == "--no-hud") {
        cfg.hud = false;
      } else {
        std::cerr << "Unknown option: " << arg << "\n";
        return false;
      }
    }
    if (cfg.demo_script && !cfg.duration_explicit) {
      cfg.duration_sec = 45.0;
    }
    return true;
  } catch (const std::exception & e) {
    std::cerr << "Invalid argument value: " << e.what() << "\n";
    return false;
  }
}

void compute_demo_script_step(
  double t,
  Eigen::Vector3d & op_pos,
  Eigen::Vector3d & op_rpy,
  float & gripper_target,
  bool & clutch_engaged,
  bool & manual_blackout) noexcept
{
  constexpr double kTwoPi = 6.283185307179586;

  op_pos.setZero();
  op_rpy.setZero();
  gripper_target = 0.0F;

  if (t < 1.0) {
    clutch_engaged = true;
    manual_blackout = false;
    return;
  }

  if (t < 10.0) {
    // Beat 1: Smooth figure-8 / reach-and-retract under WAN chaos.
    clutch_engaged = true;
    manual_blackout = false;
    const double tau = t - 1.0;
    const double env = smoothstep(tau / 1.5) * smoothstep((9.0 - tau) / 1.5);
    const double w = kTwoPi * 0.22;
    op_pos.x() = env * 0.075 * std::sin(w * tau);
    op_pos.y() = env * 0.14 * std::sin(2.0 * w * tau);
    op_pos.z() = env * 0.06 * std::cos(w * tau);
    op_rpy.y() = env * 0.12 * std::sin(w * tau);
    gripper_target = static_cast<float>(0.5 + 0.5 * env * std::sin(w * tau));
    return;
  }

  if (t < 18.0) {
    // Beat 2: Drive straight down into virtual table plane (z_min = 0.05 m), hold clamped, retract.
    clutch_engaged = true;
    manual_blackout = false;
    double u = 0.0;
    if (t < 12.5) {
      u = smoothstep((t - 10.0) / 2.5);
    } else if (t < 15.5) {
      u = 1.0;
    } else {
      u = 1.0 - smoothstep((t - 15.5) / 2.5);
    }
    op_pos.x() = -0.06 * u;
    op_pos.z() = -0.58 * u;
    return;
  }

  if (t < 22.0) {
    // Beat 3a: Smooth active motion at center before link cut.
    clutch_engaged = true;
    manual_blackout = false;
    const double tau = t - 18.0;
    const double env = smoothstep(tau / 1.0);
    const double w = kTwoPi * 0.25;
    op_pos.x() = env * 0.05 * std::sin(w * tau);
    op_pos.y() = env * 0.11 * std::sin(w * tau);
    return;
  }

  if (t < 25.0) {
    // Beat 3b: Instant mid-motion WAN blackout (3.0 s) -> FAULT_STOP -> REQUIRE_RECLUTCH.
    clutch_engaged = true;
    manual_blackout = true;
    const double tau = t - 18.0;
    const double w = kTwoPi * 0.25;
    op_pos.x() = 0.05 * std::sin(w * tau);
    op_pos.y() = 0.11 * std::sin(w * tau);
    return;
  }

  if (t < 28.0) {
    // Beat 4a: Resume UDP packets while still clutched -> prove robot stays safely locked.
    clutch_engaged = true;
    manual_blackout = false;
    const double tau = t - 25.0;
    op_pos.y() = 0.12 * std::sin(kTwoPi * 0.4 * tau);
    return;
  }

  if (t < 29.5) {
    // Beat 4b: Release clutch to clear REQUIRE_RECLUTCH -> IDLE.
    clutch_engaged = false;
    manual_blackout = false;
    return;
  }

  if (t < 30.5) {
    // Beat 4c: Re-engage clutch -> ACTIVE (relative anchor resets cleanly).
    clutch_engaged = true;
    manual_blackout = false;
    return;
  }

  if (t < 41.5) {
    // Beat 4d: Smooth resumed teleoperation figure-8.
    clutch_engaged = true;
    manual_blackout = false;
    const double tau = t - 30.5;
    const double env = smoothstep(tau / 1.5) * smoothstep((11.0 - tau) / 1.5);
    const double w = kTwoPi * 0.22;
    op_pos.x() = env * 0.075 * std::sin(w * tau);
    op_pos.y() = env * 0.14 * std::sin(2.0 * w * tau);
    op_pos.z() = env * 0.05 * std::cos(w * tau);
    op_rpy.z() = env * 0.15 * std::sin(w * tau);
    gripper_target = static_cast<float>(0.5 + 0.5 * env * std::sin(w * tau));
    return;
  }

  // Beat 4e: Stop cleanly and release clutch.
  manual_blackout = false;
  clutch_engaged = (t < 43.0);
}

std::string render_hud(
  const ClientConfig & cfg,
  const teleop::transport::WanChaosEmitter & chaos_tx,
  uint64_t now_ns,
  double elapsed_sec,
  bool has_telem,
  const teleop::proto::WanTelemetryPacket & last_telem,
  bool clutch_engaged,
  bool estop,
  bool cautious_mode,
  float motion_scale,
  float gripper_target,
  double last_rtt_ms,
  double mean_rtt_ms,
  uint64_t rx_telem_count,
  bool is_tty)
{
  std::ostringstream oss;
  if (is_tty) {
    oss << "\033[H";
  }

  const char * mode_str =
    cfg.demo_script ? "AUTO-CHOREOGRAPHY (45s)"
    : (cfg.demo_figure8 ? "DEMO FIGURE-8" : "INTERACTIVE");

  const bool in_blackout = chaos_tx.in_blackout(now_ns);
  const bool chaos_on = chaos_tx.is_enabled();
  const auto & ccfg = chaos_tx.config();

  const uint64_t tx_total = chaos_tx.sent_count() + chaos_tx.dropped_count();
  const double est_loss_pct = (tx_total > 0U)
    ? (100.0 * static_cast<double>(chaos_tx.dropped_count()) / static_cast<double>(tx_total))
    : 0.0;

  auto line = [&](const std::string & content) {
    oss << content;
    if (is_tty) {
      oss << "\033[K";
    }
    oss << "\n";
  };

  line("\033[1;36m+====================================================================================+\033[0m");
  {
    std::ostringstream hdr;
    hdr << "\033[1;36m|\033[0m \033[1mRT-TELEOP OPERATOR HUD\033[0m  |  Mode: \033[1;37m" << mode_str
        << "\033[0m  |  t = " << std::fixed << std::setprecision(1) << std::setw(5) << elapsed_sec << " s";
    if (estop) {
      hdr << "  \033[1;41;97m[ E-STOP ]\033[0m";
    }
    line(hdr.str());
  }
  line("\033[1;36m+------------------------------------------------------------------------------------+\033[0m");

  {
    std::ostringstream s1;
    s1 << "  CLUTCH   : " << clutch_badge(clutch_engaged)
       << "    WATCHDOG: " << watchdog_badge(has_telem, last_telem.watchdog_state);
    line(s1.str());
  }
  {
    std::ostringstream s2;
    s2 << "  WORKSPACE: " << workspace_badge(has_telem, last_telem.workspace_clamped, last_telem.singularity_damped)
       << "    SCALE: " << std::fixed << std::setprecision(1) << motion_scale << "x"
       << (cautious_mode ? " \033[1;33m(CAUTIOUS 0.5x)\033[0m" : "")
       << "   GRIPPER: " << std::setprecision(0) << (gripper_target * 100.0F) << "%";
    line(s2.str());
  }
  {
    std::ostringstream s3;
    s3 << "  WAN LINK : RTT " << std::fixed << std::setprecision(1) << std::setw(5) << last_rtt_ms
       << " ms (avg " << std::setw(5) << mean_rtt_ms << " ms)"
       << " | Jitter " << std::setw(4) << (chaos_on ? ccfg.jitter_ms : 0.0) << " ms"
       << " | Loss " << std::setprecision(1) << (chaos_on ? ccfg.packet_loss_prob * 100.0 : 0.0) << "% ";
    if (in_blackout) {
      s3 << "\033[1;41;97m[WAN BLACKOUT]\033[0m";
    } else if (chaos_on) {
      s3 << "\033[1;33m[CHAOS ON]\033[0m";
    } else {
      s3 << "\033[1;32m[DIRECT]\033[0m";
    }
    line(s3.str());
  }

  line("\033[1;36m+------------------------------------------------------------------------------------+\033[0m");
  {
    std::ostringstream s4;
    s4 << "  EE POSE  : ("
       << std::fixed << std::setprecision(3)
       << std::setw(6) << (has_telem ? last_telem.ee_pos[0] : 0.0) << ", "
       << std::setw(6) << (has_telem ? last_telem.ee_pos[1] : 0.0) << ", "
       << std::setw(6) << (has_telem ? last_telem.ee_pos[2] : 0.0) << ") m"
       << "   | RT Loop Jitter: " << std::setprecision(1) << std::setw(6)
       << (has_telem ? last_telem.loop_jitter_us : 0.0F) << " us"
       << "   | DoF: " << (has_telem ? static_cast<unsigned>(last_telem.dof) : 0U);
    line(s4.str());
  }
  {
    std::ostringstream s5;
    s5 << "  JOINTS   : [";
    const std::size_t ndof = has_telem ? std::min<std::size_t>(last_telem.dof, 7U) : 6U;
    for (std::size_t i = 0U; i < ndof; ++i) {
      s5 << std::fixed << std::setprecision(2) << std::setw(6)
         << (has_telem ? last_telem.joint_pos[i] : 0.0);
      if (i + 1U < ndof) {
        s5 << ", ";
      }
    }
    s5 << "] rad";
    line(s5.str());
  }
  {
    std::ostringstream s6;
    s6 << "  PACKETS  : TX=" << chaos_tx.sent_count()
       << "  Dropped=" << chaos_tx.dropped_count()
       << " (" << std::fixed << std::setprecision(1) << est_loss_pct << "%)"
       << "  RX=" << rx_telem_count
       << "  Target=" << cfg.robot_ip << ":" << cfg.wan_cmd_port;
    line(s6.str());
  }

  if (cfg.demo_script) {
    const double total = std::max(1.0, cfg.duration_sec);
    const double frac = std::clamp(elapsed_sec / total, 0.0, 1.0);
    const int bar_w = 24;
    const int filled = static_cast<int>(std::round(frac * bar_w));
    std::string bar(static_cast<std::size_t>(filled), '#');
    bar.append(static_cast<std::size_t>(bar_w - filled), '-');
    std::ostringstream s7;
    s7 << "  DEMO BEAT: [" << bar << "] " << std::setw(3) << static_cast<int>(frac * 100.0)
       << "%  " << demo_phase_label(elapsed_sec);
    line(s7.str());
  }

  line("\033[1;36m+------------------------------------------------------------------------------------+\033[0m");
  line("  \033[1m[SPACE]\033[0m Clutch  \033[1m[WASD/RF]\033[0m XYZ  \033[1m[IJKL/UO]\033[0m RPY  \033[1m[X]\033[0m Sim WAN Drop  \033[1m[C]\033[0m Toggle Chaos  \033[1m[Q]\033[0m Quit & Audit");
  line("  \033[2m[G] Gripper  [M] Cautious  [+/-] Scale  [E/Z] E-Stop/Clear  [Arrows Up/Dn] +/-Z\033[0m");
  line("\033[1;36m+====================================================================================+\033[0m");

  return oss.str();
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
  tty_guard.enable();

  const bool is_stdout_tty = (::isatty(STDOUT_FILENO) != 0);
  if (cfg.hud && is_stdout_tty) {
    std::cout << "\033[2J\033[H\033[?25l" << std::flush;
  }

  Eigen::Vector3d op_pos(0.0, 0.0, 0.0);
  Eigen::Vector3d op_rpy(0.0, 0.0, 0.0);
  bool clutch_engaged = (cfg.demo_figure8 || cfg.demo_script);
  bool estop = false;
  bool reset_fault = false;
  bool cautious_mode = false;
  float gripper_target = 0.0F;
  float motion_scale = 1.0F;
  bool blackout_triggered = false;

  teleop::proto::WanTelemetryPacket last_telem{};
  bool has_telem = false;
  uint32_t seq_num = 1U;
  uint32_t prev_echoed_cmd_seq = 0U;
  uint64_t rx_telem_count = 0U;
  constexpr std::size_t kMaxRttSamples = 65536U;
  std::vector<double> rtt_samples_ms;
  rtt_samples_ms.reserve(kMaxRttSamples);
  std::size_t rtt_write_idx = 0U;
  double max_rtt_ms = 0.0;
  double rtt_sum_ms = 0.0;
  uint64_t rtt_total_count = 0U;

  const uint64_t start_ns = monotonic_now_ns();
  const uint64_t duration_ns =
    (cfg.duration_sec > 0.0) ? static_cast<uint64_t>(cfg.duration_sec * 1e9) : 0ULL;
  const auto tick_period = std::chrono::microseconds(1'000'000 / cfg.rate_hz);
  const double dt_sec = 1.0 / static_cast<double>(cfg.rate_hz);
  uint64_t last_hud_ns = 0U;
  const uint64_t hud_period_ns = is_stdout_tty ? 66'666'667ULL : 1'000'000'000ULL;
  auto next_tick = std::chrono::steady_clock::now();

  if (!cfg.hud || !is_stdout_tty) {
    std::cout << "[operator_client] Streaming to " << cfg.robot_ip << ":" << cfg.wan_cmd_port
              << " at " << cfg.rate_hz << " Hz"
              << (cfg.demo_script ? " (demo-script)" : (cfg.demo_figure8 ? " (demo-figure8)" : " (interactive)"))
              << "\n";
  }

  int esc_state = 0;

  while (!g_stop.load(std::memory_order_relaxed)) {
    const uint64_t now_ns = monotonic_now_ns();
    const double elapsed_sec = static_cast<double>(now_ns - start_ns) * 1e-9;
    if (duration_ns > 0U && (now_ns - start_ns) >= duration_ns) {
      break;
    }

    // Always poll keyboard for Quit / emergency override even in scripted modes.
    if (tty_guard.active) {
      char ch = 0;
      while (::read(STDIN_FILENO, &ch, 1) > 0) {
        if (esc_state == 0 && ch == '\033') {
          esc_state = 1;
          continue;
        }
        if (esc_state == 1) {
          esc_state = (ch == '[') ? 2 : 0;
          continue;
        }
        if (esc_state == 2) {
          esc_state = 0;
          if (!cfg.demo_figure8 && !cfg.demo_script) {
            if (ch == 'A') op_pos.z() += 0.012;       // Up arrow -> +Z
            else if (ch == 'B') op_pos.z() -= 0.012;  // Down arrow -> -Z
          }
          continue;
        }

        if (ch == 'q' || ch == 'Q') {
          g_stop.store(true, std::memory_order_relaxed);
          break;
        }
        if (ch == 'x' || ch == 'X') {
          chaos_tx.set_manual_blackout(!chaos_tx.manual_blackout());
          continue;
        }
        if (ch == 'c' || ch == 'C') {
          chaos_tx.set_enabled(!chaos_tx.is_enabled());
          continue;
        }
        if (cfg.demo_figure8 || cfg.demo_script) {
          continue;
        }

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
          case 'z': case 'Z': estop = false; reset_fault = true; break;
          case 'b': case 'B': chaos_tx.trigger_blackout(now_ns, 500'000'000ULL); break;
          default: break;
        }
      }
    }

    if (g_stop.load(std::memory_order_relaxed)) {
      break;
    }

    if (cfg.demo_script) {
      bool script_blackout = false;
      compute_demo_script_step(
        elapsed_sec, op_pos, op_rpy, gripper_target, clutch_engaged, script_blackout);
      chaos_tx.set_manual_blackout(script_blackout);
    } else if (cfg.demo_figure8) {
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

      if (has_telem && last_telem.watchdog_state == 3U) {
        clutch_engaged = false;
      } else if (has_telem && last_telem.watchdog_state == 0U && !chaos_tx.in_blackout(now_ns)) {
        clutch_engaged = true;
      }
    } else {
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
        if (tpkt.last_cmd_seq != prev_echoed_cmd_seq &&
          tpkt.echoed_operator_time_ns > 0U && now_ns >= tpkt.echoed_operator_time_ns)
        {
          prev_echoed_cmd_seq = tpkt.last_cmd_seq;
          const double rtt_ms =
            static_cast<double>(now_ns - tpkt.echoed_operator_time_ns) * 1e-6;
          if (rtt_ms < 5000.0) {
            max_rtt_ms = std::max(max_rtt_ms, rtt_ms);
            rtt_sum_ms += rtt_ms;
            ++rtt_total_count;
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

    if (cfg.hud && (now_ns - last_hud_ns) >= hud_period_ns) {
      last_hud_ns = now_ns;
      const double last_rtt = rtt_samples_ms.empty() ? 0.0 : rtt_samples_ms.back();
      const double mean_rtt =
        (rtt_total_count > 0U) ? (rtt_sum_ms / static_cast<double>(rtt_total_count)) : 0.0;
      if (is_stdout_tty) {
        std::cout << render_hud(
          cfg, chaos_tx, now_ns, elapsed_sec, has_telem, last_telem,
          clutch_engaged, estop, cautious_mode, motion_scale, gripper_target,
          last_rtt, mean_rtt, rx_telem_count, true) << std::flush;
      } else {
        std::cout << "[HUD t=" << std::fixed << std::setprecision(1) << elapsed_sec << "s] "
                  << "state=" << (has_telem ? watchdog_name(last_telem.watchdog_state) : "WAIT")
                  << " clutch=" << (clutch_engaged ? "ENGAGED" : "DISENGAGED")
                  << " ws=" << (has_telem && last_telem.workspace_clamped ? "CLAMPED" : "OK")
                  << " rtt=" << last_rtt << "ms"
                  << " ee=(" << std::setprecision(3)
                  << (has_telem ? last_telem.ee_pos[0] : 0.0) << ","
                  << (has_telem ? last_telem.ee_pos[1] : 0.0) << ","
                  << (has_telem ? last_telem.ee_pos[2] : 0.0) << ")\n" << std::flush;
      }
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
  if (cfg.hud && is_stdout_tty) {
    std::cout << "\033[?25h\n";
  }

  double p50 = 0.0, p95 = 0.0, p99 = 0.0, pmax = 0.0, rtt_mean = 0.0;
  if (rtt_total_count > 0U) {
    rtt_mean = rtt_sum_ms / static_cast<double>(rtt_total_count);
  }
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

  if (!cfg.summary_json_path.empty()) {
    std::ofstream jf(cfg.summary_json_path, std::ios::out | std::ios::trunc);
    if (jf.is_open()) {
      jf << std::fixed << std::setprecision(3)
         << "{\n"
         << "  \"sent\": " << chaos_tx.sent_count() << ",\n"
         << "  \"dropped_local\": " << chaos_tx.dropped_count() << ",\n"
         << "  \"rx_telem\": " << rx_telem_count << ",\n"
         << "  \"rtt_mean_ms\": " << rtt_mean << ",\n"
         << "  \"rtt_p50_ms\": " << p50 << ",\n"
         << "  \"rtt_p95_ms\": " << p95 << ",\n"
         << "  \"rtt_p99_ms\": " << p99 << ",\n"
         << "  \"rtt_max_ms\": " << pmax << ",\n"
         << "  \"configured_latency_ms\": " << cfg.chaos_delay_ms << ",\n"
         << "  \"configured_jitter_ms\": " << cfg.chaos_jitter_ms << ",\n"
         << "  \"configured_drop_rate\": " << cfg.chaos_loss << "\n"
         << "}\n";
    }
  }

  std::cout << "[operator_client] Summary: sent=" << chaos_tx.sent_count()
            << ", dropped_local=" << chaos_tx.dropped_count()
            << ", rx_telem=" << rx_telem_count
            << ", rtt_ms(mean/p50/p95/p99/max)=" << std::fixed << std::setprecision(2)
            << rtt_mean << "/" << p50 << "/" << p95 << "/" << p99 << "/" << pmax << "\n";
  return 0;
}
