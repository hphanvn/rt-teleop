#include <time.h>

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
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "daemon_config.hpp"
#include "drivers/mock_driver/mock_arm_driver.hpp"
#ifdef TELEOP_HAS_PLAYGROUND
#include "drivers/playground_driver/playground_arm_driver.hpp"
#endif
#include "hal/arm_interface.hpp"
#include "hal/driver_registry.hpp"
#include "hal/robot_profile_loader.hpp"
#include "rt_control_loop.hpp"
#include "transport/udp_socket.hpp"
#include "wan_teleop_packet.hpp"

namespace
{

std::atomic<bool> g_stop_requested{false};

void on_signal(int /*sig*/)
{
  g_stop_requested.store(true, std::memory_order_relaxed);
}

uint64_t monotonic_now_ns() noexcept
{
  struct timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

void register_builtin_drivers()
{
  teleop::drivers::register_mock_driver();
#ifdef TELEOP_HAS_PLAYGROUND
  teleop::drivers::register_playground_driver();
#endif
}

void print_usage(const char * prog)
{
  std::cout << "Usage: " << prog << " [options]\n"
            << "  --driver <name>            Robot HAL driver (available:";
  for (const auto & name : teleop::hal::DriverRegistry::instance().list_drivers()) {
    std::cout << " " << name;
  }
  std::cout << "; default: mock)\n"
            << "  --robot-config <path>      Robot profile & driver config file\n"
            << "  --driver-opt <key=value>   Driver-specific key=value parameter (repeatable)\n"
            << "  --rate <hz>                Control loop rate in Hz (default: driver preferred)\n"
            << "  --wan-cmd-port <port>      WAN command UDP listen port (default: 9100)\n"
            << "  --wan-telemetry-port <p>   WAN telemetry UDP dest port (default: 9101)\n"
            << "  --viz-port <port>          Local UDP viz mirror port (default: 0=off, e.g. 9102)\n"
            << "  --operator-ip <ip>         Operator workstation IP (default: 127.0.0.1)\n"
            << "  --robot-ip <ip>            Driver shorthand for --driver-opt robot_ip=<ip>\n"
            << "  --robot-cmd-port <port>    Driver shorthand for --driver-opt robot_cmd_port=<p>\n"
            << "  --robot-state-port <port>  Driver shorthand for --driver-opt state_port=<p>\n"
            << "  --watchdog-ms <ms>         WAN link watchdog timeout (default: 250)\n"
            << "  --rt-priority <0..90>      SCHED_FIFO priority, 0=off (default: 0)\n"
            << "  --log-csv <path>           Write telemetry CSV log\n"
            << "  --log-bin <path>           Write binary TelemetryRecord log\n"
            << "  --duration <sec>           Auto-exit after N seconds (default: 0=infinite)\n"
            << "  --chaos-delay-ms <ms>      Simulated WAN telemetry one-way delay\n"
            << "  --chaos-jitter-ms <ms>     Simulated WAN telemetry jitter\n"
            << "  --chaos-loss <prob>        Simulated WAN telemetry loss [0..1]\n";
}

bool parse_args(
  int argc, char ** argv, teleop::daemon::DaemonConfig & cfg, bool & operator_ip_explicit)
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
      } else if (arg == "--driver") {
        const char * v = need_val("--driver");
        if (!v) return false;
        cfg.driver_name = v;
        cfg.driver_explicit = true;
      } else if (arg == "--robot-config") {
        const char * v = need_val("--robot-config");
        if (!v) return false;
        cfg.robot_config_path = v;
      } else if (arg == "--driver-opt") {
        const char * v = need_val("--driver-opt");
        if (!v) return false;
        const std::string kv(v);
        const std::size_t eq = kv.find('=');
        if (eq == std::string::npos || eq == 0U) {
          std::cerr << "Invalid --driver-opt (expected key=value): " << kv << "\n";
          return false;
        }
        cfg.driver_params[kv.substr(0U, eq)] = kv.substr(eq + 1U);
      } else if (arg == "--rate") {
        const char * v = need_val("--rate");
        if (!v) return false;
        cfg.rate_hz = std::stoi(v);
        if (cfg.rate_hz <= 0) {
          std::cerr << "--rate must be > 0\n";
          return false;
        }
        cfg.rate_explicit = true;
      } else if (arg == "--wan-cmd-port") {
        const char * v = need_val("--wan-cmd-port");
        if (!v) return false;
        const int p = std::stoi(v);
        if (p < 1 || p > 65535) {
          std::cerr << "--wan-cmd-port must be in [1, 65535]\n";
          return false;
        }
        cfg.wan_cmd_port = static_cast<uint16_t>(p);
      } else if (arg == "--wan-telemetry-port") {
        const char * v = need_val("--wan-telemetry-port");
        if (!v) return false;
        const int p = std::stoi(v);
        if (p < 1 || p > 65535) {
          std::cerr << "--wan-telemetry-port must be in [1, 65535]\n";
          return false;
        }
        cfg.wan_telemetry_port = static_cast<uint16_t>(p);
      } else if (arg == "--viz-port") {
        const char * v = need_val("--viz-port");
        if (!v) return false;
        const int p = std::stoi(v);
        if (p < 0 || p > 65535) {
          std::cerr << "--viz-port must be in [0, 65535]\n";
          return false;
        }
        cfg.viz_port = static_cast<uint16_t>(p);
      } else if (arg == "--operator-ip") {
        const char * v = need_val("--operator-ip");
        if (!v) return false;
        cfg.operator_ip = v;
        operator_ip_explicit = true;
      } else if (arg == "--robot-ip") {
        const char * v = need_val("--robot-ip");
        if (!v) return false;
        cfg.driver_params["robot_ip"] = v;
      } else if (arg == "--robot-cmd-port") {
        const char * v = need_val("--robot-cmd-port");
        if (!v) return false;
        cfg.driver_params["robot_cmd_port"] = v;
      } else if (arg == "--robot-state-port") {
        const char * v = need_val("--robot-state-port");
        if (!v) return false;
        cfg.driver_params["state_port"] = v;
      } else if (arg == "--watchdog-ms") {
        const char * v = need_val("--watchdog-ms");
        if (!v) return false;
        cfg.watchdog_ms = std::stod(v);
        if (!std::isfinite(cfg.watchdog_ms) || cfg.watchdog_ms <= 0.0) {
          std::cerr << "--watchdog-ms must be finite and > 0\n";
          return false;
        }
      } else if (arg == "--rt-priority") {
        const char * v = need_val("--rt-priority");
        if (!v) return false;
        cfg.rt_priority = std::stoi(v);
      } else if (arg == "--log-csv") {
        const char * v = need_val("--log-csv");
        if (!v) return false;
        cfg.log_csv_path = v;
      } else if (arg == "--log-bin") {
        const char * v = need_val("--log-bin");
        if (!v) return false;
        cfg.log_bin_path = v;
      } else if (arg == "--duration") {
        const char * v = need_val("--duration");
        if (!v) return false;
        cfg.duration_sec = std::stod(v);
        if (!std::isfinite(cfg.duration_sec) || cfg.duration_sec < 0.0) {
          std::cerr << "--duration must be finite and >= 0\n";
          return false;
        }
      } else if (arg == "--chaos-delay-ms") {
        const char * v = need_val("--chaos-delay-ms");
        if (!v) return false;
        cfg.chaos_delay_ms = std::stod(v);
        if (!std::isfinite(cfg.chaos_delay_ms) || cfg.chaos_delay_ms < 0.0) {
          std::cerr << "--chaos-delay-ms must be finite and >= 0\n";
          return false;
        }
      } else if (arg == "--chaos-jitter-ms") {
        const char * v = need_val("--chaos-jitter-ms");
        if (!v) return false;
        cfg.chaos_jitter_ms = std::stod(v);
        if (!std::isfinite(cfg.chaos_jitter_ms) || cfg.chaos_jitter_ms < 0.0) {
          std::cerr << "--chaos-jitter-ms must be finite and >= 0\n";
          return false;
        }
      } else if (arg == "--chaos-loss") {
        const char * v = need_val("--chaos-loss");
        if (!v) return false;
        cfg.chaos_loss = std::stod(v);
        if (!std::isfinite(cfg.chaos_loss) || cfg.chaos_loss < 0.0 || cfg.chaos_loss > 1.0) {
          std::cerr << "--chaos-loss must be in [0, 1]\n";
          return false;
        }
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
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  register_builtin_drivers();

  teleop::daemon::DaemonConfig cfg{};
  bool operator_ip_explicit = false;
  if (!parse_args(argc, argv, cfg, operator_ip_explicit)) {
    return 1;
  }

  teleop::hal::RobotConfigFile file_cfg{};
  const teleop::hal::RobotProfile * profile_override = nullptr;
  if (!cfg.robot_config_path.empty()) {
    std::string err;
    if (!teleop::hal::load_robot_config_file(cfg.robot_config_path, file_cfg, err)) {
      std::cerr << "[robot_daemon] " << err << "\n";
      return 1;
    }
    if (!cfg.driver_explicit && !file_cfg.driver_name.empty()) {
      cfg.driver_name = file_cfg.driver_name;
    }
    // Merge file driver_params as defaults under explicit CLI --driver-opt overrides.
    for (const auto & kv : file_cfg.driver_params) {
      cfg.driver_params.try_emplace(kv.first, kv.second);
    }
    if (file_cfg.has_profile) {
      profile_override = &file_cfg.profile;
    }
  }

  std::unique_ptr<teleop::hal::ArmInterface> arm =
    teleop::hal::DriverRegistry::instance().create(
      cfg.driver_name, cfg.driver_params, profile_override);
  if (!arm) {
    std::cerr << "[robot_daemon] Unknown or unavailable driver '" << cfg.driver_name
              << "'. Available:";
    for (const auto & name : teleop::hal::DriverRegistry::instance().list_drivers()) {
      std::cerr << " " << name;
    }
    std::cerr << "\n";
    return 1;
  }

  if (!cfg.rate_explicit && arm->capabilities().preferred_rate_hz > 0) {
    cfg.rate_hz = arm->capabilities().preferred_rate_hz;
  }

  if (!arm->connect()) {
    std::cerr << "[robot_daemon] Failed to connect arm driver '" << cfg.driver_name << "'\n";
    return 1;
  }

  teleop::hal::SimulatedGripper fallback_gripper{};
  teleop::hal::GripperInterface * active_gripper = arm->paired_gripper();
  if (active_gripper != nullptr) {
    if (!active_gripper->connect()) {
      std::cerr << "[robot_daemon] Warning: paired gripper connect() failed, using simulated fallback\n";
      active_gripper = &fallback_gripper;
    }
  } else {
    active_gripper = &fallback_gripper;
  }

  teleop::transport::UdpSocket wan_sock{};
  if (!wan_sock.bind_ipv4(cfg.wan_bind_ip, cfg.wan_cmd_port)) {
    std::cerr << "[robot_daemon] Failed to bind WAN command port " << cfg.wan_cmd_port << "\n";
    return 1;
  }

  sockaddr_in op_telemetry_addr{};
  if (!teleop::transport::make_ipv4_endpoint(
        cfg.operator_ip, cfg.wan_telemetry_port, op_telemetry_addr))
  {
    std::cerr << "[robot_daemon] Invalid operator IP: " << cfg.operator_ip << "\n";
    return 1;
  }

  sockaddr_in viz_addr{};
  const bool viz_enabled = (cfg.viz_port > 0U);
  if (viz_enabled) {
    (void)teleop::transport::make_ipv4_endpoint("127.0.0.1", cfg.viz_port, viz_addr);
  }

  teleop::transport::WanChaosConfig chaos_cfg{};
  chaos_cfg.enabled =
    (cfg.chaos_delay_ms > 0.0 || cfg.chaos_jitter_ms > 0.0 || cfg.chaos_loss > 0.0);
  chaos_cfg.base_delay_ms = cfg.chaos_delay_ms;
  chaos_cfg.jitter_ms = cfg.chaos_jitter_ms;
  chaos_cfg.packet_loss_prob = cfg.chaos_loss;
  chaos_cfg.seed = 0xCAFEBABE12345678ULL;
  teleop::transport::WanChaosEmitter chaos_tx(chaos_cfg);

  std::ofstream csv_file;
  if (!cfg.log_csv_path.empty()) {
    csv_file.open(cfg.log_csv_path, std::ios::out | std::ios::trunc);
    if (!csv_file.is_open()) {
      std::cerr << "[robot_daemon] Failed to open CSV log: " << cfg.log_csv_path << "\n";
      return 1;
    }
    csv_file << "tick,robot_time_ns,echoed_operator_time_ns,last_cmd_seq,"
             << "watchdog_state,robot_status,workspace_clamped,singularity_damped,"
             << "loop_period_us,loop_jitter_us,exec_time_us,gripper_pos,dof,"
             << "ee_x,ee_y,ee_z,q0,q1,q2,q3,q4,q5,q6\n";
  }

  std::ofstream bin_file;
  if (!cfg.log_bin_path.empty()) {
    bin_file.open(cfg.log_bin_path, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!bin_file.is_open()) {
      std::cerr << "[robot_daemon] Failed to open binary log: " << cfg.log_bin_path << "\n";
      return 1;
    }
  }

  const uint64_t wd_ns = static_cast<uint64_t>(std::max(10.0, cfg.watchdog_ms) * 1e6);
  teleop::daemon::RtControlLoop rt_loop(*arm, *active_gripper, cfg.rate_hz, wd_ns, cfg.rt_priority);

  std::cout << "[robot_daemon] Started (driver=" << cfg.driver_name
            << ", profile=" << arm->profile().name
            << ", dof=" << arm->dof()
            << ", rate=" << cfg.rate_hz << " Hz, wan_rx=" << cfg.wan_cmd_port
            << ", wan_tx=" << cfg.operator_ip << ":" << cfg.wan_telemetry_port
            << ", watchdog=" << cfg.watchdog_ms << " ms)\n";

  std::thread rt_thread([&]() { rt_loop.run(g_stop_requested); });

  const uint64_t start_ns = monotonic_now_ns();
  const uint64_t duration_ns =
    (cfg.duration_sec > 0.0) ? static_cast<uint64_t>(cfg.duration_sec * 1e9) : 0ULL;

  uint32_t telemetry_seq = 1U;
  uint32_t viz_seq = 1U;
  uint64_t last_tx_ns = 0U;
  uint64_t last_viz_tx_ns = 0U;
  constexpr uint64_t kTelemetryPeriodNs = 16'666'667ULL;  // ~60 Hz WAN telemetry TX
  constexpr uint64_t kVizPeriodNs = 33'333'333ULL;        // ~30 Hz local viz mirror TX
  uint64_t rx_packets = 0U;
  uint64_t rx_bad_crc = 0U;

  constexpr std::size_t kMaxJitterSamples = 65536U;
  std::vector<double> jitter_samples;
  jitter_samples.reserve(kMaxJitterSamples);
  std::size_t jitter_write_idx = 0U;
  double max_jitter_us = 0.0;

  while (!g_stop_requested.load(std::memory_order_relaxed)) {
    const uint64_t now_ns = monotonic_now_ns();
    if (duration_ns > 0U && (now_ns - start_ns) >= duration_ns) {
      g_stop_requested.store(true, std::memory_order_relaxed);
      break;
    }

    // 1. Drain incoming WAN command packets and push to RT SPSC ring.
    for (int i = 0; i < 32; ++i) {
      teleop::proto::WanCommandPacket pkt{};
      sockaddr_in src{};
      const ssize_t n = wan_sock.recv_from(&pkt, sizeof(pkt), &src);
      if (n <= 0) {
        break;
      }
      if (static_cast<std::size_t>(n) == sizeof(pkt) && teleop::proto::validate_packet(pkt)) {
        if (!operator_ip_explicit) {
          op_telemetry_addr = src;
        }
        teleop::daemon::StampedWanCommand stamped{};
        stamped.pkt = pkt;
        stamped.rx_time_ns = now_ns;
        (void)rt_loop.cmd_ring().try_push(stamped);
        ++rx_packets;
      } else {
        ++rx_bad_crc;
      }
    }

    // 2. Drain RT telemetry ring -> CSV/binary logs + 60 Hz WAN TX.
    teleop::daemon::TelemetryRecord rec{};
    bool have_latest_rec = false;
    teleop::daemon::TelemetryRecord latest_rec{};

    while (rt_loop.telemetry_ring().try_pop(rec)) {
      have_latest_rec = true;
      latest_rec = rec;
      const double j_us = static_cast<double>(rec.loop_jitter_us);
      max_jitter_us = std::max(max_jitter_us, j_us);
      if (jitter_samples.size() < kMaxJitterSamples) {
        jitter_samples.push_back(j_us);
      } else {
        jitter_samples[jitter_write_idx] = j_us;
        jitter_write_idx = (jitter_write_idx + 1U) % kMaxJitterSamples;
      }

      if (csv_file.is_open()) {
        csv_file << rec.tick << "," << rec.robot_time_ns << ","
                 << rec.echoed_operator_time_ns << "," << rec.last_cmd_seq << ","
                 << static_cast<unsigned>(rec.watchdog_state) << ","
                 << static_cast<unsigned>(rec.robot_status) << ","
                 << static_cast<unsigned>(rec.workspace_clamped) << ","
                 << static_cast<unsigned>(rec.singularity_damped) << ","
                 << std::fixed << std::setprecision(2) << rec.loop_period_us << ","
                 << rec.loop_jitter_us << "," << rec.exec_time_us << ","
                 << std::setprecision(4) << rec.gripper_pos << ","
                 << static_cast<unsigned>(rec.dof) << ","
                 << rec.ee_pos[0] << "," << rec.ee_pos[1] << "," << rec.ee_pos[2] << ","
                 << rec.q[0] << "," << rec.q[1] << "," << rec.q[2] << ","
                 << rec.q[3] << "," << rec.q[4] << "," << rec.q[5] << "," << rec.q[6] << "\n";
      }
      if (bin_file.is_open()) {
        bin_file.write(reinterpret_cast<const char *>(&rec), sizeof(rec));
      }
    }

    if (have_latest_rec && (now_ns - last_tx_ns) >= kTelemetryPeriodNs) {
      last_tx_ns = now_ns;
      if (csv_file.is_open()) {
        csv_file.flush();
      }
      teleop::proto::WanTelemetryPacket tpkt{};
      tpkt.watchdog_state = latest_rec.watchdog_state;
      tpkt.robot_mode = latest_rec.robot_status;
      tpkt.seq_num = telemetry_seq++;
      tpkt.last_cmd_seq = latest_rec.last_cmd_seq;
      tpkt.robot_time_ns = latest_rec.robot_time_ns;
      tpkt.echoed_operator_time_ns = latest_rec.echoed_operator_time_ns;
      for (int i = 0; i < 3; ++i) {
        tpkt.ee_pos[i] = latest_rec.ee_pos[static_cast<std::size_t>(i)];
      }
      for (int i = 0; i < 4; ++i) {
        tpkt.ee_quat[i] = latest_rec.ee_quat[static_cast<std::size_t>(i)];
      }
      for (std::size_t i = 0U; i < teleop::proto::kWanMaxJoints; ++i) {
        tpkt.joint_pos[i] = latest_rec.q[i];
        tpkt.joint_vel[i] = latest_rec.dq[i];
      }
      tpkt.loop_period_us = latest_rec.loop_period_us;
      tpkt.loop_jitter_us = latest_rec.loop_jitter_us;
      tpkt.gripper_pos = latest_rec.gripper_pos;
      tpkt.workspace_clamped = latest_rec.workspace_clamped;
      tpkt.singularity_damped = latest_rec.singularity_damped;
      tpkt.dof = latest_rec.dof;
      teleop::proto::finalize_packet(tpkt);
      (void)chaos_tx.enqueue(wan_sock, op_telemetry_addr, &tpkt, sizeof(tpkt), now_ns);
    }

    teleop::daemon::VizSnapshot vsnap{};
    bool have_viz = false;
    while (rt_loop.viz_ring().try_pop(vsnap)) {
      have_viz = true;
    }
    if (viz_enabled && have_viz && (now_ns - last_viz_tx_ns) >= kVizPeriodNs) {
      last_viz_tx_ns = now_ns;
      const auto & ws = rt_loop.workspace_config();
      teleop::proto::VizTelemetryPacket vpkt{};
      vpkt.magic = teleop::proto::kVizMagic;
      vpkt.version = teleop::proto::kVizVersion;
      vpkt.watchdog_state = vsnap.watchdog_state;
      vpkt.workspace_clamped = vsnap.workspace_clamped;
      vpkt.clutch_engaged = vsnap.clutch_engaged;
      vpkt.singularity_damped = vsnap.singularity_damped;
      vpkt.seq_num = viz_seq++;
      vpkt.robot_time_ns = vsnap.robot_time_ns;
      vpkt.echoed_operator_time_ns = vsnap.echoed_operator_time_ns;
      for (int i = 0; i < 3; ++i) {
        vpkt.ee_pos[i] = vsnap.ee_pos[static_cast<std::size_t>(i)];
        vpkt.desired_pos[i] = vsnap.desired_pos[static_cast<std::size_t>(i)];
        vpkt.ws_min[i] = ws.min_bound(i);
        vpkt.ws_max[i] = ws.max_bound(i);
      }
      for (int i = 0; i < 4; ++i) {
        vpkt.ee_quat[i] = vsnap.ee_quat[static_cast<std::size_t>(i)];
        vpkt.desired_quat[i] = vsnap.desired_quat[static_cast<std::size_t>(i)];
      }
      vpkt.virtual_table_z = ws.virtual_table_z;
      vpkt.loop_jitter_us = vsnap.loop_jitter_us;
      vpkt.gripper_pos = vsnap.gripper_pos;
      (void)wan_sock.send_to(viz_addr, &vpkt, sizeof(vpkt));
    }

    (void)chaos_tx.flush(wan_sock, now_ns);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  if (rt_thread.joinable()) {
    rt_thread.join();
  }
  {
    teleop::daemon::TelemetryRecord rec{};
    while (rt_loop.telemetry_ring().try_pop(rec)) {
      if (csv_file.is_open()) {
        csv_file << rec.tick << "," << rec.robot_time_ns << ","
                 << rec.echoed_operator_time_ns << "," << rec.last_cmd_seq << ","
                 << static_cast<unsigned>(rec.watchdog_state) << ","
                 << static_cast<unsigned>(rec.robot_status) << ","
                 << static_cast<unsigned>(rec.workspace_clamped) << ","
                 << static_cast<unsigned>(rec.singularity_damped) << ","
                 << std::fixed << std::setprecision(2) << rec.loop_period_us << ","
                 << rec.loop_jitter_us << "," << rec.exec_time_us << ","
                 << std::setprecision(4) << rec.gripper_pos << ","
                 << static_cast<unsigned>(rec.dof) << ","
                 << rec.ee_pos[0] << "," << rec.ee_pos[1] << "," << rec.ee_pos[2] << ","
                 << rec.q[0] << "," << rec.q[1] << "," << rec.q[2] << ","
                 << rec.q[3] << "," << rec.q[4] << "," << rec.q[5] << "," << rec.q[6] << "\n";
      }
      if (bin_file.is_open()) {
        bin_file.write(reinterpret_cast<const char *>(&rec), sizeof(rec));
      }
    }
    if (csv_file.is_open()) {
      csv_file.flush();
      csv_file.close();
    }
    if (bin_file.is_open()) {
      bin_file.flush();
      bin_file.close();
    }
  }
  if (active_gripper != nullptr && active_gripper != &fallback_gripper) {
    active_gripper->disconnect();
  }
  arm->disconnect();

  double p50 = 0.0, p95 = 0.0, p99 = 0.0, pmax = 0.0;
  if (!jitter_samples.empty()) {
    std::sort(jitter_samples.begin(), jitter_samples.end());
    auto pct = [&](double q) {
      return jitter_samples[static_cast<std::size_t>(q * static_cast<double>(jitter_samples.size() - 1))];
    };
    p50 = pct(0.50);
    p95 = pct(0.95);
    p99 = pct(0.99);
    pmax = max_jitter_us;
  }

  std::cout << "[robot_daemon] Shutdown: ticks=" << rt_loop.total_ticks()
            << ", overruns=" << rt_loop.overrun_count()
            << ", rt_sched=" << (rt_loop.rt_sched_active() ? "SCHED_FIFO" : "SCHED_OTHER")
            << ", wan_rx=" << rx_packets << " (bad_crc=" << rx_bad_crc << ")"
            << ", jitter_us(p50/p95/p99/max)=" << std::fixed << std::setprecision(1)
            << p50 << "/" << p95 << "/" << p99 << "/" << pmax << "\n";
  return 0;
}
