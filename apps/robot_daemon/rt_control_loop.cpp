#include "rt_control_loop.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <cmath>

namespace teleop::daemon
{
namespace
{

inline uint64_t to_ns(const struct timespec & ts) noexcept
{
  return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

inline uint64_t monotonic_now_ns() noexcept
{
  struct timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return to_ns(ts);
}

inline void add_ns(struct timespec & ts, uint64_t delta_ns) noexcept
{
  const uint64_t total_ns = static_cast<uint64_t>(ts.tv_nsec) + delta_ns;
  ts.tv_sec += static_cast<time_t>(total_ns / 1'000'000'000ULL);
  ts.tv_nsec = static_cast<long>(total_ns % 1'000'000'000ULL);
}

}  // namespace

RtControlLoop::RtControlLoop(
  hal::ArmInterface & arm,
  hal::GripperInterface & gripper,
  int rate_hz,
  uint64_t watchdog_timeout_ns,
  int rt_priority) noexcept
: arm_(arm),
  gripper_(gripper),
  rate_hz_(std::clamp(rate_hz, 100, 2000)),
  rt_priority_(rt_priority),
  smoother_(1.0 / static_cast<double>(std::clamp(rate_hz, 100, 2000))),
  watchdog_(safety::WatchdogConfig{watchdog_timeout_ns})
{
  smoother_.set_limits(arm_.limits());
}

void RtControlLoop::run(std::atomic<bool> & stop_flag) noexcept
{
  if (rt_priority_ > 0) {
    (void)::mlockall(MCL_CURRENT | MCL_FUTURE);
    struct sched_param sp{};
    sp.sched_priority = std::clamp(rt_priority_, 1, 90);
    if (::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &sp) == 0) {
      rt_sched_active_.store(true, std::memory_order_relaxed);
    }
  }

  const double dt_sec = 1.0 / static_cast<double>(rate_hz_);
  const uint64_t period_ns = static_cast<uint64_t>(1'000'000'000ULL / static_cast<uint64_t>(rate_hz_));

  hal::JointState joint_state{};
  (void)arm_.read_state(joint_state, monotonic_now_ns());

  std::array<double, 6> q_init{};
  for (std::size_t i = 0U; i < 6U; ++i) {
    q_init[i] = joint_state.q[i];
  }
  smoother_.reset(q_init);

  control::JointVec q_cmd = control::JointVec::Map(q_init.data());
  control::JointVec dq_cmd = control::JointVec::Zero();
  const control::JointVec q_nominal = control::ArmKinematics::ready_pose();

  const Eigen::Isometry3d init_tf = kinematics_.forward_kinematics(q_cmd);
  retargeting::PoseSE3 prev_guarded_pose{
    init_tf.translation(), Eigen::Quaterniond(init_tf.linear()).normalized()};

  StampedWanCommand latest_cmd{};
  bool has_cmd = false;
  uint32_t last_cmd_seq = 0U;
  uint64_t echoed_op_time_ns = 0U;
  float gripper_target = 0.0F;
  float motion_scale = 1.0F;
  bool clutch_req = false;
  bool cautious_mode = false;
  auto prev_wd_state = safety::WatchdogState::IDLE;

  struct timespec next_wakeup{};
  ::clock_gettime(CLOCK_MONOTONIC, &next_wakeup);
  uint64_t prev_tick_ns = to_ns(next_wakeup);
  uint64_t tick = 0U;

  while (!stop_flag.load(std::memory_order_relaxed)) {
    add_ns(next_wakeup, period_ns);
    while (!stop_flag.load(std::memory_order_relaxed)) {
      const int rc = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wakeup, nullptr);
      if (rc == 0 || rc != EINTR) {
        break;
      }
    }
    if (stop_flag.load(std::memory_order_relaxed)) {
      break;
    }

    const uint64_t tick_start_ns = monotonic_now_ns();
    const uint64_t actual_period_ns =
      (tick_start_ns >= prev_tick_ns) ? (tick_start_ns - prev_tick_ns) : period_ns;
    prev_tick_ns = tick_start_ns;

    const double period_us = static_cast<double>(actual_period_ns) * 1e-3;
    const double jitter_us =
      std::abs(static_cast<double>(actual_period_ns) - static_cast<double>(period_ns)) * 1e-3;

    // Prevent burst catch-up spiral if the OS preempted us past the next deadline.
    const uint64_t target_ns = to_ns(next_wakeup);
    if (tick_start_ns > target_ns + period_ns) {
      overrun_count_.fetch_add(1U, std::memory_order_relaxed);
      ::clock_gettime(CLOCK_MONOTONIC, &next_wakeup);
    }

    // 1. Read robot joint state from HAL.
    const bool hal_ok = arm_.read_state(joint_state, tick_start_ns);
    const bool hardware_fault =
      (joint_state.status == hal::RobotStatus::FAULT) ||
      (joint_state.status == hal::RobotStatus::LIMIT_VIOLATION) ||
      (!hal_ok && joint_state.status == hal::RobotStatus::DISCONNECTED);
    const bool hardware_ok = !hardware_fault;
    control::JointVec q_meas;
    control::JointVec dq_meas;
    for (int i = 0; i < 6; ++i) {
      q_meas(i) = joint_state.q[static_cast<std::size_t>(i)];
      dq_meas(i) = joint_state.dq[static_cast<std::size_t>(i)];
    }

    // 2. Drain WAN command ring in FIFO order so watchdog sees every valid packet.
    StampedWanCommand incoming{};
    while (cmd_ring_.try_pop(incoming)) {
      const auto & pkt = incoming.pkt;
      const bool finite_ok =
        std::isfinite(pkt.pos[0]) && std::isfinite(pkt.pos[1]) && std::isfinite(pkt.pos[2]) &&
        std::isfinite(pkt.quat[0]) && std::isfinite(pkt.quat[1]) &&
        std::isfinite(pkt.quat[2]) && std::isfinite(pkt.quat[3]) &&
        std::isfinite(pkt.gripper_target) && std::isfinite(pkt.motion_scale);
      if (!finite_ok) {
        continue;
      }

      const bool pkt_estop = (pkt.flags & proto::kFlagEstop) != 0U;
      const bool pkt_reset_fault = (pkt.flags & proto::kFlagResetFault) != 0U;
      const bool pkt_clutch = (pkt.flags & proto::kFlagClutchEngaged) != 0U;
      const bool pkt_cautious = (pkt.flags & proto::kFlagCautiousMode) != 0U;

      if (watchdog_.on_packet(pkt.seq_num, pkt_clutch, pkt_estop, tick_start_ns)) {
        if (pkt_reset_fault && !pkt_estop) {
          watchdog_.clear_estop();
          if (!pkt_clutch) {
            watchdog_.clear_reclutch();
          }
        }
        latest_cmd = incoming;
        has_cmd = true;
        clutch_req = pkt_clutch;
        cautious_mode = pkt_cautious;
        last_cmd_seq = pkt.seq_num;
        echoed_op_time_ns = pkt.operator_send_time_ns;
        gripper_target = pkt.gripper_target;
        motion_scale = pkt.motion_scale;
      }
    }

    // 3. Advance safety watchdog state machine.
    const bool robot_stopped = dq_cmd.cwiseAbs().maxCoeff() < 1e-3;
    const auto wd_state = watchdog_.step(tick_start_ns, robot_stopped, hardware_ok);

    if (wd_state != prev_wd_state) {
      if (wd_state == safety::WatchdogState::ACTIVE) {
        q_cmd = q_meas;
        std::array<double, 6> q_sync{};
        for (int i = 0; i < 6; ++i) {
          q_sync[static_cast<std::size_t>(i)] = q_cmd(i);
        }
        smoother_.reset(q_sync);
        const Eigen::Isometry3d sync_tf = kinematics_.forward_kinematics(q_cmd);
        prev_guarded_pose = {
          sync_tf.translation(), Eigen::Quaterniond(sync_tf.linear()).normalized()};
        pos_filter_.reset();
        rot_filter_.reset();
        clutch_.disengage();
      } else if (wd_state == safety::WatchdogState::FAULT_STOP ||
        wd_state == safety::WatchdogState::IDLE)
      {
        clutch_.disengage();
      }
      prev_wd_state = wd_state;
    }

    const Eigen::Isometry3d ee_tf = kinematics_.forward_kinematics(q_cmd);
    const retargeting::PoseSE3 current_robot_pose{
      ee_tf.translation(), Eigen::Quaterniond(ee_tf.linear()).normalized()};

    bool workspace_clamped = false;
    bool singularity_damped = false;

    hal::JointCommand out_cmd{};
    out_cmd.dof = 6U;

    if (wd_state == safety::WatchdogState::ACTIVE && has_cmd) {
      // 4. Retargeting: 1-Euro tremor filter + relative SE(3) clutch.
      const Eigen::Vector3d raw_pos(
        latest_cmd.pkt.pos[0], latest_cmd.pkt.pos[1], latest_cmd.pkt.pos[2]);
      Eigen::Quaterniond raw_quat(
        latest_cmd.pkt.quat[0], latest_cmd.pkt.quat[1],
        latest_cmd.pkt.quat[2], latest_cmd.pkt.quat[3]);
      if (raw_quat.norm() < 1e-6) {
        raw_quat = Eigen::Quaterniond::Identity();
      }

      const retargeting::PoseSE3 filtered_op{
        pos_filter_.filter(raw_pos, dt_sec),
        rot_filter_.filter(raw_quat, dt_sec)};

      const double effective_scale =
        static_cast<double>(motion_scale) * (cautious_mode ? 0.5 : 1.0);
      const retargeting::PoseSE3 desired_pose =
        clutch_.update(clutch_req, filtered_op, current_robot_pose, effective_scale);

      // 5. Cartesian workspace guard + virtual tabletop clamping.
      const auto guarded = workspace_guard_.clamp_pose(
        desired_pose.position, desired_pose.orientation,
        prev_guarded_pose.position, prev_guarded_pose.orientation, dt_sec);
      prev_guarded_pose = {guarded.position, guarded.orientation};
      workspace_clamped = guarded.clamped;

      // 6. Singularity-damped QP differential IK.
      const auto ik_res = ik_solver_.solve_pose_step(
        kinematics_, q_cmd, dq_cmd,
        guarded.position, guarded.orientation, q_nominal, dt_sec);
      singularity_damped = ik_res.singularity_damped;

      // 7. Online jerk-limited trajectory smoother.
      std::array<double, 6> q_tgt_arr{};
      std::array<double, 6> dq_tgt_arr{};
      for (int i = 0; i < 6; ++i) {
        q_tgt_arr[static_cast<std::size_t>(i)] = ik_res.q_next(i);
        dq_tgt_arr[static_cast<std::size_t>(i)] = ik_res.dq(i);
      }
      const auto smooth_out = smoother_.step_position(q_tgt_arr, dq_tgt_arr);

      out_cmd.mode = hal::ControlMode::JOINT_POSITION;
      for (int i = 0; i < 6; ++i) {
        const auto idx = static_cast<std::size_t>(i);
        q_cmd(i) = smooth_out.q[idx];
        dq_cmd(i) = smooth_out.dq[idx];
        out_cmd.q_target[idx] = smooth_out.q[idx];
        out_cmd.dq_target[idx] = smooth_out.dq[idx];
      }

      hal::GripperCommand g_cmd{};
      g_cmd.target_position = gripper_target;
      (void)gripper_.write_command(g_cmd, dt_sec);
    } else if (wd_state == safety::WatchdogState::FAULT_STOP) {
      // Smooth jerk-limited deceleration to zero velocity.
      const auto stop_out = smoother_.step_stop();
      out_cmd.mode = hal::ControlMode::JOINT_POSITION;
      for (int i = 0; i < 6; ++i) {
        const auto idx = static_cast<std::size_t>(i);
        q_cmd(i) = stop_out.q[idx];
        dq_cmd(i) = stop_out.dq[idx];
        out_cmd.q_target[idx] = stop_out.q[idx];
        out_cmd.dq_target[idx] = stop_out.dq[idx];
      }
    } else {
      // IDLE or REQUIRE_RECLUTCH: hold measured joint position cleanly.
      q_cmd = q_meas;
      dq_cmd.setZero();
      out_cmd.mode = hal::ControlMode::HOLD;
      for (int i = 0; i < 6; ++i) {
        const auto idx = static_cast<std::size_t>(i);
        out_cmd.q_target[idx] = q_cmd(i);
        out_cmd.dq_target[idx] = 0.0;
      }
    }

    (void)arm_.write_command(out_cmd, tick_start_ns);

    hal::GripperState g_state{};
    (void)gripper_.read_state(g_state);

    const uint64_t tick_end_ns = monotonic_now_ns();
    const float exec_us = static_cast<float>(
      (tick_end_ns >= tick_start_ns) ? (tick_end_ns - tick_start_ns) : 0ULL) * 1e-3F;

    TelemetryRecord rec{};
    rec.tick = tick;
    rec.robot_time_ns = tick_start_ns;
    rec.echoed_operator_time_ns = echoed_op_time_ns;
    rec.last_cmd_seq = last_cmd_seq;
    rec.watchdog_state = static_cast<uint8_t>(wd_state);
    rec.robot_status = static_cast<uint8_t>(joint_state.status);
    rec.workspace_clamped = workspace_clamped ? 1U : 0U;
    rec.singularity_damped = singularity_damped ? 1U : 0U;
    rec.loop_period_us = static_cast<float>(period_us);
    rec.loop_jitter_us = static_cast<float>(jitter_us);
    rec.exec_time_us = exec_us;
    rec.gripper_pos = g_state.position;
    const Eigen::Isometry3d meas_tf = kinematics_.forward_kinematics(q_meas);
    const Eigen::Vector3d p_ee = meas_tf.translation();
    const Eigen::Quaterniond q_ee = Eigen::Quaterniond(meas_tf.linear()).normalized();
    rec.ee_pos = {p_ee.x(), p_ee.y(), p_ee.z()};
    rec.ee_quat = {q_ee.w(), q_ee.x(), q_ee.y(), q_ee.z()};
    for (std::size_t i = 0U; i < 6U; ++i) {
      rec.q[i] = joint_state.q[i];
      rec.dq[i] = joint_state.dq[i];
    }

    (void)telemetry_ring_.try_push(rec);
    ++tick;
    total_ticks_.store(tick, std::memory_order_relaxed);
  }

  hal::JointCommand hold_cmd{};
  hold_cmd.dof = 6U;
  hold_cmd.mode = hal::ControlMode::HOLD;
  (void)arm_.write_command(hold_cmd, monotonic_now_ns());
}

}  // namespace teleop::daemon
