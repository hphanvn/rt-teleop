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

inline retargeting::PoseSE3 pose_from_state_or_fk(
  const hal::JointState & state,
  const control::ArmKinematics & kinematics,
  const control::JointVec & q) noexcept
{
  if (state.has_ee_pose) {
    Eigen::Quaterniond q_ee(state.ee_quat[0], state.ee_quat[1], state.ee_quat[2], state.ee_quat[3]);
    if (q_ee.norm() < 1e-6) {
      q_ee = Eigen::Quaterniond::Identity();
    } else {
      q_ee.normalize();
    }
    return retargeting::PoseSE3{
      Eigen::Vector3d(state.ee_pos[0], state.ee_pos[1], state.ee_pos[2]),
      q_ee};
  }
  const Eigen::Isometry3d tf = kinematics.forward_kinematics(q);
  return retargeting::PoseSE3{
    tf.translation(), Eigen::Quaterniond(tf.linear()).normalized()};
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
  rate_hz_(std::clamp(rate_hz, 50, 2000)),
  rt_priority_(rt_priority),
  dof_(std::clamp<std::size_t>(arm.profile().dof, 1U, hal::kMaxJoints)),
  kinematics_(arm.profile()),
  smoother_(1.0 / static_cast<double>(std::clamp(rate_hz, 50, 2000))),
  watchdog_(safety::WatchdogConfig{watchdog_timeout_ns}),
  workspace_guard_(arm.profile().workspace)
{
  smoother_.set_limits(kinematics_.limits());
  q_nominal_ = kinematics_.ready_pose();
}

void RtControlLoop::prepare(uint64_t now_ns) noexcept
{
  hal::JointState joint_state{};
  (void)arm_.read_state(joint_state, now_ns);

  std::array<double, hal::kMaxJoints> q_init{};
  q_cmd_.setZero();
  dq_cmd_.setZero();
  for (std::size_t i = 0U; i < dof_; ++i) {
    const double qi = std::isfinite(joint_state.q[i]) ? joint_state.q[i] : q_nominal_(static_cast<Eigen::Index>(i));
    q_init[i] = qi;
    q_cmd_(static_cast<Eigen::Index>(i)) = qi;
  }
  smoother_.reset(q_init);

  prev_guarded_pose_ = pose_from_state_or_fk(joint_state, kinematics_, q_cmd_);
  pos_filter_.reset();
  rot_filter_.reset();
  clutch_.disengage();
  prev_wd_state_ = safety::WatchdogState::IDLE;
  has_cmd_ = false;
  tick_ = 0U;
  prepared_ = true;
}

void RtControlLoop::step_once(
  uint64_t tick_start_ns,
  double period_us,
  double jitter_us) noexcept
{
  if (!prepared_) {
    prepare(tick_start_ns);
  }

  const double dt_sec = 1.0 / static_cast<double>(rate_hz_);
  const auto & caps = arm_.capabilities();
  const bool use_joint_control = caps.supports_joint_position || caps.supports_joint_velocity;

  // 1. Read robot state from HAL and validate finite numbers at trust boundary.
  hal::JointState joint_state{};
  const bool hal_ok = arm_.read_state(joint_state, tick_start_ns);
  bool state_finite = true;
  for (std::size_t i = 0U; i < dof_; ++i) {
    if (!std::isfinite(joint_state.q[i]) || !std::isfinite(joint_state.dq[i])) {
      state_finite = false;
      break;
    }
  }
  if (joint_state.has_ee_pose) {
    for (std::size_t i = 0U; i < 3U; ++i) {
      state_finite = state_finite && std::isfinite(joint_state.ee_pos[i]);
    }
    for (std::size_t i = 0U; i < 4U; ++i) {
      state_finite = state_finite && std::isfinite(joint_state.ee_quat[i]);
    }
  }
  const bool hardware_initializing =
    (joint_state.status == hal::RobotStatus::INITIALIZING) && state_finite;
  const bool hardware_fault =
    !state_finite ||
    (joint_state.status == hal::RobotStatus::FAULT) ||
    (joint_state.status == hal::RobotStatus::LIMIT_VIOLATION) ||
    (!hal_ok && joint_state.status == hal::RobotStatus::DISCONNECTED);
  const bool hardware_ok = !hardware_fault;

  control::JointVec q_meas = control::JointVec::Zero();
  control::JointVec dq_meas = control::JointVec::Zero();
  if (state_finite) {
    for (std::size_t i = 0U; i < dof_; ++i) {
      const auto idx = static_cast<Eigen::Index>(i);
      q_meas(idx) = joint_state.q[i];
      dq_meas(idx) = joint_state.dq[i];
    }
  } else {
    q_meas = q_cmd_;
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

    const bool effective_clutch = pkt_clutch && !hardware_initializing;
    if (watchdog_.on_packet(pkt.seq_num, effective_clutch, pkt_estop, tick_start_ns)) {
      if (pkt_reset_fault && !pkt_estop) {
        if (caps.has_fault_recovery) {
          (void)arm_.clear_fault();
        }
        watchdog_.clear_estop();
        if (!effective_clutch) {
          watchdog_.clear_reclutch();
        }
      }
      latest_cmd_ = incoming;
      has_cmd_ = true;
      clutch_req_ = effective_clutch;
      cautious_mode_ = pkt_cautious;
      last_cmd_seq_ = pkt.seq_num;
      echoed_op_time_ns_ = pkt.operator_send_time_ns;
      gripper_target_ = pkt.gripper_target;
      motion_scale_ = pkt.motion_scale;
    }
  }

  // 3. Advance safety watchdog state machine.
  const bool robot_stopped = use_joint_control
    ? (dq_cmd_.head(static_cast<Eigen::Index>(dof_)).cwiseAbs().maxCoeff() < 1e-3)
    : (dq_meas.head(static_cast<Eigen::Index>(dof_)).cwiseAbs().maxCoeff() < 1e-3);
  const auto wd_state = watchdog_.step(tick_start_ns, robot_stopped, hardware_ok);

  if (wd_state != prev_wd_state_) {
    if (wd_state == safety::WatchdogState::ACTIVE) {
      q_cmd_ = q_meas;
      std::array<double, hal::kMaxJoints> q_sync{};
      for (std::size_t i = 0U; i < dof_; ++i) {
        q_sync[i] = q_cmd_(static_cast<Eigen::Index>(i));
      }
      smoother_.reset(q_sync);
      prev_guarded_pose_ = use_joint_control
        ? pose_from_state_or_fk(hal::JointState{}, kinematics_, q_cmd_)
        : pose_from_state_or_fk(joint_state, kinematics_, q_cmd_);
      pos_filter_.reset();
      rot_filter_.reset();
      clutch_.disengage();
    } else if (wd_state == safety::WatchdogState::FAULT_STOP ||
      wd_state == safety::WatchdogState::IDLE)
    {
      clutch_.disengage();
    }
    prev_wd_state_ = wd_state;
  }

  const retargeting::PoseSE3 current_robot_pose =
    use_joint_control
    ? pose_from_state_or_fk(hal::JointState{}, kinematics_, q_cmd_)
    : pose_from_state_or_fk(joint_state, kinematics_, q_meas);

  bool workspace_clamped = false;
  bool singularity_damped = false;
  retargeting::PoseSE3 desired_ee_pose = current_robot_pose;

  hal::JointCommand out_cmd{};
  out_cmd.dof = dof_;

  if (wd_state == safety::WatchdogState::ACTIVE && has_cmd_) {
    // 4. Retargeting: 1-Euro tremor filter + relative SE(3) clutch.
    const Eigen::Vector3d raw_pos(
      latest_cmd_.pkt.pos[0], latest_cmd_.pkt.pos[1], latest_cmd_.pkt.pos[2]);
    Eigen::Quaterniond raw_quat(
      latest_cmd_.pkt.quat[0], latest_cmd_.pkt.quat[1],
      latest_cmd_.pkt.quat[2], latest_cmd_.pkt.quat[3]);
    if (raw_quat.norm() < 1e-6) {
      raw_quat = Eigen::Quaterniond::Identity();
    }

    const retargeting::PoseSE3 filtered_op{
      pos_filter_.filter(raw_pos, dt_sec),
      rot_filter_.filter(raw_quat, dt_sec)};

    const double effective_scale =
      static_cast<double>(motion_scale_) * (cautious_mode_ ? 0.5 : 1.0);
    const retargeting::PoseSE3 desired_pose =
      clutch_.update(clutch_req_, filtered_op, current_robot_pose, effective_scale);
    desired_ee_pose = desired_pose;

    // 5. Cartesian workspace guard + virtual tabletop clamping.
    const auto guarded = workspace_guard_.clamp_pose(
      desired_pose.position, desired_pose.orientation,
      prev_guarded_pose_.position, prev_guarded_pose_.orientation, dt_sec);
    prev_guarded_pose_ = {guarded.position, guarded.orientation};
    workspace_clamped = guarded.clamped;

    if (use_joint_control) {
      // 6. Singularity-damped QP differential IK.
      const auto ik_res = ik_solver_.solve_pose_step(
        kinematics_, q_cmd_, dq_cmd_,
        guarded.position, guarded.orientation, q_nominal_, dt_sec);
      singularity_damped = ik_res.singularity_damped;

      // 7. Online jerk-limited trajectory smoother (velocity-tracked from differential IK).
      std::array<double, hal::kMaxJoints> dq_tgt_arr{};
      for (std::size_t i = 0U; i < dof_; ++i) {
        dq_tgt_arr[i] = ik_res.dq(static_cast<Eigen::Index>(i));
      }
      const auto smooth_out = smoother_.step_velocity(dq_tgt_arr);

      out_cmd.mode = caps.supports_joint_position
        ? hal::ControlMode::JOINT_POSITION
        : hal::ControlMode::JOINT_VELOCITY;
      for (std::size_t i = 0U; i < dof_; ++i) {
        const auto idx = static_cast<Eigen::Index>(i);
        q_cmd_(idx) = smooth_out.q[i];
        dq_cmd_(idx) = smooth_out.dq[i];
        out_cmd.q_target[i] = smooth_out.q[i];
        out_cmd.dq_target[i] = smooth_out.dq[i];
      }
    } else if (caps.supports_cartesian_pose) {
      out_cmd.mode = hal::ControlMode::CARTESIAN_POSE;
      out_cmd.cartesian_pos = {guarded.position.x(), guarded.position.y(), guarded.position.z()};
      const Eigen::Quaterniond q_g = guarded.orientation.normalized();
      out_cmd.cartesian_quat = {q_g.w(), q_g.x(), q_g.y(), q_g.z()};
    } else if (caps.supports_cartesian_twist) {
      out_cmd.mode = hal::ControlMode::CARTESIAN_TWIST;
      const Eigen::Vector3d v_lin = (guarded.position - current_robot_pose.position) / dt_sec;
      const Eigen::Quaterniond q_err =
        (guarded.orientation.normalized() * current_robot_pose.orientation.conjugate()).normalized();
      const Eigen::AngleAxisd aa(q_err);
      const Eigen::Vector3d v_ang = (aa.angle() * aa.axis()) / dt_sec;
      out_cmd.cartesian_twist = {v_lin.x(), v_lin.y(), v_lin.z(), v_ang.x(), v_ang.y(), v_ang.z()};
    }

    hal::GripperCommand g_cmd{};
    g_cmd.target_position = gripper_target_;
    (void)gripper_.write_command(g_cmd, dt_sec);
  } else if (wd_state == safety::WatchdogState::FAULT_STOP) {
    if (use_joint_control) {
      const auto stop_out = smoother_.step_stop();
      out_cmd.mode = caps.supports_joint_position
        ? hal::ControlMode::JOINT_POSITION
        : hal::ControlMode::JOINT_VELOCITY;
      for (std::size_t i = 0U; i < dof_; ++i) {
        const auto idx = static_cast<Eigen::Index>(i);
        q_cmd_(idx) = stop_out.q[i];
        dq_cmd_(idx) = stop_out.dq[i];
        out_cmd.q_target[i] = stop_out.q[i];
        out_cmd.dq_target[i] = stop_out.dq[i];
      }
    } else {
      out_cmd.mode = hal::ControlMode::HOLD;
    }
  } else {
    // IDLE or REQUIRE_RECLUTCH: hold measured position cleanly.
    q_cmd_ = q_meas;
    dq_cmd_.setZero();
    out_cmd.mode = hal::ControlMode::HOLD;
    for (std::size_t i = 0U; i < dof_; ++i) {
      out_cmd.q_target[i] = q_cmd_(static_cast<Eigen::Index>(i));
      out_cmd.dq_target[i] = 0.0;
    }
    if (!use_joint_control) {
      out_cmd.cartesian_pos = {
        current_robot_pose.position.x(),
        current_robot_pose.position.y(),
        current_robot_pose.position.z()};
      const Eigen::Quaterniond q_cur = current_robot_pose.orientation.normalized();
      out_cmd.cartesian_quat = {q_cur.w(), q_cur.x(), q_cur.y(), q_cur.z()};
    }
  }

  (void)arm_.write_command(out_cmd, tick_start_ns);

  hal::GripperState g_state{};
  (void)gripper_.read_state(g_state);

  const uint64_t tick_end_ns = monotonic_now_ns();
  const float exec_us = static_cast<float>(
    (tick_end_ns >= tick_start_ns) ? (tick_end_ns - tick_start_ns) : 0ULL) * 1e-3F;

  TelemetryRecord rec{};
  rec.tick = tick_;
  rec.robot_time_ns = tick_start_ns;
  rec.echoed_operator_time_ns = echoed_op_time_ns_;
  rec.last_cmd_seq = last_cmd_seq_;
  rec.watchdog_state = static_cast<uint8_t>(wd_state);
  rec.robot_status = static_cast<uint8_t>(joint_state.status);
  rec.workspace_clamped = workspace_clamped ? 1U : 0U;
  rec.singularity_damped = singularity_damped ? 1U : 0U;
  rec.loop_period_us = static_cast<float>(period_us);
  rec.loop_jitter_us = static_cast<float>(jitter_us);
  rec.exec_time_us = exec_us;
  rec.gripper_pos = g_state.position;
  rec.dof = static_cast<uint8_t>(dof_);

  const retargeting::PoseSE3 meas_pose = pose_from_state_or_fk(joint_state, kinematics_, q_meas);
  rec.ee_pos = {meas_pose.position.x(), meas_pose.position.y(), meas_pose.position.z()};
  rec.ee_quat = {
    meas_pose.orientation.w(), meas_pose.orientation.x(),
    meas_pose.orientation.y(), meas_pose.orientation.z()};
  for (std::size_t i = 0U; i < dof_; ++i) {
    rec.q[i] = joint_state.q[i];
    rec.dq[i] = joint_state.dq[i];
  }

  (void)telemetry_ring_.try_push(rec);

  VizSnapshot vsnap{};
  vsnap.robot_time_ns = tick_start_ns;
  vsnap.echoed_operator_time_ns = echoed_op_time_ns_;
  vsnap.ee_pos = rec.ee_pos;
  vsnap.ee_quat = rec.ee_quat;
  vsnap.desired_pos = {
    desired_ee_pose.position.x(), desired_ee_pose.position.y(), desired_ee_pose.position.z()};
  const Eigen::Quaterniond q_des_norm = desired_ee_pose.orientation.normalized();
  vsnap.desired_quat = {q_des_norm.w(), q_des_norm.x(), q_des_norm.y(), q_des_norm.z()};
  vsnap.loop_jitter_us = rec.loop_jitter_us;
  vsnap.gripper_pos = rec.gripper_pos;
  vsnap.watchdog_state = rec.watchdog_state;
  vsnap.workspace_clamped = rec.workspace_clamped;
  vsnap.clutch_engaged = (wd_state == safety::WatchdogState::ACTIVE && clutch_.is_engaged()) ? 1U : 0U;
  vsnap.singularity_damped = rec.singularity_damped;
  (void)viz_ring_.try_push(vsnap);

  ++tick_;
  total_ticks_.store(tick_, std::memory_order_relaxed);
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

  const uint64_t period_ns =
    static_cast<uint64_t>(1'000'000'000ULL / static_cast<uint64_t>(rate_hz_));

  prepare(monotonic_now_ns());

  struct timespec next_wakeup{};
  ::clock_gettime(CLOCK_MONOTONIC, &next_wakeup);
  uint64_t prev_tick_ns = to_ns(next_wakeup);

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

    step_once(tick_start_ns, period_us, jitter_us);
  }

  hal::JointCommand hold_cmd{};
  hold_cmd.dof = dof_;
  hold_cmd.mode = hal::ControlMode::HOLD;
  (void)arm_.write_command(hold_cmd, monotonic_now_ns());
}

}  // namespace teleop::daemon
