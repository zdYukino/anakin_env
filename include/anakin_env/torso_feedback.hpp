#pragma once

#include <anakin_env/config.hpp>
#include <anakin_env/feedback.hpp>

namespace anakin::env {

// Assemble from the immutable torso reception paired to this lowstate. A later
// assembly recomputes age but never refreshes the nested reception stamp.
inline TorsoImuStatus append_torso_snapshot(Frame& frame, const NativeSample& sample,
    const GuardConfig& guards, Clock::time_point now) {
  frame.validity &= ~Frame::VALID_TORSO_IMU;
  frame.torso_imu = sensor_msgs::msg::Imu{};
  frame.torso_imu.header.frame_id = torso_imu_frame;
  frame.torso_imu_receive_seq = 0;
  frame.torso_imu_age_ns = 0;
  frame.torso_joint_receive_skew_ns = 0;
  frame.torso_imu_max_age_ns = 0;
  frame.torso_joint_max_skew_ns = 0;
  if (guards.torso_imu_max_age.count() <= 0 || guards.torso_joint_max_skew.count() <= 0)
    return TorsoImuStatus::InvalidTiming;
  frame.torso_imu_max_age_ns = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(guards.torso_imu_max_age).count());
  frame.torso_joint_max_skew_ns = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(guards.torso_joint_max_skew).count());
  if (!sample.torso) return TorsoImuStatus::Missing;
  const auto& torso = *sample.torso;
  frame.torso_imu = torso.imu;
  frame.torso_imu_receive_seq = torso.receive_seq;
  if (now < torso.acquired || now < sample.acquired) return TorsoImuStatus::InvalidTiming;
  frame.torso_imu_age_ns = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now - torso.acquired).count());
  const auto skew = sample.acquired >= torso.acquired ? sample.acquired - torso.acquired
                                                     : torso.acquired - sample.acquired;
  frame.torso_joint_receive_skew_ns = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(skew).count());
  if (!torso.valid) return TorsoImuStatus::InvalidMeasurement;
  frame.validity |= Frame::VALID_TORSO_IMU;
  const auto status = torso_imu_status(frame);
  if (status != TorsoImuStatus::Available) frame.validity &= ~Frame::VALID_TORSO_IMU;
  return status;
}

}  // namespace anakin::env
