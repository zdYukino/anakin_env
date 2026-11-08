#pragma once
#include <anakin_env/native_codec.hpp>
#include <anakin_sdk/torso_imu.hpp>

namespace anakin::env {
struct TorsoReception {
  sensor_msgs::msg::Imu imu;
  Clock::time_point acquired{};
  uint64_t receive_seq = 0;
  bool valid = false;
};

// Called under the transport lock. Sequence counts receptions, not hardware
// samples. Invalid secondary packets invalidate only this optional sensor.
class TorsoTracker {
 public:
  void observe(sensor_msgs::msg::Imu imu, Clock::time_point acquired) {
    const bool valid = imu.header.frame_id == torso_imu_frame && valid_torso_measurement(imu);
    latest_ = TorsoReception{std::move(imu), acquired, ++sequence_, valid};
    if (!valid) ++bad_;
  }
  void invalidate(Clock::time_point acquired, const builtin_interfaces::msg::Time& stamp) {
    sensor_msgs::msg::Imu imu;
    imu.header.frame_id = torso_imu_frame;
    imu.header.stamp = stamp;
    // ROS Quaternion defaults to identity; an undecodable packet must never
    // manufacture a valid identity measurement in the invalidation path.
    imu.orientation.w = 0.;
    observe(std::move(imu), acquired);
  }
  void clear() { latest_.reset(); }  // Keep the per-ENV reception sequence monotonic.
  const std::optional<TorsoReception>& latest() const { return latest_; }
  uint64_t bad_packets() const { return bad_; }
 private:
  std::optional<TorsoReception> latest_;
  uint64_t sequence_ = 0, bad_ = 0;
};

struct NativeSample {
  Frame frame;
  Clock::time_point acquired{};
  uint8_t mode_machine = 0;
  uint64_t generation = 0;
  std::optional<TorsoReception> torso{};
  uint64_t bad_torso_packets = 0;
};
// Called under the receiver's lock. SDK tick is diagnostic metadata, never an
// Env sequence, transaction epoch, input connection or policy reset trigger.
class FeedbackTracker {
 public:
  bool observe(Frame frame, uint8_t mode_machine, Clock::time_point acquired,
               std::optional<TorsoReception> torso = {}, uint64_t bad_torso_packets = 0) {
    if (sample_ && (acquired < sample_->acquired || frame.sdk_tick == sample_->frame.sdk_tick))
      return false;
    if (sample_ && frame.sdk_tick < sample_->frame.sdk_tick) ++rollbacks_;
    sample_ = NativeSample{std::move(frame), acquired, mode_machine, ++generation_,
                           std::move(torso), bad_torso_packets};
    return true;
  }
  bool observe_paired(Frame frame, uint8_t mode_machine, Clock::time_point acquired,
                      TorsoTracker& torso) {
    if (sample_ && (acquired < sample_->acquired || frame.sdk_tick == sample_->frame.sdk_tick))
      return false;
    // Do not pair a pre-reset torso reception with the first post-reset joint
    // packet. This changes neither ENV's generation nor its policy transaction.
    if (sample_ && frame.sdk_tick < sample_->frame.sdk_tick) torso.clear();
    return observe(std::move(frame), mode_machine, acquired, torso.latest(), torso.bad_packets());
  }
  const std::optional<NativeSample>& sample() const { return sample_; }
  uint64_t rollbacks() const { return rollbacks_; }
 private:
  std::optional<NativeSample> sample_;
  uint64_t generation_ = 0, rollbacks_ = 0;
};
}  // namespace anakin::env
