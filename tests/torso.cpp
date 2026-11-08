// Direct sensor, immutable receive pairing and consumer-age contracts. No DDS,
// hardware, synthetic publication or policy state transitions are constructed.
#include <anakin_env/torso_feedback.hpp>
#include <iostream>
#include <limits>

using namespace anakin;
using namespace anakin::env;
using namespace std::chrono_literals;
namespace {
void check(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}
template<class Fn> void rejected(Fn&& fn, const char* reason) {
  try { fn(); } catch (const std::exception&) { return; }
  throw std::runtime_error(reason);
}
sensor_msgs::msg::Imu sensor() {
  unitree_hg::msg::dds_::IMUState_ raw;
  raw.quaternion() = {static_cast<float>(std::cos(.25)), static_cast<float>(std::sin(.25)), 0.f, 0.f};
  raw.gyroscope() = {1.2f, -2.3f, 3.4f};
  raw.accelerometer() = {0.f, 0.f, 9.81f};
  auto out = decode_torso_imu(raw);
  check(out.header.frame_id == torso_imu_frame && out.orientation.w == raw.quaternion()[0] &&
        out.orientation.x == raw.quaternion()[1] && out.orientation.y == raw.quaternion()[2] &&
        out.orientation.z == raw.quaternion()[3], "Official wxyz is converted once to ROS xyzw");
  check(out.angular_velocity.y == raw.gyroscope()[1] &&
        out.linear_acceleration.z == raw.accelerometer()[2], "Gyro radians and accelerometer units remain unchanged");
  out.header.stamp.sec = 1234; out.header.stamp.nanosec = 5678;
  return out;
}
Frame lowstate(uint32_t tick) {
  Frame frame;
  frame.schema_version = schema_version; frame.schema_id = schema_id;
  frame.sdk_tick = tick;
  frame.validity = Frame::VALID_JOINTS | Frame::VALID_IMU;
  frame.imu.orientation.w = 1.;
  frame.imu.angular_velocity.y = .1;
  return frame;
}
void malformed() {
  unitree_hg::msg::dds_::IMUState_ raw;
  rejected([&] { decode_torso_imu(raw); }, "A zero quaternion was accepted");
  raw.quaternion()[0] = 1.f;
  raw.gyroscope()[1] = std::numeric_limits<float>::infinity();
  rejected([&] { decode_torso_imu(raw); }, "A nonfinite gyro was accepted");
  raw.gyroscope()[1] = 0.f;
  raw.accelerometer()[2] = std::numeric_limits<float>::quiet_NaN();
  rejected([&] { decode_torso_imu(raw); }, "A nonfinite accelerometer was accepted");
  raw.accelerometer()[2] = 0.f;
  raw.quaternion()[0] = 1.01f;
  rejected([&] { decode_torso_imu(raw); }, "A non-unit quaternion was accepted");
}
void pairing() {
  const auto start = Clock::time_point{} + 1s;
  GuardConfig guards;
  TorsoTracker torso;
  FeedbackTracker feedback;
  torso.observe(sensor(), start);
  check(feedback.observe_paired(lowstate(100), 5, start + 1ms, torso), "First joint sample pairs torso");
  const auto first = *feedback.sample();
  torso.observe(sensor(), start + 9ms);
  check(feedback.sample()->generation == first.generation && feedback.sample()->torso->receive_seq == 1,
        "Secondary reception does not republish or mutate a cached joint sample");
  check(!feedback.observe_paired(lowstate(100), 5, start + 10ms, torso) &&
        feedback.sample()->acquired == first.acquired, "Duplicate ticks never refresh paired acquisition");
  check(!feedback.observe_paired(lowstate(99), 5, start, torso) && torso.latest().has_value(),
        "Discarded old callbacks cannot clear a valid torso cache");
  Frame frame = first.frame;
  check(append_torso_snapshot(frame, first, guards, start + 10ms) == TorsoImuStatus::Available,
        "Fresh paired direct torso sample is available");
  check(frame.torso_imu_receive_seq == 1 && frame.torso_imu_age_ns == 10000000 &&
        frame.torso_joint_receive_skew_ns == 1000000 && frame.torso_imu_max_age_ns == 20000000 &&
        frame.torso_joint_max_skew_ns == 10000000, "Wire timing describes the original monotonic receptions");
  check(frame.torso_imu.header.stamp == first.torso->imu.header.stamp &&
        frame.imu == first.frame.imu && (frame.validity & Frame::VALID_IMU),
        "Assembly preserves original torso stamp and the legacy pelvis payload");
  check(append_torso_snapshot(frame, first, guards, start + 20ms) == TorsoImuStatus::Available &&
        torso_imu_status(frame, 1ns) == TorsoImuStatus::TooOld,
        "Consumer-held elapsed time consumes the same inclusive 20ms budget");
  check(append_torso_snapshot(frame, first, guards, start + 20ms + 1ns) == TorsoImuStatus::TooOld &&
        !(frame.validity & Frame::VALID_TORSO_IMU), "Stale direct data loses only its own validity bit");
  check(feedback.observe_paired(lowstate(101), 5, start + 10ms, torso) &&
        feedback.sample()->torso->receive_seq == 2, "New lowstate freezes the latest secondary reception");
  check(feedback.observe_paired(lowstate(102), 5, start + 11ms, torso) &&
        feedback.sample()->torso->receive_seq == 2, "A valid secondary reception may pair with multiple joint samples");
  check(feedback.observe_paired(lowstate(1), 5, start + 12ms, torso) &&
        !feedback.sample()->torso && !torso.latest() && feedback.rollbacks() == 1 &&
        feedback.sample()->generation == first.generation + 3,
        "Tick rollback clears optional cached data without resetting ENV generation");
  torso.observe(sensor(), start + 13ms);
  check(torso.latest()->receive_seq == 3, "Rollback creates no new sensor or transaction epoch");
  auto invalid = sensor(); invalid.orientation.w = 0.; invalid.orientation.x = 0.;
  torso.observe(invalid, start + 14ms);
  check(torso.bad_packets() == 1 && !torso.latest()->valid &&
        feedback.observe_paired(lowstate(2), 5, start + 15ms, torso),
        "Malformed secondary data is counted independently and does not reject valid lowstate");
  frame = feedback.sample()->frame;
  check(append_torso_snapshot(frame, *feedback.sample(), guards, start + 15ms) == TorsoImuStatus::InvalidMeasurement &&
        (frame.validity & (Frame::VALID_JOINTS | Frame::VALID_IMU)) == 3,
        "Malformed secondary data cannot poison legacy pelvis/joint admission");
  const auto stamp = sensor().header.stamp;
  torso.invalidate(start + 16ms, stamp);
  check(torso.bad_packets() == 2 && !torso.latest()->valid &&
        torso.latest()->imu.header.stamp == stamp && !valid_torso_measurement(torso.latest()->imu),
        "Decoder exceptions cannot manufacture a default identity quaternion reception");
}
void boundaries() {
  const auto now = Clock::time_point{} + 2s;
  GuardConfig guards;
  NativeSample sample;
  sample.frame = lowstate(1); sample.acquired = now;
  Frame frame = sample.frame;
  check(append_torso_snapshot(frame, sample, guards, now) == TorsoImuStatus::Missing,
        "Missing optional torso is explicit and preserves legacy admission");
  sample.torso = TorsoReception{sensor(), now - 10ms, 1, true};
  check(append_torso_snapshot(frame, sample, guards, now) == TorsoImuStatus::Available,
        "10ms receive skew boundary is inclusive");
  sample.torso->acquired -= 1ns;
  check(append_torso_snapshot(frame, sample, guards, now) == TorsoImuStatus::Skewed,
        "Receive skew beyond configured limit is rejected");
  guards.torso_joint_max_skew = 15ms;
  check(append_torso_snapshot(frame, sample, guards, now) == TorsoImuStatus::Available,
        "Receive skew limit is configurable");
  sample.torso->acquired = now + 1ns;
  check(append_torso_snapshot(frame, sample, guards, now) == TorsoImuStatus::InvalidTiming,
        "Future monotonic acquisitions are rejected");
  sample.torso->acquired = now;
  guards.torso_imu_max_age = -1ms;
  check(append_torso_snapshot(frame, sample, guards, now) == TorsoImuStatus::InvalidTiming,
        "Invalid configured budgets cannot wrap into a large unsigned age budget");
  guards.torso_imu_max_age = 20ms;
  check(append_torso_snapshot(frame, sample, guards, now) == TorsoImuStatus::Available,
        "Fresh valid sample fixture");
  check(torso_imu_status(frame, -1ns) == TorsoImuStatus::InvalidTiming,
        "Consumers reject backwards local hold duration");
  frame.torso_imu.header.frame_id = "pelvis";
  check(torso_imu_status(frame) == TorsoImuStatus::InvalidMeasurement,
        "Foundation admission cannot relabel the pelvis measurement as torso");
  frame.torso_imu.header.frame_id = torso_imu_frame;
  frame.torso_imu_age_ns = std::numeric_limits<uint64_t>::max();
  check(torso_imu_status(frame, 1ns) == TorsoImuStatus::TooOld,
        "Malicious or corrupted wire age cannot overflow consumer arithmetic");
}
}  // namespace
int main() {
  try {
    static_assert(schema_version == 4 && Frame::SCHEMA_VERSION == 4);
    check(std::string(Frame::SCHEMA_ID) == schema_id, "Generated and public schema identifiers agree");
    malformed(); pairing(); boundaries();
    std::cout << "Direct torso IMU decoding, pairing and timing contracts passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
