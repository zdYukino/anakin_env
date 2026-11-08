// Explicit DDS loopback fixture: synthetic HG telemetry on domain227/lo only.
// Never calls NativeTransport::write and publishes no LowCmd packets.
#include <anakin_env/transport.hpp>
#include <anakin_env/torso_feedback.hpp>
#include <cstring>
#include <iostream>
#include <thread>

using namespace anakin;
using namespace anakin::env;
using namespace std::chrono_literals;
namespace {
void check(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}
template<class Ready, class Publish> void until(const char* reason, Ready&& ready, Publish&& publish) {
  const auto deadline = Clock::now() + 2s;
  while (!ready()) {
    check(Clock::now() < deadline, reason);
    publish();
    std::this_thread::sleep_for(2ms);
  }
}
void sign(LowState& low) {
  std::array<uint32_t, sizeof(low) / 4> words{};
  std::memcpy(words.data(), &low, sizeof(low));
  low.crc() = crc_words(words.data(), words.size() - 1);
}
}  // namespace
int main() {
  try {
    NativeTransport transport;
    transport.start_loopback("lo", 227, false);
    unitree::robot::ChannelPublisher<LowState> joints("rt/lowstate");
    unitree::robot::ChannelPublisher<SecondaryImu> secondary(torso_imu_topic);
    joints.InitChannel(); secondary.InitChannel();
    LowState low;
    low.mode_machine() = 5; low.tick() = 1; low.imu_state().quaternion()[0] = 1.f;
    low.imu_state().gyroscope()[1] = .1f;
    SecondaryImu torso;
    torso.quaternion() = {static_cast<float>(std::cos(.155)), 0.f, static_cast<float>(std::sin(.155)), 0.f};
    torso.gyroscope()[1] = .8f; torso.accelerometer()[2] = 9.81f;
    GuardConfig guards;
    const auto publish_low = [&] { sign(low); check(joints.Write(low), "Loopback lowstate publication failed"); };
    const auto publish_torso = [&] { check(secondary.Write(torso), "Loopback secondary publication failed"); };
    const auto available = [&] {
      const auto sample = transport.sample();
      if (!sample) return false;
      Frame frame = sample->frame;
      return append_torso_snapshot(frame, *sample, guards, Clock::now()) == TorsoImuStatus::Available;
    };
    until("Production transport did not receive paired direct torso telemetry", available, [&] {
      publish_torso(); ++low.tick(); publish_low();
    });
    until("Pending joint reception did not drain before freeze check", [&] {
      const auto sample = transport.sample();
      return sample && sample->frame.sdk_tick == low.tick();
    }, [] {});
    auto first = *transport.sample();
    Frame frame = first.frame;
    check(append_torso_snapshot(frame, first, guards, Clock::now()) == TorsoImuStatus::Available,
          "First paired transport sample is unavailable");
    check(frame.imu.angular_velocity.y == .1f && frame.torso_imu.angular_velocity.y == .8f &&
          frame.torso_imu.orientation.y > .15, "Production transport mixed pelvis and torso data");
    const auto observed_age = frame.torso_imu_age_ns;
    const auto observed_skew = frame.torso_joint_receive_skew_ns;
    const auto original_stamp = frame.torso_imu.header.stamp;
    const auto original_sequence = frame.torso_imu_receive_seq;
    const auto original_generation = first.generation;
    // Change only the secondary topic. A joint publication is required to make
    // a new paired state; a secondary callback cannot repaint cached lowstate.
    torso.gyroscope()[1] = 1.3f;
    for (int i = 0; i < 3; ++i) { publish_torso(); std::this_thread::sleep_for(2ms); }
    const auto unchanged = *transport.sample();
    check(unchanged.generation == original_generation && unchanged.torso->receive_seq == original_sequence &&
          unchanged.torso->imu.header.stamp == original_stamp && unchanged.torso->imu.angular_velocity.y == .8f,
          "A new secondary packet mutated a frozen lowstate reception");
    // Invalid secondary data must be isolated from the generic corruption path.
    torso.quaternion() = {0.f, 0.f, 0.f, 0.f};
    until("Invalid secondary packet was not independently reported",
          [&] { return transport.bad_torso_packets() > 0; }, publish_torso);
    ++low.tick();
    until("Invalid secondary packet was not paired to a fresh joint state", [&] {
      const auto sample = transport.sample();
      return sample && sample->frame.sdk_tick == low.tick() && sample->torso && !sample->torso->valid;
    }, publish_low);
    auto invalid = *transport.sample(); frame = invalid.frame;
    check(append_torso_snapshot(frame, invalid, guards, Clock::now()) == TorsoImuStatus::InvalidMeasurement &&
          transport.bad_packets() == 0 && (frame.validity & 3) == 3,
          "Bad secondary data poisoned legacy lowstate/pelvis admission");
    torso.quaternion()[0] = 1.f;
    until("Direct secondary recovery did not produce a valid pair", available, [&] {
      publish_torso(); ++low.tick(); publish_low();
    });
    const auto recovery = *transport.sample();
    std::this_thread::sleep_for(22ms);
    frame = recovery.frame;
    check(append_torso_snapshot(frame, recovery, guards, Clock::now()) == TorsoImuStatus::TooOld &&
          !(frame.validity & Frame::VALID_TORSO_IMU), "Missing secondary packets did not expire their original reception");
    std::cout << "PASS direct official DDS secondary -> NativeTransport -> SDK v4; no LowCmd writes\n"
              << "observed_receive_age_ns=" << observed_age << " observed_receive_skew_ns=" << observed_skew
              << " invalid_secondary_packets=" << transport.bad_torso_packets()
              << " generic_bad_packets=" << transport.bad_packets() << '\n';
    joints.CloseChannel(); secondary.CloseChannel();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
