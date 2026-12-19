#include <anakin_env/authority.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

namespace anakin::env {
FsmQuery make_sdk_fsm_query() {
  return [client = std::shared_ptr<unitree::robot::g1::LocoClient>()](float seconds) mutable -> std::optional<int> {
    if (!client) {
      auto next = std::make_shared<unitree::robot::g1::LocoClient>();
      next->SetTimeout(seconds);
      next->Init();
      client = std::move(next);
    }
    client->SetTimeout(seconds);
    int id = -1;
    if (client->GetFsmId(id) != 0 || id < 0) return std::nullopt;
    return id;
  };
}
std::unique_ptr<MotionSwitcherApi> make_sdk_motion_switcher() {
  // Constructing this adapter creates no SDK client/channel; initialize is lazy.
  return std::make_unique<MotionClientAdapter<unitree::robot::b2::MotionSwitcherClient>>();
}
}  // namespace anakin::env
