// Offline compile/link probe only. It never initializes DDS or opens LCM.
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <lcm/lcm-cpp.hpp>
#include <cstdlib>
int main() {
    // Keep references in the executable so the linker checks the SDK and LCM
    // symbols, but never execute them during the offline probe.
    if (std::getenv("ATLAS_NEVER_INITIALIZE_TRANSPORT")) {
        unitree::robot::b2::MotionSwitcherClient client;
        lcm::LCM bus("memq://");
        return bus.good() ? 2 : 3;
    }
    unitree_hg::msg::dds_::LowCmd_ cmd{};
    unitree_hg::msg::dds_::LowState_ state{};
    unitree_go::msg::dds_::SportModeState_ odom{};
    return cmd.mode_pr() + state.mode_machine() + static_cast<int>(odom.position()[0]);
}
