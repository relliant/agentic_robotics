// In-process, network-free check of the official generated types and LCM.
#include <lcm/lcm-cpp.hpp>
#include <robot_cmd_lcmt.hpp>
#include <robot_state_lcmt.hpp>
#include <rc_command_lcmt.hpp>
#include <cmath>
#include <cstdint>

struct Receiver {
    bool cmd = false, state = false, rc = false;
    void command(const lcm::ReceiveBuffer*, const std::string&, const robot_cmd_lcmt* m) {
        cmd = m->timestamp_us == 1234567890123LL && m->q_des[28] == 2.875;
    }
    void observation(const lcm::ReceiveBuffer*, const std::string&, const robot_state_lcmt* m) {
        state = m->timestamp_us == 1234567890124LL && m->q[28] == 1.25f && m->vBody[2] == -0.75f;
    }
    void remote(const lcm::ReceiveBuffer*, const std::string&, const rc_command_lcmt* m) {
        rc = m->right_lower_right_switch == 1;
    }
};
int main() {
    lcm::LCM lcm("memq://");
    if (!lcm.good()) return 1;
    Receiver r;
    lcm.subscribe("pd_plustau_targets", &Receiver::command, &r);
    lcm.subscribe("robot_state_data", &Receiver::observation, &r);
    lcm.subscribe("rc_command_data", &Receiver::remote, &r);
    robot_cmd_lcmt cmd{}; cmd.timestamp_us = 1234567890123LL; cmd.q_des[28] = 2.875;
    robot_state_lcmt state{}; state.timestamp_us = 1234567890124LL; state.q[28] = 1.25f; state.vBody[2] = -0.75f;
    rc_command_lcmt rc{}; rc.right_lower_right_switch = 1;
    if (lcm.publish("pd_plustau_targets", &cmd) || lcm.publish("robot_state_data", &state) || lcm.publish("rc_command_data", &rc)) return 2;
    for (int i = 0; i < 3; ++i) if (lcm.handleTimeout(100) <= 0) return 3;
    return (r.cmd && r.state && r.rc) ? 0 : 4;
}
