#include "state_machine.hpp"
#include <cassert>
#include <cmath>
using namespace atlas::g1;
int main() {
    Joints target{}, kp{}, kd{};
    {
        StateMachine immediate(target, kp, kd);
        Snapshot x;
        x.l2 = true;
        x.b = true;
        immediate.start();
        auto out = immediate.step(x);
        assert(out.write && out.phase == Phase::damping && out.command.kd[0] == 10);
    }
    for (unsigned i = 0; i < 29; ++i) {
        target[i] = i * 0.1;
        kp[i] = i + 1;
        kd[i] = i + 0.5;
    }
    StateMachine machine(target, kp, kd);
    Snapshot s;
    for (unsigned i = 0; i < 29; ++i)
        s.q[i] = i * -0.01;
    assert(!machine.step(s).write);
    machine.start();
    // A held R2 during startup must not become the calibration edge.
    s.r2 = true;
    for (unsigned n = 1; n <= 1000; ++n) {
        auto o = machine.step(s);
        assert(o.write);
        for (unsigned i = 0; i < 29; ++i) {
            assert(std::abs(o.command.q[i] - (s.q[i] + (target[i] - s.q[i]) * n / 1000.0)) < 1e-12);
            assert(o.command.kp[i] == kp[i] && o.command.kd[i] == kd[i]);
        }
    }
    assert(machine.phase() == Phase::default_pose);
    s.q[3] = 1.234;
    auto latched = machine.step(s);
    assert(latched.phase == Phase::wait_r2_calibration && latched.command.q[3] == 1.234);
    s.q[3] = 2.345;
    assert(machine.step(s).command.q[3] == 1.234);
    assert(!machine.step(s).calibration);
    assert(machine.phase() == Phase::wait_r2_calibration);
    s.r2 = false;
    machine.step(s);
    s.r2 = true;
    auto calibration = machine.step(s);
    assert(calibration.calibration && calibration.phase == Phase::wait_r2_policy);
    assert(!machine.step(s).calibration && machine.phase() == Phase::wait_r2_policy);
    s.r2 = false;
    machine.step(s);
    s.r2 = true;
    machine.step(s);
    assert(machine.phase() == Phase::policy);
    Command command;
    command.sequence = 7;
    command.q.fill(0.91);
    command.kp.fill(4);
    machine.submit(command);
    for (unsigned i = 0; i < 800; ++i) {
        auto o = machine.step(s);
        assert(o.command.sequence == 7 && o.command.q[0] == 0.91);
    }
    s.l2 = true;
    s.b = true;
    auto damp = machine.step(s);
    assert(damp.phase == Phase::damping && damp.write && damp.command.kp[0] == 0 &&
           damp.command.kd[0] == 10);
    assert(machine.step(s).write);
    s.b = false;
    machine.step(s);
    s.b = true;
    auto stop = machine.step(s);
    assert(!stop.write && stop.phase == Phase::stopped);
}
