#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

// Independent of the DDS implementation: all state transitions and output
// selection are made by the one owner of this object.
namespace atlas::g1 {
constexpr std::size_t kMotors = 29;
using Joints = std::array<double, kMotors>;
struct Snapshot {
    std::uint32_t tick = 0;
    std::int64_t monotonic_ns = 0;
    std::int64_t odom_monotonic_ns = 0;
    Joints q{}, dq{}, tau{};
    std::array<double, 4> quaternion{1, 0, 0, 0}, odom_quaternion{1, 0, 0, 0};
    std::array<double, 3> gyro{}, acceleration{}, rpy{}, odom_position{}, odom_velocity{};
    bool r2 = false, l2 = false, b = false;
};
struct Command {
    Joints q{}, dq{}, tau{}, kp{}, kd{};
    std::int64_t sequence = 0;
};
enum class Phase {
    handoff,
    default_pose,
    wait_r2_calibration,
    wait_r2_policy,
    policy,
    damping,
    stopped
};
struct Output {
    Command command;
    Phase phase;
    bool write = false;
    bool calibration = false;
    Snapshot calibration_state{};
};

class StateMachine {
  public:
    StateMachine(Joints target, Joints kp, Joints kd) : target_(target), kp_(kp), kd_(kd) {}
    Phase phase() const { return phase_; }
    void start() {
        if (phase_ == Phase::handoff)
            phase_ = Phase::default_pose;
    }
    void stop() { phase_ = Phase::stopped; }
    void submit(const Command &cmd) {
        if (phase_ == Phase::policy && cmd.sequence > 0 && finite(cmd))
            pending_ = cmd;
    }
    Output step(const Snapshot &state) {
        Output out{};
        out.phase = phase_;
        if (phase_ == Phase::handoff || phase_ == Phase::stopped)
            return out;
        const bool combo = state.l2 && state.b;
        const bool combo_edge = combo && !last_combo_;
        const bool r2_edge = state.r2 && !last_r2_;
        last_combo_ = combo;
        last_r2_ = state.r2;
        if (combo_edge) {
            if (phase_ == Phase::damping) {
                phase_ = Phase::stopped;
                out.phase = phase_;
                return out;
            }
            phase_ = Phase::damping;
        }
        if (phase_ == Phase::default_pose && default_steps_ == 1000) {
            // Upstream latches the next measured state after the final blend write.
            held_.q = state.q;
            held_.kp = kp_;
            held_.kd = kd_;
            phase_ = Phase::wait_r2_calibration;
            out.command = held_;
        } else if (phase_ == Phase::default_pose) {
            // Upstream increments by one nominal 5ms period each write, using
            // the most recent measured q for every interpolation point.
            const double ratio = (++default_steps_) / 1000.0;
            for (std::size_t i = 0; i < kMotors; ++i) {
                out.command.q[i] = state.q[i] + (target_[i] - state.q[i]) * ratio;
                out.command.kp[i] = kp_[i];
                out.command.kd[i] = kd_[i];
            }
        } else if (phase_ == Phase::damping) {
            out.command.kd.fill(10.0);
        } else {
            if (phase_ == Phase::wait_r2_calibration && r2_edge) {
                out.calibration = true;
                out.calibration_state = state;
                phase_ = Phase::wait_r2_policy;
            } else if (phase_ == Phase::wait_r2_policy && r2_edge) {
                phase_ = Phase::policy;
            }
            if (phase_ == Phase::policy && pending_) {
                held_ = *pending_;
                pending_.reset();
            }
            out.command = held_;
        }
        out.write = true;
        out.phase = phase_;
        return out;
    }

  private:
    static bool finite(const Command &c) {
        for (std::size_t i = 0; i < kMotors; ++i)
            if (!std::isfinite(c.q[i]) || !std::isfinite(c.dq[i]) || !std::isfinite(c.tau[i]) ||
                !std::isfinite(c.kp[i]) || !std::isfinite(c.kd[i]))
                return false;
        return true;
    }
    Phase phase_ = Phase::handoff;
    Joints target_, kp_, kd_;
    Command held_{};
    std::optional<Command> pending_;
    unsigned default_steps_ = 0;
    bool last_r2_ = false, last_combo_ = false;
};
} // namespace atlas::g1
