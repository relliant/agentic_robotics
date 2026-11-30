#include "state_machine.hpp"
#ifndef ATLAS_SIM_ONLY
#include "unitree_io.hpp"
#endif
#include ATLAS_G1_HEADER
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <future>
#include <iomanip>
#include <iostream>
#include <lcm/lcm-cpp.hpp>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <poll.h>
#include <rc_command_lcmt.hpp>
#include <robot_cmd_lcmt.hpp>
#include <robot_state_lcmt.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace atlas::g1;
using Clock = std::chrono::steady_clock;
static int64_t mono() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch())
        .count();
}
static int64_t wall_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

using Json = nlohmann::json;
static std::string quote(const std::string &value) { return Json(value).dump(); }
template <class T> static std::string arr(const T &values) { return Json(values).dump(); }
static std::string phase_name(Phase p) {
    switch (p) {
    case Phase::handoff:
        return "handoff";
    case Phase::default_pose:
        return "default_pose";
    case Phase::wait_r2_calibration:
        return "wait_r2_calibration";
    case Phase::wait_r2_policy:
        return "wait_r2_policy";
    case Phase::policy:
        return "policy";
    case Phase::damping:
        return "damping";
    case Phase::stopped:
        return "stopped";
    }
    return "stopped";
}
static std::string full_state(const Snapshot &s) {
    return "{\"tick\":" + std::to_string(s.tick) +
           ",\"monotonic_ns\":" + std::to_string(s.monotonic_ns) +
           ",\"odom_monotonic_ns\":" + std::to_string(s.odom_monotonic_ns) + ",\"q\":" + arr(s.q) +
           ",\"dq\":" + arr(s.dq) + ",\"quaternion\":" + arr(s.quaternion) +
           ",\"gyro\":" + arr(s.gyro) + ",\"odom_position\":" + arr(s.odom_position) +
           ",\"odom_velocity\":" + arr(s.odom_velocity) +
           ",\"odom_quaternion\":" + arr(s.odom_quaternion) + "}";
}
static bool send_packet(int fd, const std::string &s) {
    return ::send(fd, s.data(), s.size(), MSG_DONTWAIT | MSG_NOSIGNAL) ==
           static_cast<ssize_t>(s.size());
}

class Backend {
  public:
    virtual ~Backend() = default;
    virtual std::optional<Snapshot> latest() = 0;
    virtual std::string check_mode() = 0;
    virtual void release_mode() = 0;
    virtual void open_writer() = 0;
    virtual bool write(const Command &) = 0;
    virtual void fixture(const Json &) {
        throw std::runtime_error("sim control unavailable on unitree backend");
    }
};
class Sim final : public Backend {
    Snapshot s_{};
    std::string mode_ = "empty";
    bool fail_write_ = false, auto_tick_ = true;
    bool writer_ = false;
    unsigned check_delay_ms_ = 0, release_delay_ms_ = 0;
    std::mutex mutex_;

  public:
    Sim() { s_.odom_position[2] = 0.76; }
    std::optional<Snapshot> latest() override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!s_.odom_monotonic_ns)
            s_.odom_monotonic_ns = mono();
        if (auto_tick_) {
            ++s_.tick;
            s_.monotonic_ns = mono();
        }
        return s_;
    }
    std::string check_mode() override {
        unsigned delay;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            delay = check_delay_ms_;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        std::lock_guard<std::mutex> lock(mutex_);
        if (mode_ == "fail_check")
            throw std::runtime_error("simulated CheckMode failure");
        return mode_ == "empty" ? "" : "active";
    }
    void release_mode() override {
        unsigned delay;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            delay = release_delay_ms_;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        std::lock_guard<std::mutex> lock(mutex_);
        if (mode_ == "fail_release")
            throw std::runtime_error("simulated ReleaseMode failure");
        if (mode_ != "stuck")
            mode_ = "empty";
    }
    void open_writer() override {
        std::lock_guard<std::mutex> lock(mutex_);
        writer_ = true;
    }
    bool write(const Command &) override {
        std::lock_guard<std::mutex> lock(mutex_);
        return writer_ && !fail_write_;
    }
    void fixture(const Json &m) override {
        std::lock_guard<std::mutex> lock(mutex_);
        auto boolean = [&](const char *key, bool &value) {
            if (m.contains(key))
                value = m.at(key).get<bool>();
        };
        auto vector = [&](const char *key, auto &value) {
            if (!m.contains(key))
                return;
            const auto &array = m.at(key);
            if (!array.is_array() || array.size() != value.size())
                throw std::runtime_error("invalid fixture vector");
            array.get_to(value);
        };
        boolean("r2", s_.r2);
        boolean("l2", s_.l2);
        boolean("b", s_.b);
        boolean("write_fail", fail_write_);
        boolean("auto_tick", auto_tick_);
        auto delay = [&](const char *key, unsigned &value) {
            if (!m.contains(key))
                return;
            const auto &v = m.at(key);
            if (!v.is_number_unsigned() || v.get<uint64_t>() > UINT32_MAX)
                throw std::runtime_error("invalid simulated RPC delay");
            value = v.get<unsigned>();
        };
        delay("check_delay_ms", check_delay_ms_);
        delay("release_delay_ms", release_delay_ms_);
        if (m.count("odom_position") || m.count("odom_velocity") || m.count("odom_quaternion"))
            s_.odom_monotonic_ns = mono();
        vector("q", s_.q);
        vector("dq", s_.dq);
        vector("tau", s_.tau);
        vector("quaternion", s_.quaternion);
        vector("gyro", s_.gyro);
        vector("odom_position", s_.odom_position);
        vector("odom_velocity", s_.odom_velocity);
        vector("odom_quaternion", s_.odom_quaternion);
        if (m.contains("tick")) {
            const auto &tick = m.at("tick");
            if (!tick.is_number_unsigned() || tick.get<uint64_t>() > UINT32_MAX)
                throw std::runtime_error("invalid tick");
            s_.tick = tick.get<uint32_t>();
            s_.monotonic_ns = mono();
        }
        if (m.contains("mode"))
            mode_ = m.at("mode").get<std::string>();
        if (!s_.monotonic_ns)
            s_.monotonic_ns = mono();
    }
};
#ifndef ATLAS_SIM_ONLY
class Real final : public Backend {
    UnitreeIO io_;

  public:
    Real(const std::string &iface, int domain, const std::string &odom)
        : io_(iface, domain, odom) {}
    std::optional<Snapshot> latest() override { return io_.latest(); }
    std::string check_mode() override { return io_.check_mode(); }
    void release_mode() override { io_.release_mode(); }
    void open_writer() override { io_.open_writer(); }
    bool write(const Command &c) override { return io_.write(c); }
};
#endif
static bool same_cmd(const Command &a, const Command &b) {
    return a.sequence == b.sequence && a.q == b.q && a.dq == b.dq && a.tau == b.tau &&
           a.kp == b.kp && a.kd == b.kd;
}
enum class SimLog { off, control, stdout_stream };
class Bridge {
    int fd_, lifetime_fd_;
    lcm::LCM lcm_;
    std::unique_ptr<Backend> io_;
    StateMachine machine_;
    SimLog log_;
    bool armed_ = false, ended_ = false, have_tick_ = false;
    uint32_t last_tick_ = 0, handoff_tick_ = 0;
    int64_t snapshot_id_ = 0, last_seq_ = 0, ack_seq_ = 0, ack_time_ = 0;
    double ack_ms_ = 0;
    Command last_command_{}, written_command_{};
    Phase sent_phase_ = Phase::stopped;
    enum class Handoff { idle, checking, releasing, rechecking, retry_wait, waiting_fresh, done };
    Handoff handoff_ = Handoff::idle;
    std::future<std::string> job_;
    int64_t release_done_ns_ = 0, first_write_ns_ = 0, last_write_ns_ = 0, next_check_ns_ = 0,
            last_status_ns_ = 0;
    uint64_t writes_ = 0, policy_writes_ = 0, damping_writes_ = 0, write_failures_ = 0;
    double last_interval_ms_ = 0, max_interval_ms_ = 0, last_write_ms_ = 0;
    unsigned rechecks_ = 0;
    std::optional<std::string> previous_mode_, active_mode_;
    bool release_attempted_ = false;
    void required(const std::string &s) {
        if (!send_packet(fd_, s))
            throw std::runtime_error("control channel unavailable or full");
    }
    const char *handoff_state() const {
        switch (handoff_) {
        case Handoff::idle:
            return armed_ ? "checking" : "idle";
        case Handoff::checking:
            return "checking";
        case Handoff::releasing:
            return "releasing";
        case Handoff::rechecking:
        case Handoff::retry_wait:
        case Handoff::waiting_fresh:
            return "verifying";
        case Handoff::done:
            return "ready";
        }
        return "idle";
    }
    void status(Phase p, bool force = false) {
        if (force || p != sent_phase_) {
            Json msg = {
                {"type", "status"},
                {"phase", phase_name(p)},
                {"previous_mode", previous_mode_ ? Json(*previous_mode_) : Json(nullptr)},
                {"active_mode", active_mode_ ? Json(*active_mode_) : Json(nullptr)},
                {"released", release_done_ns_ != 0},
                {"release_attempted", release_attempted_},
                {"handoff_state", handoff_state()},
                {"write_ms", writes_ ? Json(last_write_ms_) : Json(nullptr)},
                {"write_count", writes_},
                {"written_q", writes_ ? Json(written_command_.q) : Json(nullptr)},
                {"write_monotonic_ns", writes_ ? Json(last_write_ns_) : Json(nullptr)},
                {"policy_write_count", policy_writes_},
                {"damping_write_count", damping_writes_},
                {"write_failure_count", write_failures_},
                {"last_interval_ms", last_interval_ms_},
                {"max_interval_ms", max_interval_ms_},
                {"release_to_first_write_ms", first_write_ns_ && release_done_ns_
                                                  ? Json((first_write_ns_ - release_done_ns_) / 1e6)
                                                  : Json(nullptr)}};
            if (sent_phase_ != p || p == Phase::handoff)
                required(msg.dump());
            else
                send_packet(fd_, msg.dump()); // Periodic counters may be coalesced.
            sent_phase_ = p;
            last_status_ns_ = mono();
        }
    }
    void launch_check(Handoff h) {
        handoff_ = h;
        job_ = std::async(std::launch::async, [this] { return io_->check_mode(); });
    }
    void run_handoff(const Snapshot &s) {
        if (!armed_ || handoff_ == Handoff::done)
            return;
        if (handoff_ == Handoff::idle) {
            launch_check(Handoff::checking);
            return;
        }
        if (handoff_ == Handoff::retry_wait) {
            if (mono() >= next_check_ns_)
                launch_check(Handoff::rechecking);
            return;
        }
        if (handoff_ == Handoff::waiting_fresh) {
            if (s.tick == handoff_tick_)
                return;
            io_->open_writer();
            machine_.start();
            handoff_ = Handoff::done;
            status(machine_.phase());
            return;
        }
        if (job_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
            return;
        auto value = job_.get();
        if (handoff_ == Handoff::checking) {
            previous_mode_ = active_mode_ = value;
            status(Phase::handoff, true);
            if (value.empty()) {
                handoff_tick_ = s.tick;
                handoff_ = Handoff::waiting_fresh;
            } else {
                release_attempted_ = true;
                handoff_ = Handoff::releasing;
                status(Phase::handoff, true);
                job_ = std::async(std::launch::async, [this] {
                    io_->release_mode();
                    return std::string();
                });
            }
        } else if (handoff_ == Handoff::releasing) {
            release_done_ns_ = mono();
            launch_check(Handoff::rechecking);
            status(Phase::handoff, true);
        } else if (handoff_ == Handoff::rechecking) {
            active_mode_ = value;
            status(Phase::handoff, true);
            ++rechecks_;
            if (!value.empty()) {
                if (rechecks_ >= 5)
                    throw std::runtime_error("motion service remains active after release");
                next_check_ns_ = mono() + 1000000000;
                handoff_ = Handoff::retry_wait;
                return;
            }
            handoff_tick_ = s.tick;
            handoff_ = Handoff::waiting_fresh;
        }
    }
    void command(const lcm::ReceiveBuffer *, const std::string &, const robot_cmd_lcmt *m) {
        if (machine_.phase() != Phase::policy || m->timestamp_us <= 0)
            return;
        Command c{};
        c.sequence = m->timestamp_us;
        for (size_t i = 0; i < kMotors; ++i) {
            c.q[i] = m->q_des[i];
            c.dq[i] = m->qd_des[i];
            c.tau[i] = m->tau_ff[i];
            c.kp[i] = m->kp[i];
            c.kd[i] = m->kd[i];
            if (!std::isfinite(c.q[i]) || !std::isfinite(c.dq[i]) || !std::isfinite(c.tau[i]) ||
                !std::isfinite(c.kp[i]) || !std::isfinite(c.kd[i]) || c.kp[i] < 0 || c.kd[i] < 0)
                return;
        }
        if (c.sequence < last_seq_)
            return;
        if (c.sequence == last_seq_) {
            if (!same_cmd(c, last_command_))
                throw std::runtime_error("conflicting duplicate command sequence");
            if (ack_seq_ == c.sequence)
                required("{\"type\":\"receipt\",\"seq\":" + std::to_string(ack_seq_) +
                         ",\"monotonic_ns\":" + std::to_string(ack_time_) +
                         ",\"write_ms\":" + std::to_string(ack_ms_) + "}");
            return;
        }
        last_seq_ = c.sequence;
        last_command_ = c;
        machine_.submit(c);
        required("{\"type\":\"received\",\"seq\":" + std::to_string(c.sequence) +
                 ",\"monotonic_ns\":" + std::to_string(mono()) + "}");
    }
    void publish_state(const Snapshot &s) {
        snapshot_id_ = std::max(wall_us(), snapshot_id_ + 1);
        robot_state_lcmt msg{};
        msg.timestamp_us = snapshot_id_;
        for (size_t i = 0; i < 29; ++i) {
            msg.q[i] = s.q[i];
            msg.qd[i] = s.dq[i];
            msg.tau_est[i] = s.tau[i];
        }
        for (size_t i = 0; i < 4; ++i)
            msg.quat[i] = s.quaternion[i];
        for (size_t i = 0; i < 3; ++i) {
            msg.rpy[i] = s.rpy[i];
            msg.aBody[i] = s.acceleration[i];
            msg.omegaBody[i] = s.gyro[i];
            msg.p[i] = s.odom_position[i];
            msg.vBody[i] = s.odom_velocity[i];
        }
        rc_command_lcmt rc{};
        rc.right_lower_right_switch = s.r2;
        rc.left_lower_left_switch = s.l2;
        std::string meta = "{\"type\":\"state\",\"snapshot_id\":" + std::to_string(snapshot_id_) +
                           ",\"tick\":" + std::to_string(s.tick) +
                           ",\"monotonic_ns\":" + std::to_string(s.monotonic_ns) +
                           ",\"odom_monotonic_ns\":" + std::to_string(s.odom_monotonic_ns) +
                           ",\"odom_position\":" + arr(s.odom_position) +
                           ",\"odom_velocity\":" + arr(s.odom_velocity) +
                           ",\"odom_quaternion\":" + arr(s.odom_quaternion) + "}";
        if (send_packet(fd_, meta)) {
            if (lcm_.publish("robot_state_data", &msg) || lcm_.publish("rc_command_data", &rc))
                throw std::runtime_error("LCM state publish failed");
        }
    }
    void input() {
        if (lifetime_fd_ >= 0) {
            pollfd p{lifetime_fd_, POLLIN | POLLHUP | POLLERR, 0};
            if (poll(&p, 1, 0) < 0 && errno != EINTR)
                throw std::runtime_error("lifetime poll failed");
            if (p.revents & (POLLHUP | POLLERR | POLLNVAL)) {
                ended_ = true;
                return;
            }
            if (p.revents & POLLIN) {
                char c;
                auto n = read(lifetime_fd_, &c, 1);
                if (n <= 0) {
                    ended_ = true;
                    return;
                }
            }
        }
        char buf[65536];
        for (;;) {
            ssize_t n = recv(fd_, buf, sizeof(buf), MSG_DONTWAIT);
            if (n == 0) {
                ended_ = true;
                return;
            }
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    return;
                if (errno == EINTR)
                    continue;
                throw std::runtime_error("control socket read failed");
            }
            if (n == sizeof(buf))
                throw std::runtime_error("oversized control packet");
            auto obj = Json::parse(buf, buf + n);
            auto type = obj.at("type").get<std::string>();
            if (type == "stop") {
                ended_ = true;
                return;
            } else if (type == "arm") {
                if (armed_)
                    throw std::runtime_error("duplicate arm");
                armed_ = true;
                status(Phase::handoff);
            } else if (type == "sim")
                io_->fixture(obj);
            else
                throw std::runtime_error("unknown control type");
        }
    }

    void write_output(const Output &out) {
        auto start = mono();
        bool success = false;
        try {
            success = io_->write(out.command);
        } catch (...) {
            ++write_failures_;
            status(out.phase, true);
            throw;
        }
        if (!success) {
            ++write_failures_;
            status(out.phase, true);
            throw std::runtime_error(out.phase == Phase::damping ? "damping write failed"
                                                                 : "DDS write failed");
        }
        auto end = mono();
        last_write_ms_ = (end - start) / 1e6;
        if (!first_write_ns_)
            first_write_ns_ = end;
        if (last_write_ns_) {
            last_interval_ms_ = (end - last_write_ns_) / 1e6;
            max_interval_ms_ = std::max(max_interval_ms_, last_interval_ms_);
        }
        last_write_ns_ = end;
        written_command_ = out.command;
        ++writes_;
        if (out.phase == Phase::damping)
            ++damping_writes_;
        if (out.command.sequence > 0)
            ++policy_writes_;
        if (writes_ == 1 || (out.phase == Phase::damping && damping_writes_ == 1) ||
            end - last_status_ns_ >= 1000000000)
            status(out.phase, true);
        if (log_ != SimLog::off) {
            const std::string record = "{\"type\":\"sim_write\",\"seq\":" + std::to_string(out.command.sequence) +
                     ",\"monotonic_ns\":" + std::to_string(end) + ",\"q\":" + arr(out.command.q) +
                     ",\"dq\":" + arr(out.command.dq) + ",\"tau\":" + arr(out.command.tau) +
                     ",\"kp\":" + arr(out.command.kp) + ",\"kd\":" + arr(out.command.kd) + "}";
            if (log_ == SimLog::control)
                required(record);
            else if (!(std::cout << record << std::endl))
                throw std::runtime_error("simulator trace write failed");
        }
        if (out.command.sequence > 0 && out.command.sequence != ack_seq_) {
            ack_seq_ = out.command.sequence;
            ack_time_ = end;
            ack_ms_ = (end - start) / 1e6;
            required("{\"type\":\"receipt\",\"seq\":" + std::to_string(ack_seq_) +
                     ",\"monotonic_ns\":" + std::to_string(ack_time_) +
                     ",\"write_ms\":" + std::to_string(ack_ms_) + "}");
        }
    }
    void tick() {
        auto state = io_->latest();
        if (!state)
            return;
        auto &s = *state;
        if (!s.monotonic_ns)
            return;
        if (!have_tick_ || s.tick != last_tick_) {
            publish_state(s);
            last_tick_ = s.tick;
            have_tick_ = true;
        }
        if (armed_ && handoff_ != Handoff::done && s.odom_position[2] <= 0.30)
            throw std::runtime_error("G1 pelvis at or below fall height during handoff");
        run_handoff(s);
        if (handoff_ != Handoff::done)
            return;
        auto out = machine_.step(s);
        if (out.phase != Phase::damping && out.write && s.odom_position[2] <= 0.30)
            throw std::runtime_error("G1 pelvis at or below fall height");
        if (out.calibration)
            required("{\"type\":\"calibration\",\"state\":" + full_state(out.calibration_state) +
                     "}");
        status(out.phase);
        if (!out.write) {
            ended_ = true;
            return;
        }
        write_output(out);
    }
    static Joints motor_values(const std::array<float, kMotors> &values) {
        Joints result;
        std::copy(values.begin(), values.end(), result.begin());
        return result;
    }

  public:
    Bridge(int fd, int lifetime_fd, const std::string &url, std::unique_ptr<Backend> io, SimLog log)
        : fd_(fd), lifetime_fd_(lifetime_fd), lcm_(url), io_(std::move(io)),
          machine_(motor_values(default_joint_position), motor_values(Kp), motor_values(Kd)),
          log_(log) {
        if (!lcm_.good())
            throw std::runtime_error("LCM initialization failed");
        lcm_.subscribe("pd_plustau_targets", &Bridge::command, this);
    }
    int run() try {
        auto next = Clock::now();
        while (!ended_) {
            input();
            if (ended_)
                break;
            for (int i = 0; i < 64; ++i) {
                int handled = lcm_.handleTimeout(0);
                if (handled < 0)
                    throw std::runtime_error("LCM command receive failed");
                if (!handled)
                    break;
            }
            auto now = Clock::now();
            if (now < next) {
                std::this_thread::sleep_for(std::min(
                    next - now,
                    std::chrono::duration_cast<Clock::duration>(std::chrono::milliseconds(1))));
                continue;
            }
            next = now + std::chrono::milliseconds(5);
            tick();
        }
        // A blocked SDK RPC must not keep the child alive after its owner exits.
        if (job_.valid() &&
            job_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
            ::_exit(0);
        return 0;
    } catch (const std::exception &error) {
        if (job_.valid() &&
            job_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
            send_packet(fd_, Json{{"type", "fault"}, {"error", error.what()}}.dump());
            ::_exit(1);
        }
        throw;
    }
};
int main(int argc, char **argv) {
    int fd = -1, domain = 0;
    std::string url, backend, iface, odom = "rt/odommodestate";
    SimLog log = SimLog::off;
    try {
        for (int i = 1; i < argc; ++i) {
            std::string k = argv[i];
            if (k == "--sim-write-log" || k == "--sim-write-stdout") {
                log = k == "--sim-write-log" ? SimLog::control : SimLog::stdout_stream;
                continue;
            }
            if (i + 1 >= argc)
                throw std::runtime_error("missing argument value");
            std::string v = argv[++i];
            if (k == "--control-fd")
                fd = std::stoi(v);
            else if (k == "--lcm-url")
                url = v;
            else if (k == "--backend")
                backend = v;
            else if (k == "--interface")
                iface = v;
            else if (k == "--domain-id")
                domain = std::stoi(v);
            else if (k == "--odom-topic")
                odom = v;
            else
                throw std::runtime_error("unknown argument");
        }
        if (fd < 0 || url.empty() || iface.empty() || odom.empty())
            throw std::runtime_error("missing required arguments");
#ifdef ATLAS_SIM_ONLY
        if (backend != "sim")
            throw std::runtime_error("unsupported backend");
#endif
        int lifetime = -1;
        for (const char *name : {"ATLAS_G1_LIFETIME_FD", "ATLAS_G1_OWNER_LOCK_FD"}) {
            const char *value = std::getenv(name);
            if (!value && backend == "unitree")
                throw std::runtime_error("Unitree backend requires an active ATLAS owner");
            if (value) {
                int inherited = std::stoi(value);
                if (inherited < 0 || fcntl(inherited, F_SETFD, FD_CLOEXEC) < 0)
                    throw std::runtime_error("invalid inherited owner descriptor");
                if (std::string(name) == "ATLAS_G1_LIFETIME_FD")
                    lifetime = inherited;
            }
        }
        if (fcntl(fd, F_SETFD, FD_CLOEXEC) < 0)
            throw std::runtime_error("invalid control descriptor");
        std::unique_ptr<Backend> io;
        if (backend == "sim")
            io = std::make_unique<Sim>();
#ifndef ATLAS_SIM_ONLY
        else if (backend == "unitree") {
            if (log != SimLog::off)
                throw std::runtime_error("sim write log is unavailable on unitree");
            io = std::make_unique<Real>(iface, domain, odom);
        }
#endif
        else
            throw std::runtime_error("unsupported backend");
        Bridge bridge(fd, lifetime, url, std::move(io), log);
        return bridge.run();
    } catch (const std::exception &e) {
        if (fd >= 0)
            send_packet(fd, "{\"type\":\"fault\",\"error\":" + quote(e.what()) + "}");
        std::cerr << e.what() << '\n';
        return 1;
    }
}
