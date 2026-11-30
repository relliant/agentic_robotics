#include "unitree_io.hpp"
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace atlas::g1 {
namespace {
using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using Odom = unitree_go::msg::dds_::SportModeState_;
constexpr uint8_t machine_g1_29 = 5;

int64_t receipt_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// DDS serializes fields, not C++ padding. Compute the SDK CRC with the zero
// padding specified by its HG formats even if the subscriber reused a buffer.
void clear_padding(std::array<unsigned char, sizeof(LowState)> &bytes, const LowState &) {
    static_assert(sizeof(LowState) == 2092 && sizeof(unitree_hg::msg::dds_::MotorState_) == 56);
    std::fill_n(bytes.begin() + 10, 2, 0); // after mode_machine
    std::fill_n(bytes.begin() + 70, 2, 0); // after IMU temperature
    for (size_t i = 0; i < 35; ++i)
        std::fill_n(bytes.begin() + 73 + 56 * i, 3, 0);
}
void clear_padding(std::array<unsigned char, sizeof(LowCmd)> &bytes, const LowCmd &) {
    static_assert(sizeof(LowCmd) == 1004 && sizeof(unitree_hg::msg::dds_::MotorCmd_) == 28);
    std::fill_n(bytes.begin() + 2, 2, 0);
    for (size_t i = 0; i < 35; ++i)
        std::fill_n(bytes.begin() + 5 + 28 * i, 3, 0);
}

template <class Msg> uint32_t hg_crc(const Msg &msg) {
    std::array<unsigned char, sizeof(Msg)> packed;
    std::memcpy(packed.data(), &msg, sizeof(Msg));
    clear_padding(packed, msg);
    const auto *bytes = packed.data();
    uint32_t crc = 0xffffffffu;
    for (size_t offset = 0; offset < sizeof(Msg) - 4; offset += 4) {
        uint32_t word;
        std::memcpy(&word, bytes + offset, sizeof(word));
        crc ^= word;
        for (int i = 0; i < 32; ++i) {
            crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04c11db7u : crc << 1;
        }
    }
    return crc;
}

template <size_t N, class T> std::array<double, N> measured(const std::array<T, N> &src) {
    std::array<double, N> dst{};
    std::copy(src.begin(), src.end(), dst.begin());
    if (!std::all_of(dst.begin(), dst.end(), [](double v) { return std::isfinite(v); }))
        throw std::runtime_error("nonfinite Unitree measurement");
    return dst;
}

template <class T>
std::array<double, 4> orientation(const std::array<T, 4> &src, std::string_view topic,
                                  int64_t stamp, std::optional<uint32_t> tick = std::nullopt) {
    std::array<double, 4> quat{};
    std::copy(src.begin(), src.end(), quat.begin());
    double squared = 0;
    for (double v : quat)
        squared += v * v;
    if (std::isfinite(squared) && squared >= 1e-16)
        return quat;

    std::ostringstream message;
    message << (std::isfinite(squared) ? "empty" : "nonfinite") << " Unitree IMU quaternion"
            << " topic=" << topic << " receipt_monotonic_ns=" << stamp;
    if (tick.has_value())
        message << " tick=" << *tick;
    message << " quaternion_wxyz=[" << std::setprecision(std::numeric_limits<T>::max_digits10)
            << src[0] << ',' << src[1] << ',' << src[2] << ',' << src[3] << ']';
    throw std::runtime_error(message.str());
}

float motor_field(double value) {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
        throw std::runtime_error("nonfinite or unrepresentable G1 motor command");
    return static_cast<float>(value);
}

struct OdomSample {
    std::array<double, 3> position, velocity;
    std::array<double, 4> quaternion;
    int64_t stamp;
};

void check_rpc(int code, const char *operation) {
    if (code)
        throw std::runtime_error(std::string(operation) + " code " + std::to_string(code));
}
} // namespace

struct UnitreeIO::Impl {
    mutable std::mutex lock;
    std::optional<OdomSample> odom;
    std::optional<Snapshot> state;
    std::string fault;
    std::unique_ptr<unitree::robot::b2::MotionSwitcherClient> switcher;
    // Destroy subscriptions before their captured mutex and samples.
    unitree::robot::ChannelSubscriberPtr<LowState> low_sub;
    unitree::robot::ChannelSubscriberPtr<Odom> odom_sub;
    unitree::robot::ChannelPublisherPtr<LowCmd> publisher;

    void receive_odom(const Odom &msg, const std::string &topic) {
        const auto stamp = receipt_ns();
        try {
            OdomSample sample{measured(msg.position()), measured(msg.velocity()),
                              orientation(msg.imu_state().quaternion(), topic, stamp), stamp};
            std::lock_guard<std::mutex> guard(lock);
            odom = sample;
        } catch (const std::exception &e) {
            std::lock_guard<std::mutex> guard(lock);
            if (fault.empty())
                fault = e.what();
        }
    }

    void receive_low(const LowState &msg) {
        const auto stamp = receipt_ns();
        try {
            if (msg.mode_machine() != machine_g1_29 || msg.crc() != hg_crc(msg))
                throw std::runtime_error("LowState CRC or G1 machine mismatch");
            Snapshot next;
            next.tick = msg.tick();
            next.monotonic_ns = stamp;
            next.quaternion = orientation(msg.imu_state().quaternion(), "rt/lowstate", stamp, next.tick);
            next.gyro = measured(msg.imu_state().gyroscope());
            next.acceleration = measured(msg.imu_state().accelerometer());
            next.rpy = measured(msg.imu_state().rpy());
            for (size_t i = 0; i < kMotors; ++i) {
                const auto &m = msg.motor_state()[i];
                if (!std::isfinite(m.q()) || !std::isfinite(m.dq()) || !std::isfinite(m.tau_est()))
                    throw std::runtime_error("nonfinite G1 motor state");
                next.q[i] = m.q();
                next.dq[i] = m.dq();
                next.tau[i] = m.tau_est();
            }
            // xRockerBtnDataStruct has two header bytes followed by the 16 button bits.
            const auto &buttons = msg.wireless_remote();
            next.r2 = (buttons[2] & (1u << 4)) != 0;
            next.l2 = (buttons[2] & (1u << 5)) != 0;
            next.b = (buttons[3] & (1u << 1)) != 0;
            std::lock_guard<std::mutex> guard(lock);
            if (!odom)
                return;
            if (state) {
                uint32_t advance = next.tick - state->tick;
                if (advance == 0 || advance >= 0x80000000u)
                    return;
            }
            next.odom_position = odom->position;
            next.odom_velocity = odom->velocity;
            next.odom_quaternion = odom->quaternion;
            next.odom_monotonic_ns = odom->stamp;
            state = next;
        } catch (const std::exception &e) {
            std::lock_guard<std::mutex> guard(lock);
            if (fault.empty())
                fault = e.what();
        }
    }
};

UnitreeIO::UnitreeIO(const std::string &interface, int domain, const std::string &odom_topic)
    : io_(std::make_unique<Impl>()) {
    if (domain < 0 || interface.empty() || odom_topic.empty())
        throw std::invalid_argument("invalid DDS settings");
    unitree::robot::ChannelFactory::Instance()->Init(domain, interface);
    io_->odom_sub = std::make_shared<unitree::robot::ChannelSubscriber<Odom>>(odom_topic);
    io_->odom_sub->InitChannel(
        [p = io_.get(), odom_topic](const void *m) {
            p->receive_odom(*static_cast<const Odom *>(m), odom_topic);
        }, 1);
    io_->low_sub = std::make_shared<unitree::robot::ChannelSubscriber<LowState>>("rt/lowstate");
    io_->low_sub->InitChannel(
        [p = io_.get()](const void *m) { p->receive_low(*static_cast<const LowState *>(m)); }, 1);
}

UnitreeIO::~UnitreeIO() = default;

std::optional<Snapshot> UnitreeIO::latest() const {
    std::lock_guard<std::mutex> guard(io_->lock);
    if (!io_->fault.empty())
        throw std::runtime_error(io_->fault);
    return io_->state;
}

std::string UnitreeIO::check_mode() {
    if (!io_->switcher) {
        io_->switcher = std::make_unique<unitree::robot::b2::MotionSwitcherClient>();
        io_->switcher->SetTimeout(5.0f);
        io_->switcher->Init();
    }
    std::string form, name;
    check_rpc(io_->switcher->CheckMode(form, name), "CheckMode");
    return name;
}

void UnitreeIO::release_mode() {
    if (!io_->switcher || !latest())
        throw std::logic_error("release before mode query or usable state");
    check_rpc(io_->switcher->ReleaseMode(), "ReleaseMode");
}

void UnitreeIO::open_writer() {
    if (io_->publisher || !latest())
        throw std::logic_error("unexpected command channel initialization");
    io_->publisher = std::make_shared<unitree::robot::ChannelPublisher<LowCmd>>("rt/lowcmd");
    io_->publisher->InitChannel();
}

bool UnitreeIO::write(const Command &command) {
    if (!io_->publisher)
        throw std::logic_error("body writer is not armed");
    LowCmd msg{};
    msg.mode_pr(0);
    msg.mode_machine(machine_g1_29);
    for (size_t i = 0; i < kMotors; ++i) {
        auto &motor = msg.motor_cmd()[i];
        if (command.kp[i] < 0 || command.kd[i] < 0)
            throw std::runtime_error("negative G1 motor gain");
        motor.mode(1);
        motor.q(motor_field(command.q[i]));
        motor.dq(motor_field(command.dq[i]));
        motor.tau(motor_field(command.tau[i]));
        motor.kp(motor_field(command.kp[i]));
        motor.kd(motor_field(command.kd[i]));
    }
    msg.crc(hg_crc(msg));
    std::lock_guard<std::mutex> guard(io_->lock);
    if (!io_->fault.empty())
        throw std::runtime_error(io_->fault);
    return io_->publisher->Write(msg);
}
} // namespace atlas::g1
