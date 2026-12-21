#include "fake_robot.h"

#include <algorithm>
#include <chrono>

#include "config.h"

namespace aliengo {

namespace {

constexpr LegArray kInertia = {0.03, 0.05, 0.03};        // [kg m^2], reflected rotor included
constexpr LegArray kFriction = {0.3, 0.3, 0.3};          // viscous [N m s/rad]
constexpr LegArray kPeakTorque = {35.278, 35.278, 44.4}; // [N m], pace-mjlab PEAK_TORQUE
constexpr int kSubsteps = 4;

} // namespace

FakeRobot::FakeRobot() { state_.q = mirrored_legs({-0.2, 1.0, -2.2}); }

FakeRobot::~FakeRobot() { stop(); }

void FakeRobot::start(std::function<void()> tick) {
    running_ = true;
    thread_ = std::thread([this, tick = std::move(tick)] {
        auto next = std::chrono::steady_clock::now();
        const auto period =
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(kDt));
        while (running_) {
            tick();
            next += period;
            std::this_thread::sleep_until(next);
        }
    });
}

void FakeRobot::stop() {
    running_ = false;
    if (thread_.joinable()) {
        thread_.join();
    }
}

bool FakeRobot::read(RobotState &state) {
    state = state_;
    ++received_;
    return true;
}

void FakeRobot::write(const RobotCommand &command) {
    step(command);
    ++sent_;
}

void FakeRobot::step(const RobotCommand &command) {
    const double h = kDt / kSubsteps;
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        const std::size_t type = joint_type(j);
        double &q = state_.q[j];
        double &dq = state_.dq[j];
        for (int s = 0; s < kSubsteps; ++s) {
            double tau = 0.0;
            if (command.mode == CommandMode::Position) {
                tau = command.kp[j] * (command.q[j] - q) + command.kd[j] * (command.dq[j] - dq) + command.tau[j];
            } else if (command.mode == CommandMode::Damping) {
                tau = -command.kd[j] * dq;
            }
            tau = std::clamp(tau, -kPeakTorque[type], kPeakTorque[type]);
            state_.tau[j] = tau;
            dq += h * (tau - kFriction[type] * dq) / kInertia[type];
            q += h * dq;
        }
    }
}

CommStats FakeRobot::stats() const { return {.received = received_, .lost = 0, .sent = sent_}; }

} // namespace aliengo
