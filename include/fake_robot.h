#pragma once

#include <atomic>
#include <thread>

#include "robot.h"

namespace aliengo {

// A hung-up robot stand-in for testing without hardware: each joint is an inertia with viscous friction under the
// commanded PD torque, clipped to the Aliengo peak torques; no gravity, no delay.
class FakeRobot : public Robot {
  public:
    FakeRobot();
    ~FakeRobot() override;

    void start(std::function<void()> tick) override;
    void stop() override;
    bool read(RobotState &state) override;
    void write(const RobotCommand &command) override;
    CommStats stats() const override;
    const char *name() const override { return "fake"; }

    // One simulation step of kDt under the command, without a thread (tests).
    void step(const RobotCommand &command);

  private:
    RobotState state_;
    std::atomic<std::uint64_t> received_{0};
    std::atomic<std::uint64_t> sent_{0};
    std::atomic<bool> running_{false};
    std::thread thread_;
};

} // namespace aliengo
