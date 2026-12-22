#pragma once

#include <cstdint>
#include <functional>

#include "joints.h"

namespace aliengo {

struct RobotState {
    JointArray q{};              // [rad]
    JointArray dq{};             // [rad/s]
    JointArray tau{};            // estimated joint torque [N m]
    std::array<double, 3> rpy{}; // IMU roll, pitch, yaw [rad]
};

enum class CommandMode {
    Free,     // zero torque: no position or velocity control
    Damping,  // kp = 0, velocity target 0 with gain kd
    Position, // PD to q, dq with kp, kd, plus feed-forward tau
};

struct RobotCommand {
    CommandMode mode = CommandMode::Free;
    JointArray q{};
    JointArray dq{};
    JointArray kp{};
    JointArray kd{};
    JointArray tau{};
};

struct CommStats {
    std::uint64_t received = 0;
    std::uint64_t lost = 0;
    std::uint64_t sent = 0;
};

// A low-level joint interface ticking at kDt on its own thread.
class Robot {
  public:
    virtual ~Robot() = default;
    // Calls tick every kDt until stop(); tick reads the state, then writes the command.
    virtual void start(std::function<void()> tick) = 0;
    virtual void stop() = 0;
    // Latest state; true when a new state arrived since the last read.
    virtual bool read(RobotState &state) = 0;
    virtual void write(const RobotCommand &command) = 0;
    // Safe to call from another thread.
    virtual CommStats stats() const = 0;
    virtual const char *name() const = 0;
};

} // namespace aliengo
