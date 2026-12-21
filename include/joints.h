#pragma once

#include <array>
#include <cstddef>
#include <string_view>

namespace aliengo {

constexpr std::size_t kNumJoints = 12;
using JointArray = std::array<double, kNumJoints>;
// One leg's [hip, thigh, calf].
using LegArray = std::array<double, 3>;

// PACE joint order (pace-mjlab JOINT_ORDER). It is also the unitree_legged_sdk motor order (FR_0 = 0 ... RL_2 = 11),
// so joint j is motor j.
constexpr std::array<std::string_view, kNumJoints> kJointNames = {
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint", "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint", "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
};

constexpr bool is_left(std::size_t joint) { return joint / 3 == 1 || joint / 3 == 3; }
constexpr std::size_t joint_type(std::size_t joint) { return joint % 3; } // 0 hip, 1 thigh, 2 calf

// One right leg's [hip, thigh, calf] on all legs, the hip negated on the left legs (pace-mjlab mirrored_legs).
constexpr JointArray mirrored_legs(const LegArray &right_leg) {
    JointArray out{};
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        const double value = right_leg[joint_type(j)];
        out[j] = (is_left(j) && joint_type(j) == 0) ? -value : value;
    }
    return out;
}

// One leg's [hip, thigh, calf] on all legs, e.g. gains (pace-mjlab same_legs).
constexpr JointArray same_legs(const LegArray &leg) {
    JointArray out{};
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        out[j] = leg[joint_type(j)];
    }
    return out;
}

} // namespace aliengo
