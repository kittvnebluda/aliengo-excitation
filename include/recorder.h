#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "config.h"
#include "robot.h"

namespace aliengo {

// One excitation run, preallocated so that recording a row in the control loop does not allocate.
// Columns: time, wall_time, then dof_pos, des_dof_pos, dof_vel, tau_est for each joint in joint order.
class Recording {
  public:
    static constexpr std::size_t kColumns = 2 + 4 * kNumJoints;

    Recording() = default;
    explicit Recording(const ExcitationConfig &excitation);

    // Row k: the state read on tick k and the target sent on that tick, as pace-sim2real's data_collection records
    // the position before env.step with the target of that step.
    void record(std::size_t k, double wall_time, const JointArray &target, const RobotState &state);

    const ExcitationConfig &excitation() const { return excitation_; }
    std::size_t rows() const { return rows_; }
    std::size_t capacity() const { return data_.size() / kColumns; }
    double at(std::size_t row, std::size_t column) const { return data_[row * kColumns + column]; }

    static std::vector<std::string> header();

  private:
    ExcitationConfig excitation_;
    std::vector<double> data_;
    std::size_t rows_ = 0;
};

// Writes <dir>/<excitation>_<YYYYmmdd_HHMMSS>.csv and its .toml sidecar (excitation, joint_order, kp, kd per joint,
// and the excitation's config), creating dir; returns the CSV path. Throws std::runtime_error on write errors.
std::filesystem::path save_recording(const Recording &recording, const std::filesystem::path &dir);
void write_csv(const Recording &recording, const std::filesystem::path &path);
std::string sidecar_toml(const Recording &recording);

} // namespace aliengo
