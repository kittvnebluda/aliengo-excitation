#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "config.h"
#include "robot.h"

namespace aliengo {

// One excitation run, preallocated so that recording a row in the control loop does not allocate. Copies share the
// rows: the control loop records into one copy while PartialWriter streams another to disk.
// Columns: time, wall_time, then dof_pos, des_dof_pos, dof_vel, tau_est for each joint in joint order.
class Recording {
  public:
    static constexpr std::size_t kColumns = 2 + 4 * kNumJoints;

    Recording() = default;
    explicit Recording(const ExcitationConfig &excitation);

    // Row k: the state read on tick k and the target sent on that tick, as pace-sim2real's data_collection records
    // the position before env.step with the target of that step. Rows are recorded in order, by one thread.
    void record(std::size_t k, double wall_time, const JointArray &target, const RobotState &state);

    const ExcitationConfig &excitation() const { return excitation_; }
    // IMU roll, pitch, yaw [rad] at the start of the run; set before the recording is copied.
    const std::array<double, 3> &imu_rpy() const { return imu_rpy_; }
    void set_imu_rpy(const std::array<double, 3> &rpy) { imu_rpy_ = rpy; }
    // Rows recorded so far; the rows below it are complete and safe to read from another thread.
    std::size_t rows() const { return buffer_ ? buffer_->rows.load(std::memory_order_acquire) : 0; }
    std::size_t capacity() const { return buffer_ ? buffer_->data.size() / kColumns : 0; }
    double at(std::size_t row, std::size_t column) const { return buffer_->data[row * kColumns + column]; }

    static std::vector<std::string> header();

  private:
    struct Buffer {
        std::vector<double> data;
        std::atomic<std::size_t> rows{0};
    };
    ExcitationConfig excitation_;
    std::array<double, 3> imu_rpy_{};
    std::shared_ptr<Buffer> buffer_;
};

// The sidecar TOML of a recording: excitation, joint_order, kp, kd per joint, imu_rpy and the excitation's config, with
// extra top-level lines (e.g. the abort reason) before the config table.
std::string sidecar_toml(const Recording &recording, const std::string &extra = "");
// "<excitation>_<YYYYmmdd_HHMMSS>" in local time.
std::string recording_stem(ExcitationType type);
// Recordings a crash, kill or exit() left behind: data_dir/.partial/*.csv.part.
std::vector<std::filesystem::path> interrupted_recordings(const std::filesystem::path &data_dir);

// Streams a recording to data_dir/.partial/<stem>.csv.part, with its sidecar <stem>.toml, while it is recorded: a
// thread writes the new rows every kFlushPeriod and syncs them to disk, so a crash or kill loses at most that much,
// and an exit() of the process (e.g. by the SDK's PowerProtect) still writes every row recorded before it.
// finish() moves the files to data_dir/<stem>.csv and .toml; abort() renames them to .partial/<stem>.aborted.csv and
// .aborted.toml, with the reason in the sidecar. Destroyed without either, the files stay as they are.
class PartialWriter {
  public:
    static constexpr std::chrono::milliseconds kFlushPeriod{100};

    // Throws std::runtime_error when the files cannot be created.
    PartialWriter(const Recording &recording, const std::filesystem::path &data_dir);
    ~PartialWriter();
    PartialWriter(const PartialWriter &) = delete;
    PartialWriter &operator=(const PartialWriter &) = delete;

    const std::filesystem::path &part_path() const { return part_; }
    // Writes the rows recorded so far and syncs them to disk; thread-safe.
    void flush();
    // The run completed: returns data_dir/<stem>.csv. Throws std::runtime_error on write errors.
    std::filesystem::path finish();
    // The run was aborted: returns data_dir/.partial/<stem>.aborted.csv. Throws std::runtime_error on write errors.
    std::filesystem::path abort(const std::string &reason);

  private:
    void stop_thread();
    void write_pending_locked();
    void close_locked();

    Recording recording_;
    std::filesystem::path data_dir_;
    std::filesystem::path partial_dir_;
    std::string stem_;
    std::filesystem::path part_;
    std::filesystem::path sidecar_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::FILE *file_ = nullptr;
    std::size_t written_ = 0;
    bool stop_ = false;
    std::thread thread_;
};

} // namespace aliengo
