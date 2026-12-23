#pragma once

#include <array>
#include <cstddef>
#include <mutex>
#include <optional>
#include <string>

#include "config.h"
#include "recorder.h"
#include "robot.h"

namespace aliengo {

enum class Phase {
    Idle,   // zero torque, legs free
    Ramp,   // linear ramp from the current pose to the first pose
    Settle, // hold the first pose until every joint is within tolerance, abort on timeout
    Excite, // the excitation, recorded
    Hold,   // hold the last target briefly
    Damp,   // kp = 0, damping only, then Idle
};
const char *phase_name(Phase phase);

struct Snapshot {
    Phase phase = Phase::Idle;
    ExcitationType excitation = ExcitationType::Chirp; // of the current or last run
    double phase_time = 0.0;                           // [s] in the current phase
    double excite_time = 0.0;                          // [s] of the excitation recorded so far
    double excite_duration = 0.0;                      // [s]
    bool connected = false;
    bool aborted = false; // the current or last run was aborted
    RobotState state;
    JointArray target{}; // last position target sent, when not Idle
    std::string message; // last event: abort reason, start, finish
};

// How a run ended, once the controller is back in Idle.
struct RunResult {
    Recording recording; // the rows recorded before the end
    bool aborted = false;
    std::string reason; // why it was aborted
};

// The state machine of one excitation run: Idle -> Ramp -> Settle -> Excite -> Hold -> Damp -> Idle.
// An abort (request, guard or communication loss) in Ramp..Hold goes to Damp and marks the run aborted.
// tick() runs in the control loop; start(), abort(), snapshot() and take_result() come from the UI thread.
class Controller {
  public:
    explicit Controller(const CommonConfig &common);

    // One control period: the state just read (fresh when it is new) and the elapsed wall time [s].
    RobotCommand tick(const RobotState &state, bool fresh, double wall_time);

    // Starts a run from Idle; returns the reason it cannot start, or nullopt on success. The recording's imu_rpy is the
    // mean over the last kImuWindow states read in Idle, when the legs are free.
    std::optional<std::string> start(const ExcitationConfig &excitation);
    void abort(const std::string &reason);
    Snapshot snapshot() const;
    bool idle() const;
    // The recording of the current (or last) run, sharing its rows: streamed to disk while it is recorded.
    Recording recording() const;
    // How the last run ended, once the controller is back in Idle; at most once per run.
    std::optional<RunResult> take_result();
    // Guards and timing; takes effect from the next run.
    void set_common(const CommonConfig &common);

  private:
    static constexpr std::size_t kImuWindow = 500; // 1 s

    // Circular mean of the IMU window, or of the latest state while the window is empty.
    std::array<double, 3> mean_rpy_locked() const;
    void enter(Phase phase);
    void abort_locked(const std::string &reason);
    std::optional<std::string> check_guards(const RobotState &state) const;
    RobotCommand hold_command(const JointArray &q) const;

    mutable std::mutex mutex_;
    CommonConfig common_;
    CommonConfig run_common_; // the common config the current run started with
    ExcitationConfig excitation_;
    Phase phase_ = Phase::Idle;
    std::size_t phase_ticks_ = 0;
    std::size_t excite_tick_ = 0;
    std::size_t ticks_since_fresh_ = 0;
    bool ever_fresh_ = false;
    bool aborted_ = false;
    bool completed_ = false;
    std::optional<std::string> pending_abort_;
    double excite_start_wall_ = 0.0;
    RobotState state_;
    std::array<std::array<double, 3>, kImuWindow> imu_window_{}; // ring buffer of rpy read in Idle
    std::size_t imu_count_ = 0;                                  // rpy read since the last run started
    JointArray ramp_start_{};
    JointArray first_pose_{};
    JointArray target_{};
    JointArray kp_{};
    JointArray kd_{};
    std::string message_;
    Recording recording_;
    std::string abort_reason_;
    std::optional<RunResult> result_;
};

} // namespace aliengo
