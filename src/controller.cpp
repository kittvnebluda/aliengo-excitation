#include "controller.h"

#include <algorithm>
#include <cmath>
#include <format>

#include "excitation.h"

namespace aliengo {

const char *phase_name(Phase phase) {
    switch (phase) {
    case Phase::Idle:
        return "idle";
    case Phase::Ramp:
        return "ramp";
    case Phase::Settle:
        return "settle";
    case Phase::Excite:
        return "excite";
    case Phase::Hold:
        return "hold";
    case Phase::Damp:
        return "damp";
    }
    return "unknown";
}

Controller::Controller(const CommonConfig &common) : common_(common), run_common_(common) {}

void Controller::set_common(const CommonConfig &common) {
    std::lock_guard lock(mutex_);
    common_ = common;
}

std::array<double, 3> Controller::mean_rpy_locked() const {
    const std::size_t n = std::min(imu_count_, kImuWindow);
    if (n == 0) {
        return state_.rpy;
    }
    std::array<double, 3> out{};
    for (std::size_t i = 0; i < out.size(); ++i) {
        // circular, so that yaw may cross +-pi
        double sine = 0.0, cosine = 0.0;
        for (std::size_t k = 0; k < n; ++k) {
            sine += std::sin(imu_window_[k][i]);
            cosine += std::cos(imu_window_[k][i]);
        }
        out[i] = std::atan2(sine, cosine);
    }
    return out;
}

void Controller::enter(Phase phase) {
    phase_ = phase;
    phase_ticks_ = 0;
}

void Controller::abort_locked(const std::string &reason) {
    if (phase_ == Phase::Idle || phase_ == Phase::Damp) {
        return;
    }
    aborted_ = true;
    abort_reason_ = reason;
    message_ = "aborted: " + reason;
    enter(Phase::Damp);
}

std::optional<std::string> Controller::check_guards(const RobotState &state) const {
    const CommonConfig &c = run_common_;
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        const Limits &lim = c.limits[joint_type(j)];
        if (state.q[j] < lim[0] || state.q[j] > lim[1]) {
            return std::format("{} at {:+.3f} rad, outside [{:+.3f}, {:+.3f}]", kJointNames[j], state.q[j], lim[0],
                               lim[1]);
        }
        if (std::abs(state.dq[j]) > c.max_velocity) {
            return std::format("{} at {:+.1f} rad/s, above {:.1f}", kJointNames[j], state.dq[j], c.max_velocity);
        }
        if (std::abs(state.tau[j]) > c.max_torque) {
            return std::format("{} at {:+.1f} N m, above {:.1f}", kJointNames[j], state.tau[j], c.max_torque);
        }
    }
    return std::nullopt;
}

RobotCommand Controller::hold_command(const JointArray &q) const {
    return RobotCommand{.mode = CommandMode::Position, .q = q, .dq = {}, .kp = kp_, .kd = kd_, .tau = {}};
}

RobotCommand Controller::tick(const RobotState &state, bool fresh, double wall_time) {
    std::lock_guard lock(mutex_);
    if (fresh) {
        ticks_since_fresh_ = 0;
        ever_fresh_ = true;
        state_ = state;
        if (phase_ == Phase::Idle) {
            imu_window_[imu_count_++ % kImuWindow] = state.rpy;
        }
    } else {
        ++ticks_since_fresh_;
    }
    const bool connected = ever_fresh_ && static_cast<double>(ticks_since_fresh_) * kDt < run_common_.comm_timeout;

    const bool active = phase_ != Phase::Idle && phase_ != Phase::Damp;
    if (active) {
        if (pending_abort_) {
            abort_locked(*pending_abort_);
        } else if (!connected) {
            abort_locked("communication lost");
        } else if (auto violation = check_guards(state_)) {
            abort_locked(*violation);
        }
    }
    pending_abort_.reset();

    const double phase_time = static_cast<double>(phase_ticks_) * kDt;
    ++phase_ticks_;
    switch (phase_) {
    case Phase::Idle:
        return RobotCommand{.mode = CommandMode::Free};

    case Phase::Ramp: {
        const double alpha = std::min(phase_time / run_common_.ramp_time, 1.0);
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            target_[j] = ramp_start_[j] + alpha * (first_pose_[j] - ramp_start_[j]);
        }
        if (alpha >= 1.0) {
            enter(Phase::Settle);
        }
        return hold_command(target_);
    }

    case Phase::Settle: {
        target_ = first_pose_;
        std::size_t worst = 0;
        double worst_error = 0.0;
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const double error = std::abs(state_.q[j] - first_pose_[j]);
            if (error > worst_error) {
                worst_error = error;
                worst = j;
            }
        }
        if (worst_error < run_common_.settle_tolerance) {
            enter(Phase::Excite);
            excite_tick_ = 0;
            excite_start_wall_ = wall_time;
        } else if (phase_time > run_common_.settle_timeout) {
            abort_locked(std::format("first pose not reached in {:.1f} s, {} off by {:.3f} rad",
                                     run_common_.settle_timeout, kJointNames[worst], worst_error));
            return RobotCommand{.mode = CommandMode::Damping,
                                .kd = same_legs({run_common_.damp_kd, run_common_.damp_kd, run_common_.damp_kd})};
        }
        return hold_command(target_);
    }

    case Phase::Excite: {
        // row k: the state read on this tick with the target sent on it, like pace-sim2real's data collection
        target_ = target(excitation_, sample_time(excite_tick_));
        recording_.record(excite_tick_, wall_time - excite_start_wall_, target_, state_);
        ++excite_tick_;
        if (excite_tick_ == num_samples(excitation_)) {
            completed_ = true;
            message_ = std::format("{} finished, freeing the legs", excitation_name(excitation_.type));
            enter(Phase::Hold);
        }
        return hold_command(target_);
    }

    case Phase::Hold:
        if (phase_time >= run_common_.stop_hold) {
            enter(Phase::Damp);
        }
        return hold_command(target_);

    case Phase::Damp:
        if (phase_time >= run_common_.damp_time) {
            enter(Phase::Idle);
            // moved, not copied: no allocation in the control loop
            result_ = RunResult{
                .recording = std::move(recording_), .aborted = aborted_ || !completed_, .reason = abort_reason_};
            return RobotCommand{.mode = CommandMode::Free};
        }
        return RobotCommand{.mode = CommandMode::Damping,
                            .kd = same_legs({run_common_.damp_kd, run_common_.damp_kd, run_common_.damp_kd})};
    }
    return RobotCommand{.mode = CommandMode::Free};
}

std::optional<std::string> Controller::start(const ExcitationConfig &excitation) {
    CommonConfig common;
    {
        std::lock_guard lock(mutex_);
        if (phase_ != Phase::Idle) {
            return std::format("busy: {}", phase_name(phase_));
        }
        if (result_) {
            return "the last run is not saved yet";
        }
        if (!ever_fresh_ || static_cast<double>(ticks_since_fresh_) * kDt >= common_.comm_timeout) {
            return "no robot state: not connected";
        }
        common = common_;
    }
    if (auto error = check_targets(excitation, common.limits)) {
        return *error;
    }
    Recording recording(excitation); // allocate outside the control loop's lock

    std::lock_guard lock(mutex_);
    if (phase_ != Phase::Idle) {
        return std::format("busy: {}", phase_name(phase_));
    }
    run_common_ = common;
    excitation_ = excitation;
    recording_ = std::move(recording);
    recording_.set_imu_rpy(mean_rpy_locked());
    imu_count_ = 0;
    ramp_start_ = state_.q;
    first_pose_ = first_pose(excitation);
    target_ = ramp_start_;
    kp_ = same_legs(excitation.kp);
    kd_ = same_legs(excitation.kd);
    aborted_ = false;
    abort_reason_.clear();
    completed_ = false;
    pending_abort_.reset();
    excite_tick_ = 0;
    message_ = std::format("{} started", excitation_name(excitation.type));
    enter(Phase::Ramp);
    return std::nullopt;
}

void Controller::abort(const std::string &reason) {
    std::lock_guard lock(mutex_);
    if (phase_ != Phase::Idle && phase_ != Phase::Damp) {
        pending_abort_ = reason;
    }
}

Snapshot Controller::snapshot() const {
    std::lock_guard lock(mutex_);
    Snapshot s;
    s.phase = phase_;
    s.excitation = excitation_.type;
    s.phase_time = static_cast<double>(phase_ticks_) * kDt;
    s.excite_time = sample_time(excite_tick_);
    s.excite_duration = excitation_.duration;
    s.connected = ever_fresh_ && static_cast<double>(ticks_since_fresh_) * kDt < common_.comm_timeout;
    s.aborted = aborted_;
    s.state = state_;
    s.target = target_;
    s.message = message_;
    return s;
}

bool Controller::idle() const {
    std::lock_guard lock(mutex_);
    return phase_ == Phase::Idle;
}

Recording Controller::recording() const {
    std::lock_guard lock(mutex_);
    return recording_;
}

std::optional<RunResult> Controller::take_result() {
    std::lock_guard lock(mutex_);
    std::optional<RunResult> out = std::move(result_);
    result_.reset();
    return out;
}

} // namespace aliengo
