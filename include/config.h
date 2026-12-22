#pragma once

#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "joints.h"

namespace aliengo {

// Control and recording period [s]: the 500 Hz loop of the robot and of pace-mjlab's simulation.
constexpr double kDt = 0.002;

enum class ExcitationType { Chirp, StepThighCalf, StepHip };
constexpr std::array<ExcitationType, 3> kExcitationTypes = {ExcitationType::Chirp, ExcitationType::StepThighCalf,
                                                            ExcitationType::StepHip};

// The name pace-mjlab uses (ExcitationTypes), also the TOML section and the data file prefix.
std::string_view excitation_name(ExcitationType type);
constexpr bool is_step(ExcitationType type) { return type != ExcitationType::Chirp; }

// One excitation, per leg [hip, thigh, calf]: center and amplitude are mirrored on the left hips, gains are the same
// on all legs. Target = center + amplitude * signal(t), signal = chirp(t, f0, f1, duration) or steps(t, hold, scales).
struct ExcitationConfig {
    ExcitationType type = ExcitationType::Chirp;
    double duration = 20.0;                            // [s]
    LegArray center{};                                 // [rad]
    LegArray amplitude{};                              // [rad], the sign sets the direction
    LegArray kp{};                                     // [N m/rad]
    LegArray kd{};                                     // [N m s/rad]
    double f0 = 0.1;                                   // chirp start frequency [Hz]
    double f1 = 2.0;                                   // chirp end frequency [Hz]
    double hold = 1.0;                                 // steps: time on each level [s]
    std::vector<double> scales = {1.0, 0.4, 0.8, 0.6}; // steps: level k is (-1)^k * scales[k % size]
};

using Limits = std::array<double, 2>; // [low, high] [rad]

struct CommonConfig {
    double ramp_time = 3.0;        // linear ramp from the current pose to the first pose [s]
    double settle_tolerance = 0.1; // every joint within this of the first pose to start [rad]
    double settle_timeout = 3.0;   // abort when the first pose is not reached in this time [s]
    double stop_hold = 0.5;        // hold the last target after the excitation [s]
    double damp_kd = 2.0;          // damping while freeing the legs, kp = 0 [N m s/rad]
    double damp_time = 2.0;        // damping time before zero torque [s]
    double max_velocity = 25.0;    // abort above this joint speed [rad/s]
    double max_torque = 50.0;      // abort above this estimated joint torque [N m]
    double comm_timeout = 0.1;     // abort when no state arrives for this long [s]
    int power_protect = 0;         // unitree Safety::PowerProtect level 1..10, 0 disables it
    std::string data_dir = "data"; // recordings, relative to the working directory
    std::array<Limits, 3> limits = {{{-1.2217, 1.2217}, {-2.0944, 4.1888}, {-2.7751, -0.6458}}}; // hip, thigh, calf
};

struct Config {
    CommonConfig common;
    std::array<ExcitationConfig, 3> excitations; // indexed like kExcitationTypes

    ExcitationConfig &excitation(ExcitationType type) { return excitations[static_cast<std::size_t>(type)]; }
    const ExcitationConfig &excitation(ExcitationType type) const {
        return excitations[static_cast<std::size_t>(type)];
    }
};

// Defaults from pace-mjlab's aliengo_pace_cfg (chirp gains from its actuator config, kp 40 / kd 2).
Config default_config();

// Throws std::runtime_error naming the file and the key on a missing, mistyped or invalid value.
Config load_config(const std::filesystem::path &path);
// Validation errors, empty when the config is usable.
std::vector<std::string> validate(const Config &config);

// TOML text with comments, read back by load_config.
std::string to_toml(const Config &config);
// One excitation's TOML section body (no header), also used by the recording's sidecar file.
std::string to_toml(const ExcitationConfig &excitation);
void save_config(const Config &config, const std::filesystem::path &path);

// Under sudo, gives path to the invoking user (SUDO_UID/SUDO_GID), so files written as root stay theirs.
void chown_to_sudo_user(const std::filesystem::path &path);

// Writes text to path so that it survives a power cut: into path.tmp, synced to disk, renamed over path, the directory
// synced. A crash leaves the old file or the new one, never an empty or partial one. Throws on failure.
void write_file_durably(const std::filesystem::path &path, const std::string &text);
// Syncs a directory, so files created, renamed or removed in it stay that way after a power cut. Best effort.
void sync_dir(const std::filesystem::path &dir);

// Number formatting that TOML reads back as a float (always with a '.' or an exponent).
std::string toml_float(double value);

} // namespace aliengo
