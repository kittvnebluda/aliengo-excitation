#include "recorder.h"

#include <chrono>
#include <format>
#include <fstream>
#include <stdexcept>

#include "excitation.h"

namespace aliengo {

namespace {

void write_file(const std::filesystem::path &path, const std::string &text) {
    std::ofstream file(path);
    file << text;
    if (!file) {
        throw std::runtime_error(std::format("cannot write {}", path.string()));
    }
}

std::string toml_joint_list(const JointArray &values) {
    std::string out = "[";
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        out += (j ? ", " : "") + toml_float(values[j]);
    }
    return out + "]";
}

} // namespace

Recording::Recording(const ExcitationConfig &excitation)
    : excitation_(excitation), data_(num_samples(excitation) * kColumns, 0.0) {}

void Recording::record(std::size_t k, double wall_time, const JointArray &target, const RobotState &state) {
    if (k >= capacity()) {
        return;
    }
    double *row = &data_[k * kColumns];
    row[0] = sample_time(k);
    row[1] = wall_time;
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        row[2 + j] = state.q[j];
        row[2 + kNumJoints + j] = target[j];
        row[2 + 2 * kNumJoints + j] = state.dq[j];
        row[2 + 3 * kNumJoints + j] = state.tau[j];
    }
    rows_ = std::max(rows_, k + 1);
}

std::vector<std::string> Recording::header() {
    std::vector<std::string> out = {"time", "wall_time"};
    for (std::string_view prefix : {"dof_pos", "des_dof_pos", "dof_vel", "tau_est"}) {
        for (std::string_view joint : kJointNames) {
            out.push_back(std::format("{}/{}", prefix, joint));
        }
    }
    return out;
}

void write_csv(const Recording &recording, const std::filesystem::path &path) {
    std::ofstream file(path);
    const std::vector<std::string> header = Recording::header();
    for (std::size_t c = 0; c < header.size(); ++c) {
        file << (c ? "," : "") << header[c];
    }
    file << '\n';
    for (std::size_t r = 0; r < recording.rows(); ++r) {
        for (std::size_t c = 0; c < Recording::kColumns; ++c) {
            // shortest text that reads back to the same double
            file << (c ? "," : "") << std::format("{}", recording.at(r, c));
        }
        file << '\n';
    }
    if (!file) {
        throw std::runtime_error(std::format("cannot write {}", path.string()));
    }
}

std::string sidecar_toml(const Recording &recording) {
    const ExcitationConfig &e = recording.excitation();
    std::string out;
    out += std::format("excitation = \"{}\"\n", excitation_name(e.type));
    out += "joint_order = [";
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        out += std::format("{}\"{}\"", j ? ", " : "", kJointNames[j]);
    }
    out += "]\n";
    out += std::format("dt = {}\n", toml_float(kDt));
    out += std::format("kp = {}\n", toml_joint_list(same_legs(e.kp)));
    out += std::format("kd = {}\n", toml_joint_list(same_legs(e.kd)));
    out += std::format("center = {}\n", toml_joint_list(mirrored_legs(e.center)));
    out += std::format("amplitude = {}\n", toml_joint_list(mirrored_legs(e.amplitude)));
    out += std::format("\n[{}]\n", excitation_name(e.type));
    out += to_toml(e);
    return out;
}

std::filesystem::path save_recording(const Recording &recording, const std::filesystem::path &dir) {
    std::filesystem::create_directories(dir);
    const auto now = std::chrono::floor<std::chrono::seconds>(std::chrono::system_clock::now());
    const auto local = std::chrono::zoned_time(std::chrono::current_zone(), now).get_local_time();
    const std::string stem = std::format("{}_{:%Y%m%d_%H%M%S}", excitation_name(recording.excitation().type), local);
    const std::filesystem::path csv = dir / (stem + ".csv");
    write_csv(recording, csv);
    write_file(dir / (stem + ".toml"), sidecar_toml(recording));
    return csv;
}

} // namespace aliengo
