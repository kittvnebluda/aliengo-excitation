#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "recorder.h"

using namespace aliengo;

TEST_CASE("CSV has the pace-mjlab columns and a sidecar with per-joint gains") {
    ExcitationConfig e = default_config().excitation(ExcitationType::StepHip);
    e.duration = 0.004; // two rows
    Recording recording(e);
    RobotState state;
    state.q[0] = 0.25;
    state.tau[11] = -3.5;
    JointArray target{};
    target[0] = 0.5;
    recording.record(0, 0.0, target, state);
    recording.record(1, 0.002, target, state);

    const auto dir = std::filesystem::temp_directory_path() / "aliengo_excitation_recorder";
    std::filesystem::remove_all(dir);
    const std::filesystem::path csv = save_recording(recording, dir);
    CHECK(csv.filename().string().starts_with("step_hip_"));

    std::ifstream file(csv);
    std::string header, row;
    std::getline(file, header);
    std::getline(file, row);
    CHECK(header.starts_with("time,wall_time,dof_pos/FR_hip_joint,"));
    CHECK(header.find("des_dof_pos/FR_hip_joint") != std::string::npos);
    CHECK(header.ends_with("tau_est/RL_calf_joint"));
    CHECK(row.starts_with("0,0,0.25,"));
    CHECK(row.ends_with(",-3.5"));

    std::filesystem::path sidecar = csv;
    sidecar.replace_extension(".toml");
    const std::string toml = sidecar_toml(recording);
    CHECK(toml.find("excitation = \"step_hip\"") != std::string::npos);
    CHECK(toml.find("kp = [250.0, 75.0, 75.0, 250.0,") != std::string::npos);
    CHECK(std::filesystem::exists(sidecar));
    std::filesystem::remove_all(dir);
}
