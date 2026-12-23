#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "recorder.h"

using namespace aliengo;

namespace {

std::vector<std::string> lines(const std::filesystem::path &path) {
    std::ifstream file(path);
    std::vector<std::string> out;
    for (std::string line; std::getline(file, line);) {
        out.push_back(line);
    }
    return out;
}

std::string text(const std::filesystem::path &path) {
    std::ifstream file(path);
    return {std::istreambuf_iterator<char>(file), {}};
}

// A step_hip recording of three rows, the first two recorded.
Recording two_rows() {
    ExcitationConfig e = default_config().excitation(ExcitationType::StepHip);
    e.duration = 0.006;
    Recording recording(e);
    recording.set_imu_rpy({0.125, -0.25, 3.0});
    RobotState state;
    state.q[0] = 0.25;
    state.tau[11] = -3.5;
    JointArray target{};
    target[0] = 0.5;
    recording.record(0, 0.0, target, state);
    recording.record(1, 0.002, target, state);
    return recording;
}

// No write_file_durably temporary left anywhere under dir.
bool no_temporaries(const std::filesystem::path &dir) {
    for (const auto &entry : std::filesystem::recursive_directory_iterator(dir)) {
        if (entry.path().extension() == ".tmp") {
            return false;
        }
    }
    return true;
}

std::filesystem::path fresh_dir() {
    const auto dir = std::filesystem::temp_directory_path() / "aliengo_excitation_recorder";
    std::filesystem::remove_all(dir);
    return dir;
}

} // namespace

TEST_CASE("the partial file streams the rows with the pace-mjlab columns, finish files it") {
    const auto dir = fresh_dir();
    Recording recording = two_rows();
    PartialWriter writer(recording, dir);
    const std::filesystem::path part = writer.part_path();
    CHECK(part.parent_path() == dir / ".partial");
    CHECK(part.filename().string().starts_with("step_hip_"));
    CHECK(part.string().ends_with(".csv.part"));

    writer.flush();
    std::vector<std::string> rows = lines(part);
    REQUIRE(rows.size() == 3);
    CHECK(rows[0].starts_with("time,wall_time,dof_pos/FR_hip_joint,"));
    CHECK(rows[0].find("des_dof_pos/FR_hip_joint") != std::string::npos);
    CHECK(rows[0].ends_with("tau_est/RL_calf_joint"));
    CHECK(rows[1].starts_with("0,0,0.25,"));
    CHECK(rows[1].ends_with(",-3.5"));
    CHECK(interrupted_recordings(dir) == std::vector<std::filesystem::path>{part});
    // the orientation is in the sidecar from the start
    const std::filesystem::path partial_toml = part.parent_path() / (part.stem().stem().string() + ".toml");
    CHECK(text(partial_toml).find("imu_rpy = [0.125, -0.25, 3.0]") != std::string::npos);

    recording.record(2, 0.004, {}, {});
    const std::filesystem::path csv = writer.finish();
    CHECK(csv.parent_path() == dir);
    CHECK(lines(csv).size() == 4);
    CHECK_FALSE(std::filesystem::exists(part));
    std::filesystem::path sidecar = csv;
    sidecar.replace_extension(".toml");
    const std::string toml = text(sidecar);
    CHECK(toml.find("excitation = \"step_hip\"") != std::string::npos);
    CHECK(toml.find("kp = [250.0, 75.0, 75.0, 250.0,") != std::string::npos);
    CHECK(interrupted_recordings(dir).empty());
    CHECK(no_temporaries(dir));
    std::filesystem::remove_all(dir);
}

TEST_CASE("an aborted run keeps its rows, marked with the reason") {
    const auto dir = fresh_dir();
    PartialWriter writer(two_rows(), dir);
    const std::filesystem::path csv = writer.abort("abort key \"test\"");
    CHECK(csv.parent_path() == dir / ".partial");
    CHECK(csv.string().ends_with(".aborted.csv"));
    CHECK(lines(csv).size() == 3);
    std::filesystem::path sidecar = csv;
    sidecar.replace_extension(".toml");
    const std::string toml = text(sidecar);
    CHECK(toml.find("aborted = \"abort key \\\"test\\\"\"") != std::string::npos);
    CHECK(toml.find("rows = 2") != std::string::npos);
    // the extra keys stay top-level, before the config table
    CHECK(toml.find("aborted =") < toml.find("[step_hip]"));
    CHECK(interrupted_recordings(dir).empty());
    CHECK(no_temporaries(dir));
    std::filesystem::remove_all(dir);
}

TEST_CASE("a writer that is never finished leaves its partial file") {
    const auto dir = fresh_dir();
    std::filesystem::path part;
    {
        PartialWriter writer(two_rows(), dir);
        part = writer.part_path();
    }
    CHECK(std::filesystem::exists(part));
    CHECK(lines(part).size() == 3);
    CHECK(interrupted_recordings(dir).size() == 1);
    std::filesystem::remove_all(dir);
}
