#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "config.h"

using namespace aliengo;

namespace {
std::filesystem::path temp_path(const char *name) { return std::filesystem::temp_directory_path() / name; }
} // namespace

TEST_CASE("config round-trips through TOML") {
    Config config = default_config();
    config.excitation(ExcitationType::StepHip).scales = {1.0, 0.5};
    config.excitation(ExcitationType::Chirp).f1 = 3.0;
    config.common.data_dir = "elsewhere";
    const auto path = temp_path("aliengo_excitation_config.toml");
    save_config(config, path);
    const Config loaded = load_config(path);
    CHECK(to_toml(loaded) == to_toml(config));
    CHECK(loaded.excitation(ExcitationType::StepHip).scales.size() == 2);
    CHECK(loaded.excitation(ExcitationType::StepThighCalf).kd[0] == 1.5);
    std::filesystem::remove(path);
}

TEST_CASE("a durable write replaces the file and leaves no temporary") {
    const auto path = temp_path("aliengo_excitation_durable.txt");
    write_file_durably(path, "old\n");
    write_file_durably(path, "new\n");
    std::ifstream file(path);
    std::string line;
    std::getline(file, line);
    CHECK(line == "new");
    CHECK_FALSE(std::filesystem::exists(path.string() + ".tmp"));
    std::filesystem::remove(path);
    // an unwritable place throws and creates nothing
    CHECK_THROWS(write_file_durably(temp_path("aliengo_excitation_no_such_dir") / "x.txt", "x"));
}

TEST_CASE("the shipped config is the built-in default") {
    CHECK(to_toml(load_config("config/excitations.toml")) == to_toml(default_config()));
}

TEST_CASE("missing and invalid values are reported") {
    const auto path = temp_path("aliengo_excitation_bad.toml");
    std::string text = to_toml(default_config());
    {
        std::ofstream(path) << text.substr(0, text.find("[step_hip]"));
    }
    CHECK_THROWS_WITH_AS(load_config(path), doctest::Contains("missing section [step_hip]"), std::runtime_error);

    Config config = default_config();
    config.excitation(ExcitationType::StepHip).hold = 0.0;
    save_config(config, path);
    CHECK_THROWS_WITH_AS(load_config(path), doctest::Contains("step_hip.hold must be > 0"), std::runtime_error);
    std::filesystem::remove(path);
}

TEST_CASE("floats keep a decimal point") {
    CHECK(toml_float(20.0) == "20.0");
    CHECK(toml_float(0.1) == "0.1");
    CHECK(toml_float(-1.5) == "-1.5");
}
