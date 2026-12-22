#include "config.h"

#include <cstdlib>
#include <format>
#include <stdexcept>
#include <tuple>

#include <fcntl.h>
#include <unistd.h>

#include <toml++/toml.hpp>

namespace aliengo {

namespace {

std::string error_at(const std::string &where, const std::string &what) { return where + ": " + what; }

double get_double(const toml::table &table, std::string_view key, const std::string &where) {
    const toml::node *node = table.get(key);
    if (node == nullptr) {
        throw std::runtime_error(error_at(where, std::format("missing key '{}'", key)));
    }
    if (auto value = node->value<double>()) {
        return *value; // integers convert too
    }
    throw std::runtime_error(error_at(where, std::format("'{}' must be a number", key)));
}

std::vector<double> get_list(const toml::table &table, std::string_view key, const std::string &where) {
    const toml::array *array = table.get_as<toml::array>(key);
    if (array == nullptr) {
        throw std::runtime_error(error_at(where, std::format("'{}' must be a list of numbers", key)));
    }
    std::vector<double> out;
    for (const toml::node &node : *array) {
        auto value = node.value<double>();
        if (!value) {
            throw std::runtime_error(error_at(where, std::format("'{}' must be a list of numbers", key)));
        }
        out.push_back(*value);
    }
    return out;
}

LegArray get_leg(const toml::table &table, std::string_view key, const std::string &where) {
    const std::vector<double> values = get_list(table, key, where);
    if (values.size() != 3) {
        throw std::runtime_error(error_at(where, std::format("'{}' must be [hip, thigh, calf]", key)));
    }
    return {values[0], values[1], values[2]};
}

const toml::table &get_table(const toml::table &table, std::string_view key, const std::string &where) {
    const toml::table *sub = table.get_as<toml::table>(key);
    if (sub == nullptr) {
        throw std::runtime_error(error_at(where, std::format("missing section [{}]", key)));
    }
    return *sub;
}

std::string toml_list(const auto &values) {
    std::string out = "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
        out += (i ? ", " : "") + toml_float(values[i]);
    }
    return out + "]";
}

std::string toml_string(std::string_view value) { return std::format("\"{}\"", value); }

} // namespace

std::string_view excitation_name(ExcitationType type) {
    switch (type) {
    case ExcitationType::Chirp:
        return "chirp";
    case ExcitationType::StepThighCalf:
        return "step_thigh_calf";
    case ExcitationType::StepHip:
        return "step_hip";
    }
    return "unknown";
}

std::string toml_float(double value) {
    std::string out = std::format("{}", value);
    if (out.find_first_of(".eEni") == std::string::npos) {
        out += ".0";
    }
    return out;
}

Config default_config() {
    Config config;
    // hip outward, thigh and calf as in pace-mjlab, so the legs clear the stand beam
    config.excitation(ExcitationType::Chirp) = ExcitationConfig{
        .type = ExcitationType::Chirp,
        .center = {-0.45, 0.6, -1.7},
        .amplitude = {0.4, 0.25, -0.8},
        .kp = {40.0, 40.0, 40.0},
        .kd = {2.0, 2.0, 2.0},
    };
    config.excitation(ExcitationType::StepThighCalf) = ExcitationConfig{
        .type = ExcitationType::StepThighCalf,
        .center = {-0.45, 0.6, -1.7},
        .amplitude = {0.0, 0.25, -0.55},
        .kp = {75.0, 75.0, 75.0},
        .kd = {1.5, 0.5, 0.5},
    };
    config.excitation(ExcitationType::StepHip) = ExcitationConfig{
        .type = ExcitationType::StepHip,
        .center = {-0.5, 0.6, -1.7},
        .amplitude = {-0.15, 0.0, 0.0},
        .kp = {250.0, 75.0, 75.0},
        .kd = {0.6, 1.5, 1.5},
    };
    return config;
}

Config load_config(const std::filesystem::path &path) {
    toml::table root;
    try {
        root = toml::parse_file(path.string());
    } catch (const toml::parse_error &error) {
        throw std::runtime_error(std::format("{}: {}", path.string(), error.description()));
    }
    const std::string file = path.string();
    Config config;

    const std::string where_common = file + " [common]";
    const toml::table &common = get_table(root, "common", file);
    CommonConfig &c = config.common;
    c.ramp_time = get_double(common, "ramp_time", where_common);
    c.settle_tolerance = get_double(common, "settle_tolerance", where_common);
    c.settle_timeout = get_double(common, "settle_timeout", where_common);
    c.stop_hold = get_double(common, "stop_hold", where_common);
    c.damp_kd = get_double(common, "damp_kd", where_common);
    c.damp_time = get_double(common, "damp_time", where_common);
    c.max_velocity = get_double(common, "max_velocity", where_common);
    c.max_torque = get_double(common, "max_torque", where_common);
    c.comm_timeout = get_double(common, "comm_timeout", where_common);
    c.power_protect = static_cast<int>(get_double(common, "power_protect", where_common));
    if (auto data_dir = common["data_dir"].value<std::string>()) {
        c.data_dir = *data_dir;
    } else {
        throw std::runtime_error(error_at(where_common, "'data_dir' must be a string"));
    }

    const std::string where_limits = file + " [limits]";
    const toml::table &limits = get_table(root, "limits", file);
    constexpr std::array<std::string_view, 3> kTypes = {"hip", "thigh", "calf"};
    for (std::size_t i = 0; i < 3; ++i) {
        const std::vector<double> values = get_list(limits, kTypes[i], where_limits);
        if (values.size() != 2) {
            throw std::runtime_error(error_at(where_limits, std::format("'{}' must be [low, high]", kTypes[i])));
        }
        c.limits[i] = {values[0], values[1]};
    }

    for (ExcitationType type : kExcitationTypes) {
        const std::string name{excitation_name(type)};
        const std::string where = std::format("{} [{}]", file, name);
        const toml::table &section = get_table(root, name, file);
        ExcitationConfig &e = config.excitation(type);
        e.type = type;
        e.duration = get_double(section, "duration", where);
        e.center = get_leg(section, "center", where);
        e.amplitude = get_leg(section, "amplitude", where);
        e.kp = get_leg(section, "kp", where);
        e.kd = get_leg(section, "kd", where);
        if (is_step(type)) {
            e.hold = get_double(section, "hold", where);
            e.scales = get_list(section, "scales", where);
        } else {
            e.f0 = get_double(section, "f0", where);
            e.f1 = get_double(section, "f1", where);
        }
    }

    if (const std::vector<std::string> errors = validate(config); !errors.empty()) {
        std::string message = file + ": invalid config:";
        for (const std::string &error : errors) {
            message += "\n  " + error;
        }
        throw std::runtime_error(message);
    }
    return config;
}

std::vector<std::string> validate(const Config &config) {
    std::vector<std::string> errors;
    const CommonConfig &c = config.common;
    auto positive = [&](double value, std::string_view name) {
        if (!(value > 0.0)) {
            errors.push_back(std::format("{} must be > 0", name));
        }
    };
    positive(c.ramp_time, "common.ramp_time");
    positive(c.settle_tolerance, "common.settle_tolerance");
    positive(c.settle_timeout, "common.settle_timeout");
    positive(c.max_velocity, "common.max_velocity");
    positive(c.max_torque, "common.max_torque");
    positive(c.comm_timeout, "common.comm_timeout");
    if (c.stop_hold < 0.0 || c.damp_time < 0.0 || c.damp_kd < 0.0) {
        errors.push_back("common.stop_hold, damp_time and damp_kd must be >= 0");
    }
    if (c.power_protect < 0 || c.power_protect > 10) {
        errors.push_back("common.power_protect must be 0 (off) or 1..10");
    }
    for (const Limits &limits : c.limits) {
        if (!(limits[0] < limits[1])) {
            errors.push_back("limits must be [low, high] with low < high");
        }
    }
    for (const ExcitationConfig &e : config.excitations) {
        const std::string_view name = excitation_name(e.type);
        if (!(e.duration > kDt)) {
            errors.push_back(std::format("{}.duration must be > {}", name, kDt));
        }
        for (std::size_t i = 0; i < 3; ++i) {
            if (e.kp[i] < 0.0 || e.kd[i] < 0.0) {
                errors.push_back(std::format("{}.kp and kd must be >= 0", name));
                break;
            }
        }
        if (is_step(e.type)) {
            positive(e.hold, std::format("{}.hold", name));
            if (e.scales.empty()) {
                errors.push_back(std::format("{}.scales must not be empty", name));
            }
        } else if (e.f0 < 0.0 || !(e.f1 > 0.0)) {
            errors.push_back(std::format("{}: f0 must be >= 0 and f1 > 0", name));
        }
    }
    return errors;
}

std::string to_toml(const ExcitationConfig &e) {
    std::string out;
    out += std::format("duration = {}  # [s]\n", toml_float(e.duration));
    if (is_step(e.type)) {
        out += std::format("hold = {}  # time on each level [s]\n", toml_float(e.hold));
        out += std::format("scales = {}  # level k is (-1)^k * scales[k % len(scales)]\n", toml_list(e.scales));
    } else {
        out += std::format("f0 = {}  # start frequency [Hz]\n", toml_float(e.f0));
        out += std::format("f1 = {}  # end frequency [Hz]\n", toml_float(e.f1));
    }
    out += std::format("center = {}  # [rad], right leg [hip, thigh, calf], hip mirrored on the left\n",
                       toml_list(e.center));
    out += std::format("amplitude = {}  # [rad], mirrored like center\n", toml_list(e.amplitude));
    out += std::format("kp = {}  # [N m/rad], same on all legs\n", toml_list(e.kp));
    out += std::format("kd = {}  # [N m s/rad], same on all legs\n", toml_list(e.kd));
    return out;
}

std::string to_toml(const Config &config) {
    const CommonConfig &c = config.common;
    std::string out;
    out += "# aliengo-excitation config, rewritten by the TUI's save-config hotkey.\n";
    out += "# Target = center + amplitude * signal(t), t = 0, dt, ... < duration, dt = 0.002 s.\n";
    out += "# chirp: signal = sin(2 pi (f0 t + (f1 - f0) / (2 duration) t^2))\n";
    out += "# steps: signal = (-1)^k * scales[k % len(scales)], k = floor(t / hold)\n\n";
    out += "[common]\n";
    out += std::format("ramp_time = {}  # linear ramp from the current pose to the first pose [s]\n",
                       toml_float(c.ramp_time));
    out += std::format("settle_tolerance = {}  # every joint within this of the first pose to start [rad]\n",
                       toml_float(c.settle_tolerance));
    out += std::format("settle_timeout = {}  # abort when the first pose is not reached in this time [s]\n",
                       toml_float(c.settle_timeout));
    out += std::format("stop_hold = {}  # hold the last target after the excitation [s]\n", toml_float(c.stop_hold));
    out += std::format("damp_kd = {}  # damping while freeing the legs, kp = 0 [N m s/rad]\n", toml_float(c.damp_kd));
    out += std::format("damp_time = {}  # damping time before zero torque [s]\n", toml_float(c.damp_time));
    out += std::format("max_velocity = {}  # abort above this joint speed [rad/s]\n", toml_float(c.max_velocity));
    out += std::format("max_torque = {}  # abort above this estimated joint torque [N m]\n", toml_float(c.max_torque));
    out +=
        std::format("comm_timeout = {}  # abort when no state arrives for this long [s]\n", toml_float(c.comm_timeout));
    out +=
        std::format("power_protect = {}  # unitree Safety::PowerProtect level 1..10, 0 disables it\n", c.power_protect);
    out += std::format("data_dir = {}  # recordings, relative to the working directory\n\n", toml_string(c.data_dir));
    out += "[limits]  # joint position limits [low, high] [rad], abort outside them (URDF, as in pace-mjlab)\n";
    out += std::format("hip = {}\n", toml_list(c.limits[0]));
    out += std::format("thigh = {}\n", toml_list(c.limits[1]));
    out += std::format("calf = {}\n", toml_list(c.limits[2]));
    for (const ExcitationConfig &e : config.excitations) {
        out += std::format("\n[{}]\n", excitation_name(e.type));
        out += to_toml(e);
    }
    return out;
}

void save_config(const Config &config, const std::filesystem::path &path) { write_file_durably(path, to_toml(config)); }

void write_file_durably(const std::filesystem::path &path, const std::string &text) {
    const std::filesystem::path tmp = path.string() + ".tmp";
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        throw std::runtime_error(std::format("cannot write {}", tmp.string()));
    }
    bool ok = true;
    for (std::size_t done = 0; ok && done < text.size();) {
        const ssize_t n = ::write(fd, text.data() + done, text.size() - done);
        ok = n > 0;
        done += ok ? static_cast<std::size_t>(n) : 0;
    }
    ok = ok && ::fsync(fd) == 0;
    ok = ::close(fd) == 0 && ok;
    if (!ok) {
        std::filesystem::remove(tmp);
        throw std::runtime_error(std::format("cannot write {}", tmp.string()));
    }
    chown_to_sudo_user(tmp);
    std::filesystem::rename(tmp, path);
    sync_dir(path.parent_path());
}

void sync_dir(const std::filesystem::path &dir) {
    const int fd = ::open(dir.empty() ? "." : dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd >= 0) {
        std::ignore = ::fsync(fd);
        ::close(fd);
    }
}

void chown_to_sudo_user(const std::filesystem::path &path) {
    const char *uid = std::getenv("SUDO_UID");
    const char *gid = std::getenv("SUDO_GID");
    if (::geteuid() != 0 || uid == nullptr || gid == nullptr) {
        return;
    }
    // best effort: a file that stays root's is still usable
    std::ignore = ::chown(path.c_str(), static_cast<uid_t>(std::strtoul(uid, nullptr, 10)),
                          static_cast<gid_t>(std::strtoul(gid, nullptr, 10)));
}

} // namespace aliengo
