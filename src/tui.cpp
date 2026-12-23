#include "tui.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <format>
#include <functional>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ftxui/component/component.hpp>
#include <ftxui/component/screen_interactive.hpp>
#include <ftxui/dom/elements.hpp>

#include "excitation.h"

namespace aliengo {

namespace {

using namespace ftxui;

constexpr int kStateTab = 3;
constexpr auto kRefreshPeriod = std::chrono::milliseconds(50);

struct Field {
    std::string label;
    double *value;
    double step; // fine step; the coarse step is 10x
    double min;
    double max;
    std::string_view unit;
};

std::vector<Field> fields(ExcitationConfig &e) {
    std::vector<Field> out;
    out.push_back({"duration", &e.duration, 1.0, 1.0, 600.0, "s"});
    if (is_step(e.type)) {
        out.push_back({"hold", &e.hold, 0.1, 0.1, 10.0, "s"});
        for (std::size_t i = 0; i < e.scales.size(); ++i) {
            out.push_back({std::format("scales[{}]", i), &e.scales[i], 0.05, -2.0, 2.0, ""});
        }
    } else {
        out.push_back({"f0", &e.f0, 0.01, 0.0, 20.0, "Hz"});
        out.push_back({"f1", &e.f1, 0.1, 0.01, 20.0, "Hz"});
    }
    constexpr std::array<std::string_view, 3> kParts = {"hip", "thigh", "calf"};
    for (std::size_t i = 0; i < 3; ++i) {
        out.push_back({std::format("center {}", kParts[i]), &e.center[i], 0.01, -4.0, 4.0, "rad"});
    }
    for (std::size_t i = 0; i < 3; ++i) {
        out.push_back({std::format("amplitude {}", kParts[i]), &e.amplitude[i], 0.01, -3.0, 3.0, "rad"});
    }
    for (std::size_t i = 0; i < 3; ++i) {
        out.push_back({std::format("kp {}", kParts[i]), &e.kp[i], 1.0, 0.0, 500.0, "N m/rad"});
    }
    for (std::size_t i = 0; i < 3; ++i) {
        out.push_back({std::format("kd {}", kParts[i]), &e.kd[i], 0.1, 0.0, 30.0, "N m s/rad"});
    }
    return out;
}

std::string format_value(double value) { return std::format("{:+.3f}", value); }

class Tui {
  public:
    Tui(Controller &controller, Session &session, const Robot &robot, Config &config,
        const std::filesystem::path &config_path, const Hotkeys &hotkeys)
        : controller_(controller), session_(session), robot_(robot), config_(config), config_path_(config_path),
          hotkeys_(hotkeys), saved_config_(to_toml(config)), screen_(ScreenInteractive::Fullscreen()) {
        if (const auto interrupted = interrupted_recordings(config_.common.data_dir); !interrupted.empty()) {
            message_ = std::format("{} interrupted recording(s) kept in {}, last {}", interrupted.size(),
                                   (std::filesystem::path(config_.common.data_dir) / ".partial").string(),
                                   interrupted.back().filename().string());
        }
    }

    void run() {
        // Ctrl+C quits through the controller; Ctrl+Z must not suspend the process with the control loop in it.
        screen_.ForceHandleCtrlC(false);
        screen_.ForceHandleCtrlZ(false);
        // nothing uses the mouse, and a terminal left in mouse mode after a crash floods the shell with reports
        screen_.TrackMouse(false);
        auto component =
            CatchEvent(Renderer([this] { return render(); }), [this](const Event &e) { return on_event(e); });
        std::atomic<bool> running = true;
        std::thread refresher([&] {
            while (running) {
                std::this_thread::sleep_for(kRefreshPeriod);
                screen_.Post([this] { poll(); });
                screen_.PostEvent(Event::Custom);
            }
        });
        screen_.Loop(component);
        running = false;
        refresher.join();
    }

  private:
    // UI thread, every refresh: file a run that ended, quit once idle.
    void poll() {
        // the controller's own message (e.g. the abort reason) first, the file it ended up in after it
        sync_controller_message(controller_.snapshot());
        if (std::optional<std::string> message = session_.poll()) {
            message_ = *message;
        }
        if (quit_requested_ && controller_.idle()) {
            screen_.Exit();
        }
    }

    bool on_event(const Event &event) {
        if (event == Event::CtrlC) {
            request_quit();
            return true;
        }
        if (event == Event::CtrlZ) {
            return true;
        }
        if (event == Event::Custom) {
            return false;
        }
        const std::optional<Action> action = hotkeys_.lookup(event);
        if (!action) {
            return false;
        }
        if (*action != Action::Confirm) {
            if (armed_) {
                message_ = "start cancelled";
            }
            armed_.reset();
        }
        handle(*action);
        return true;
    }

    void handle(Action action) {
        switch (action) {
        case Action::TabChirp:
        case Action::TabStepThighCalf:
        case Action::TabStepHip:
        case Action::TabState:
            tab_ = static_cast<int>(action) - static_cast<int>(Action::TabChirp);
            break;
        case Action::NextField:
        case Action::PrevField:
            if (tab_ != kStateTab) {
                const int count = static_cast<int>(fields(current()).size());
                int &selected = selected_[tab_];
                selected = (selected + (action == Action::NextField ? 1 : count - 1)) % count;
            }
            break;
        case Action::Increase:
            change(1.0);
            break;
        case Action::Decrease:
            change(-1.0);
            break;
        case Action::IncreaseCoarse:
            change(10.0);
            break;
        case Action::DecreaseCoarse:
            change(-10.0);
            break;
        case Action::Invert:
            invert();
            break;
        case Action::Start:
            if (tab_ == kStateTab) {
                message_ = "the state tab only shows the robot state: start from an excitation tab";
            } else if (!controller_.idle()) {
                message_ = "a run is in progress";
            } else {
                armed_ = current().type;
                message_ = std::format("start {}? press {} to confirm", excitation_name(*armed_),
                                       hotkeys_.keys(Action::Confirm));
            }
            break;
        case Action::Confirm:
            if (armed_) {
                const ExcitationConfig excitation = config_.excitation(*armed_);
                armed_.reset();
                if (auto error = session_.start(excitation, config_.common.data_dir)) {
                    message_ = "cannot start: " + *error;
                }
            }
            break;
        case Action::Abort:
            controller_.abort("abort key");
            break;
        case Action::SaveConfig:
            try {
                save_config(config_, config_path_);
                saved_config_ = to_toml(config_);
                message_ = "config saved to " + config_path_.string();
            } catch (const std::exception &error) {
                message_ = std::format("config not saved: {}", error.what());
            }
            break;
        case Action::ReloadConfig:
            try {
                config_ = load_config(config_path_);
                saved_config_ = to_toml(config_);
                controller_.set_common(config_.common);
                selected_ = {};
                message_ = "config reloaded from " + config_path_.string();
            } catch (const std::exception &error) {
                message_ = std::format("config not reloaded: {}", error.what());
            }
            break;
        case Action::Quit:
            request_quit();
            break;
        }
    }

    // Shows a new controller message (start, finish, abort reason) once.
    void sync_controller_message(const Snapshot &snapshot) {
        if (snapshot.message != last_controller_message_) {
            last_controller_message_ = snapshot.message;
            message_ = snapshot.message;
        }
    }

    void request_quit() {
        if (controller_.idle()) {
            screen_.Exit();
            return;
        }
        controller_.abort("quit");
        quit_requested_ = true;
        message_ = "aborting, quitting once the legs are free";
    }

    ExcitationConfig &current() { return config_.excitations[static_cast<std::size_t>(tab_)]; }

    void change(double steps) {
        if (tab_ == kStateTab) {
            return;
        }
        std::vector<Field> list = fields(current());
        const Field &field = list[static_cast<std::size_t>(selected_[tab_])];
        const double value = std::round((*field.value + steps * field.step) / field.step) * field.step;
        *field.value = std::clamp(value, field.min, field.max);
        if (std::abs(*field.value) < 1e-12) {
            *field.value = 0.0;
        }
    }

    // Flips the sign of the selected field, for those whose range has both signs.
    void invert() {
        if (tab_ == kStateTab) {
            return;
        }
        std::vector<Field> list = fields(current());
        const Field &field = list[static_cast<std::size_t>(selected_[tab_])];
        if (field.min >= 0.0) {
            message_ = field.label + " cannot be negative";
        } else if (*field.value != 0.0) { // no -0.0
            *field.value = std::clamp(-*field.value, field.min, field.max);
        }
    }

    Element render() {
        const Snapshot snapshot = controller_.snapshot();
        sync_controller_message(snapshot);
        Element body = tab_ == kStateTab
                           ? render_state_tab(snapshot)
                           : hbox({render_params() | size(WIDTH, EQUAL, 44), separator(),
                                   vbox({render_status(snapshot), separator(), render_joint_table(snapshot)}) | flex});
        return vbox({render_tabs(), separator(), body | flex, separator(), text(message_) | bold, separator(),
                     render_help() | dim}) |
               border;
    }

    Element render_tabs() {
        Elements tabs;
        constexpr std::array<Action, 4> kTabs = {Action::TabChirp, Action::TabStepThighCalf, Action::TabStepHip,
                                                 Action::TabState};
        for (int i = 0; i < 4; ++i) {
            const std::string label = i == kStateTab ? "state" : std::string(excitation_name(kExcitationTypes[i]));
            Element tab = text(std::format(" {} [{}] ", label, hotkeys_.keys(kTabs[i])));
            tabs.push_back(i == tab_ ? tab | inverted | bold : tab);
        }
        tabs.push_back(filler());
        if (to_toml(config_) != saved_config_) {
            tabs.push_back(text(std::format(" unsaved config changes ({} saves) ", hotkeys_.keys(Action::SaveConfig))) |
                           color(Color::Yellow));
        }
        tabs.push_back(text(std::format("robot: {} ", robot_.name())));
        return hbox(std::move(tabs));
    }

    Element render_params() {
        ExcitationConfig &e = current();
        std::vector<Field> list = fields(e);
        Elements rows;
        for (std::size_t i = 0; i < list.size(); ++i) {
            const Field &field = list[i];
            Element row = hbox({text(field.label) | size(WIDTH, EQUAL, 16), text(format_value(*field.value)),
                                text(" " + std::string(field.unit)) | dim});
            rows.push_back(static_cast<int>(i) == selected_[tab_] ? row | inverted : row);
        }
        rows.push_back(separator());
        rows.push_back(text(std::format("samples  {} at {:.0f} Hz", num_samples(e), 1.0 / kDt)));
        const JointArray pose = first_pose(e);
        rows.push_back(text(std::format("1st pose {:+.2f} {:+.2f} {:+.2f} (FR)", pose[0], pose[1], pose[2])));
        if (auto error = check_targets(e, config_.common.limits)) {
            rows.push_back(paragraph("limits   " + *error) | color(Color::Red));
        } else {
            rows.push_back(text("limits   ok") | color(Color::Green));
        }
        return vbox(std::move(rows));
    }

    Element render_status(const Snapshot &s) {
        const CommStats comm = robot_.stats();
        const float progress =
            s.excite_duration > 0.0 ? static_cast<float>(std::min(s.excite_time / s.excite_duration, 1.0)) : 0.0f;
        Element phase = text(std::format(" {} ", phase_name(s.phase))) | bold;
        if (s.phase != Phase::Idle) {
            phase = phase | inverted;
        }
        return vbox({
            hbox({text("phase "), phase,
                  text(std::format("  {:.1f} s   run: {}{}", s.phase_time, excitation_name(s.excitation),
                                   s.aborted ? " (aborted)" : ""))}),
            hbox({text("excite "), gauge(progress) | flex,
                  text(std::format(" {:.1f} / {:.1f} s", s.excite_time, s.excite_duration))}),
            hbox({text("comm  "),
                  text(s.connected ? "connected" : "NO STATE") | color(s.connected ? Color::Green : Color::Red),
                  text(std::format("  rx {}  lost {}  tx {}", comm.received, comm.lost, comm.sent))}),
        });
    }

    Element render_joint_table(const Snapshot &s) {
        Elements rows;
        rows.push_back(text(std::format("{:<16}{:>9}{:>9}{:>9}{:>9}", "joint", "q", "target", "dq", "tau")) | bold);
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const bool show_target = s.phase != Phase::Idle && s.phase != Phase::Damp;
            rows.push_back(text(std::format("{:<16}{:>+9.3f}{:>9}{:>+9.2f}{:>+9.2f}", kJointNames[j], s.state.q[j],
                                            show_target ? std::format("{:+.3f}", s.target[j]) : "-", s.state.dq[j],
                                            s.state.tau[j])));
        }
        return vbox(std::move(rows));
    }

    Element render_state_tab(const Snapshot &s) {
        const CommStats comm = robot_.stats();
        Elements rows;
        rows.push_back(
            hbox({text("connection test: legs free, zero torque unless a run is active.  "),
                  text(s.connected ? "connected" : "NO STATE") | color(s.connected ? Color::Green : Color::Red),
                  text(std::format("  rx {}  lost {}  tx {}", comm.received, comm.lost, comm.sent))}));
        rows.push_back(separator());
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const Limits &lim = config_.common.limits[joint_type(j)];
            const double q = s.state.q[j];
            const bool inside = q >= lim[0] && q <= lim[1];
            const auto fraction = static_cast<float>(std::clamp((q - lim[0]) / (lim[1] - lim[0]), 0.0, 1.0));
            rows.push_back(hbox({
                text(std::format("{:<16}", kJointNames[j])),
                text(std::format("{:+.2f} ", lim[0])) | dim,
                gauge(fraction) | color(inside ? Color::Green : Color::Red) | size(WIDTH, EQUAL, 50),
                text(std::format(" {:+.2f}", lim[1])) | dim,
                text(std::format("   q {:+.3f}  dq {:+7.2f}  tau {:+6.2f}", q, s.state.dq[j], s.state.tau[j])),
            }));
        }
        rows.push_back(separator());
        constexpr std::array<std::string_view, 3> kAngles = {"roll", "pitch", "yaw"};
        for (std::size_t i = 0; i < kAngles.size(); ++i) {
            rows.push_back(
                text(std::format("IMU {:<12}{:+7.1f} deg", kAngles[i], s.state.rpy[i] * 180.0 / std::numbers::pi)));
        }
        return vbox(std::move(rows)) | yframe;
    }

    Element render_help() {
        auto key = [this](Action action, std::string_view help) {
            return std::format("{} {}", hotkeys_.keys(action), help);
        };
        const std::vector<std::string> parts = {
            key(Action::NextField, "next field"),
            key(Action::PrevField, "prev field"),
            key(Action::Increase, "+"),
            key(Action::Decrease, "-"),
            std::format("{}/{} x10", hotkeys_.keys(Action::IncreaseCoarse), hotkeys_.keys(Action::DecreaseCoarse)),
            key(Action::Invert, "invert sign"),
            std::format("{} then {} start", hotkeys_.keys(Action::Start), hotkeys_.keys(Action::Confirm)),
            key(Action::Abort, "ABORT"),
            key(Action::SaveConfig, "save config"),
            key(Action::ReloadConfig, "reload config"),
            key(Action::Quit, "quit"),
        };
        std::string out;
        for (const std::string &part : parts) {
            out += (out.empty() ? "" : " | ") + part;
        }
        return paragraph(out);
    }

    Controller &controller_;
    Session &session_;
    const Robot &robot_;
    Config &config_;
    std::filesystem::path config_path_;
    const Hotkeys &hotkeys_;
    std::string saved_config_; // the config file as last saved or loaded
    ScreenInteractive screen_;
    int tab_ = 0;
    std::array<int, 3> selected_{};
    std::optional<ExcitationType> armed_;
    bool quit_requested_ = false;
    std::string message_ = "ready";
    std::string last_controller_message_;
};

} // namespace

void run_tui(Controller &controller, Session &session, const Robot &robot, Config &config,
             const std::filesystem::path &config_path, const Hotkeys &hotkeys) {
    Tui(controller, session, robot, config, config_path, hotkeys).run();
}

} // namespace aliengo
