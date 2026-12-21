// aliengo-excitation: records pos, vel and tau of excitation runs on a hung-up Aliengo for PACE (pace-mjlab).

#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <format>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "config.h"
#include "controller.h"
#include "fake_robot.h"
#include "hotkeys.h"
#include "recorder.h"
#include "tui.h"

#ifdef ALIENGO_WITH_SDK
#include "unitree_robot.h"
#endif

namespace {

using namespace aliengo;

std::atomic<int> g_signal{0};

// Hangup (ssh lost), Ctrl+C, kill: the TUI loop ends and main frees the legs before exiting.
void on_signal(int signal) { g_signal = signal; }

constexpr const char *kUsage = R"(usage: aliengo_excitation [--config PATH] [--hotkeys PATH] [--fake]

  --config PATH   excitation config (default config/excitations.toml)
  --hotkeys PATH  TUI hotkeys (default config/tui.toml)
  --fake          simulated robot instead of the unitree_legged_sdk one, to try the TUI without hardware
  --write-default-config PATH  write the built-in defaults (from pace-mjlab) to PATH and exit

Low level control: the robot must be hung up, with its legs free.
)";

struct Args {
    std::filesystem::path config = "config/excitations.toml";
    std::filesystem::path hotkeys = "config/tui.toml";
    bool fake = false;
    std::optional<std::filesystem::path> write_default;
};

std::optional<Args> parse_args(int argc, char **argv) {
    Args args;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::optional<std::string> {
            if (i + 1 >= argc) {
                return std::nullopt;
            }
            return argv[++i];
        };
        if (arg == "--fake") {
            args.fake = true;
        } else if (arg == "--config" || arg == "--hotkeys" || arg == "--write-default-config") {
            const std::optional<std::string> path = value();
            if (!path) {
                return std::nullopt;
            }
            if (arg == "--config") {
                args.config = *path;
            } else if (arg == "--hotkeys") {
                args.hotkeys = *path;
            } else {
                args.write_default = *path;
            }
        } else {
            return std::nullopt;
        }
    }
    return args;
}

} // namespace

int main(int argc, char **argv) {
    const std::optional<Args> args = parse_args(argc, argv);
    if (!args) {
        std::cerr << kUsage;
        return 2;
    }
    if (args->write_default) {
        save_config(default_config(), *args->write_default);
        std::cout << "wrote " << args->write_default->string() << "\n";
        return 0;
    }

    Config config;
    std::optional<Hotkeys> hotkeys;
    try {
        config = load_config(args->config);
        hotkeys = Hotkeys::load(args->hotkeys);
    } catch (const std::exception &error) {
        std::cerr << error.what() << "\n";
        return 1;
    }

    std::unique_ptr<Robot> robot;
    if (args->fake) {
        robot = std::make_unique<FakeRobot>();
    } else {
#ifdef ALIENGO_WITH_SDK
        std::cout << "Low-level control of the Aliengo. Make sure it is hung up with its legs free.\n"
                  << "Press Enter to continue...\n";
        std::cin.ignore();
        robot = make_unitree_robot(config.common.power_protect);
#else
        std::cerr << "built without the unitree_legged_sdk backend (ALIENGO_WITH_SDK=OFF): use --fake\n";
        return 1;
#endif
    }

    std::signal(SIGHUP, on_signal);
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::signal(SIGPIPE, SIG_IGN); // writing to a lost ssh terminal must not kill the control loop

    Controller controller(config.common);
    const auto t0 = std::chrono::steady_clock::now();
    Robot &r = *robot;
    robot->start([&controller, &r, t0] {
        RobotState state;
        const bool fresh = r.read(state);
        const double wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        r.write(controller.tick(state, fresh, wall_time));
    });

    run_tui(controller, *robot, config, args->config, *hotkeys);

    // The TUI is gone (quit, ssh hangup or a signal): free the legs before stopping the control loop.
    controller.abort(g_signal ? std::format("signal {}", g_signal.load()) : "TUI closed");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!controller.idle() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    // a run that finished before the TUI went away is complete: keep it
    if (std::optional<Recording> recording = controller.take_finished()) {
        try {
            std::cerr << "saved " << save_recording(*recording, config.common.data_dir).string() << "\n";
        } catch (const std::exception &error) {
            std::cerr << "save failed: " << error.what() << "\n";
        }
    }
    robot->stop();
    return 0;
}
