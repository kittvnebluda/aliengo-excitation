// aliengo-excitation: records pos, vel and tau of excitation runs on a hung-up Aliengo for PACE (pace-mjlab).

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <tuple>

#include <termios.h>
#include <unistd.h>

#include "config.h"
#include "controller.h"
#include "fake_robot.h"
#include "hotkeys.h"
#include "recorder.h"
#include "session.h"
#include "tui.h"

#ifdef ALIENGO_WITH_SDK
#include "unitree_robot.h"
#endif

namespace {

using namespace aliengo;

std::atomic<int> g_signal{0};

// Hangup (ssh lost), Ctrl+C, kill: the TUI loop ends and main frees the legs before exiting.
void on_signal(int signal) { g_signal = signal; }

// The terminal as it was before the TUI, for an exit() while the TUI runs (e.g. the SDK's PowerProtect): FTXUI only
// restores it when its loop ends.
termios g_termios;
bool g_have_termios = false;
std::atomic<bool> g_tui_active{false};
std::string g_partial_dir; // where the streamed recording is

void restore_terminal_at_exit() {
    if (!g_tui_active.exchange(false)) {
        return;
    }
    constexpr char kRestore[] = "\x1b[?1000l\x1b[?1002l\x1b[?1003l\x1b[?1006l\x1b[?1015l" // mouse reports off
                                "\x1b[?25h\x1b[?1049l\x1b[?7h\r\n";                       // cursor, main screen, wrap
    std::ignore = ::write(STDOUT_FILENO, kRestore, sizeof(kRestore) - 1);
    if (g_have_termios) {
        ::tcsetattr(STDIN_FILENO, TCSANOW, &g_termios);
    }
    const char *reason = nullptr;
#ifdef ALIENGO_WITH_SDK
    reason = unitree_exit_reason();
#endif
    std::fprintf(stderr,
                 "aliengo_excitation: exited while the TUI was running: %s\n"
                 "the rows recorded so far are in %s (*.csv.part)\n",
                 reason ? reason : "exit() called from inside the program", g_partial_dir.c_str());
}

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

    Session session(controller);
    g_partial_dir = (std::filesystem::path(config.common.data_dir) / ".partial").string();
    g_have_termios = ::tcgetattr(STDIN_FILENO, &g_termios) == 0;
    std::atexit(restore_terminal_at_exit);
    g_tui_active = true;
    run_tui(controller, session, *robot, config, args->config, *hotkeys);
    g_tui_active = false;

    // The TUI is gone (quit, ssh hangup or a signal): free the legs before stopping the control loop.
    controller.abort(g_signal ? std::format("signal {}", g_signal.load()) : "TUI closed");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!controller.idle() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    // file the run that was going on: complete (it finished before the TUI went away) or aborted
    if (std::optional<std::string> message = session.poll()) {
        std::cerr << *message << "\n";
    }
    robot->stop();
    return 0;
}
