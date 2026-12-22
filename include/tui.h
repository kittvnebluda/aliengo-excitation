#pragma once

#include <filesystem>

#include "config.h"
#include "controller.h"
#include "hotkeys.h"
#include "robot.h"
#include "session.h"

namespace aliengo {

// Runs the TUI until quit (once the controller is idle) or a terminal signal; runs end up filed by the session.
void run_tui(Controller &controller, Session &session, const Robot &robot, Config &config,
             const std::filesystem::path &config_path, const Hotkeys &hotkeys);

} // namespace aliengo
