#pragma once

#include <filesystem>

#include "config.h"
#include "controller.h"
#include "hotkeys.h"
#include "robot.h"

namespace aliengo {

// Runs the TUI until quit (once the controller is idle) or a terminal signal; finished recordings are saved from it.
void run_tui(Controller &controller, const Robot &robot, Config &config, const std::filesystem::path &config_path,
             const Hotkeys &hotkeys);

} // namespace aliengo
