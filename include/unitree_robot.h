#pragma once

#include <memory>

#include "robot.h"

namespace aliengo {

// The Aliengo through unitree_legged_sdk's low-level UDP interface (192.168.123.10:8007, as its examples).
// power_protect 1..10 applies Safety::PowerProtect at that level, 0 disables it.
std::unique_ptr<Robot> make_unitree_robot(int power_protect);

// Non-null while the SDK's Safety::PowerProtect runs: it calls exit() when it trips, so an exit handler can tell why
// the process ended.
const char *unitree_exit_reason();

} // namespace aliengo
