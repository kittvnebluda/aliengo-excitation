#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "config.h"
#include "controller.h"
#include "recorder.h"

namespace aliengo {

// Runs on the UI thread: starts runs on the controller and streams each to disk with a PartialWriter, then files it
// when the run ends: data_dir/<stem>.csv when complete, data_dir/.partial/<stem>.aborted.csv when aborted.
class Session {
  public:
    explicit Session(Controller &controller) : controller_(controller) {}

    // Starts a run whose files go to data_dir; returns the reason it cannot start, or nullopt on success.
    std::optional<std::string> start(const ExcitationConfig &excitation, const std::filesystem::path &data_dir);
    // Files a run that ended since the last call; returns a message for the user, or nullopt when nothing ended.
    std::optional<std::string> poll();

  private:
    Controller &controller_;
    std::unique_ptr<PartialWriter> writer_;
};

} // namespace aliengo
