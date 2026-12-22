#include "session.h"

#include <format>

namespace aliengo {

std::optional<std::string> Session::start(const ExcitationConfig &excitation, const std::filesystem::path &data_dir) {
    if (writer_) {
        return "the last run is not filed yet";
    }
    if (auto error = controller_.start(excitation)) {
        return error;
    }
    try {
        writer_ = std::make_unique<PartialWriter>(controller_.recording(), data_dir);
    } catch (const std::exception &error) {
        // no file to stream to: do not record without one
        controller_.abort(std::format("cannot write the recording: {}", error.what()));
        return std::format("cannot write the recording: {}", error.what());
    }
    return std::nullopt;
}

std::optional<std::string> Session::poll() {
    std::optional<RunResult> result = controller_.take_result();
    if (!result) {
        return std::nullopt;
    }
    std::unique_ptr<PartialWriter> writer = std::move(writer_);
    if (!writer) {
        return result->aborted ? std::optional<std::string>("aborted: " + result->reason) : std::nullopt;
    }
    try {
        if (result->aborted) {
            const std::filesystem::path path = writer->abort(result->reason);
            return std::format("aborted: {}; {} rows kept in {}", result->reason, result->recording.rows(),
                               path.string());
        }
        const std::filesystem::path path = writer->finish();
        return std::format("saved {} ({} rows)", path.string(), result->recording.rows());
    } catch (const std::exception &error) {
        return std::format("SAVE FAILED: {} (rows so far in {})", error.what(), writer->part_path().string());
    }
}

} // namespace aliengo
