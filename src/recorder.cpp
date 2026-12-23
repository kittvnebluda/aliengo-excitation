#include "recorder.h"

#include <algorithm>
#include <cstdlib>
#include <format>
#include <stdexcept>

#include <unistd.h>

#include "excitation.h"

namespace aliengo {

namespace {

void create_dir(const std::filesystem::path &dir) {
    if (std::filesystem::create_directories(dir)) {
        sync_dir(dir.parent_path());
    }
    chown_to_sudo_user(dir);
}

std::string toml_joint_list(const JointArray &values) {
    std::string out = "[";
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        out += (j ? ", " : "") + toml_float(values[j]);
    }
    return out + "]";
}

// The writer an exit() of the process flushes (only one run records at a time).
std::atomic<PartialWriter *> g_active_writer{nullptr};

void flush_active_writer_at_exit() {
    if (PartialWriter *writer = g_active_writer.load()) {
        writer->flush();
    }
}

} // namespace

Recording::Recording(const ExcitationConfig &excitation)
    : excitation_(excitation), buffer_(std::make_shared<Buffer>()) {
    buffer_->data.assign(num_samples(excitation) * kColumns, 0.0);
}

void Recording::record(std::size_t k, double wall_time, const JointArray &target, const RobotState &state) {
    if (k >= capacity()) {
        return;
    }
    double *row = &buffer_->data[k * kColumns];
    row[0] = sample_time(k);
    row[1] = wall_time;
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        row[2 + j] = state.q[j];
        row[2 + kNumJoints + j] = target[j];
        row[2 + 2 * kNumJoints + j] = state.dq[j];
        row[2 + 3 * kNumJoints + j] = state.tau[j];
    }
    // publish the row only once it is written
    if (k + 1 > buffer_->rows.load(std::memory_order_relaxed)) {
        buffer_->rows.store(k + 1, std::memory_order_release);
    }
}

std::vector<std::string> Recording::header() {
    std::vector<std::string> out = {"time", "wall_time"};
    for (std::string_view prefix : {"dof_pos", "des_dof_pos", "dof_vel", "tau_est"}) {
        for (std::string_view joint : kJointNames) {
            out.push_back(std::format("{}/{}", prefix, joint));
        }
    }
    return out;
}

std::string sidecar_toml(const Recording &recording, const std::string &extra) {
    const ExcitationConfig &e = recording.excitation();
    std::string out;
    out += std::format("excitation = \"{}\"\n", excitation_name(e.type));
    out += "joint_order = [";
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        out += std::format("{}\"{}\"", j ? ", " : "", kJointNames[j]);
    }
    out += "]\n";
    out += std::format("dt = {}\n", toml_float(kDt));
    out += std::format("kp = {}\n", toml_joint_list(same_legs(e.kp)));
    out += std::format("kd = {}\n", toml_joint_list(same_legs(e.kd)));
    out += std::format("center = {}\n", toml_joint_list(mirrored_legs(e.center)));
    out += std::format("amplitude = {}\n", toml_joint_list(mirrored_legs(e.amplitude)));
    const std::array<double, 3> &rpy = recording.imu_rpy();
    out += std::format("imu_rpy = [{}, {}, {}]  # roll, pitch, yaw [rad] at the run start\n", toml_float(rpy[0]),
                       toml_float(rpy[1]), toml_float(rpy[2]));
    out += extra;
    out += std::format("\n[{}]\n", excitation_name(e.type));
    out += to_toml(e);
    return out;
}

std::string recording_stem(ExcitationType type) {
    const auto now = std::chrono::floor<std::chrono::seconds>(std::chrono::system_clock::now());
    const auto local = std::chrono::zoned_time(std::chrono::current_zone(), now).get_local_time();
    return std::format("{}_{:%Y%m%d_%H%M%S}", excitation_name(type), local);
}

std::vector<std::filesystem::path> interrupted_recordings(const std::filesystem::path &data_dir) {
    std::vector<std::filesystem::path> out;
    std::error_code error;
    for (const auto &entry : std::filesystem::directory_iterator(data_dir / ".partial", error)) {
        if (entry.path().string().ends_with(".csv.part")) {
            out.push_back(entry.path());
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

PartialWriter::PartialWriter(const Recording &recording, const std::filesystem::path &data_dir)
    : recording_(recording), data_dir_(data_dir), partial_dir_(data_dir / ".partial"),
      stem_(recording_stem(recording.excitation().type)), part_(partial_dir_ / (stem_ + ".csv.part")),
      sidecar_(partial_dir_ / (stem_ + ".toml")) {
    create_dir(data_dir_);
    create_dir(partial_dir_);
    write_file_durably(sidecar_, sidecar_toml(recording_));
    file_ = std::fopen(part_.c_str(), "w");
    if (file_ == nullptr) {
        throw std::runtime_error(std::format("cannot write {}", part_.string()));
    }
    chown_to_sudo_user(part_);
    const std::vector<std::string> header = Recording::header();
    std::string line;
    for (std::size_t c = 0; c < header.size(); ++c) {
        line += (c ? "," : "") + header[c];
    }
    line += '\n';
    std::fputs(line.c_str(), file_);
    std::fflush(file_);
    ::fdatasync(::fileno(file_));
    sync_dir(partial_dir_); // the new .csv.part itself

    static const bool registered = std::atexit(flush_active_writer_at_exit) == 0;
    (void)registered;
    g_active_writer = this;
    thread_ = std::thread([this] {
        std::unique_lock lock(mutex_);
        // writes once more after a stop, also when the stop came before the thread ran
        for (bool stopping = false; !stopping;) {
            stopping = wake_.wait_for(lock, kFlushPeriod, [this] { return stop_; });
            write_pending_locked();
        }
    });
}

PartialWriter::~PartialWriter() {
    stop_thread();
    std::lock_guard lock(mutex_);
    close_locked();
}

void PartialWriter::stop_thread() {
    PartialWriter *self = this;
    g_active_writer.compare_exchange_strong(self, nullptr);
    {
        std::lock_guard lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable()) {
        thread_.join();
    }
}

void PartialWriter::write_pending_locked() {
    if (file_ == nullptr) {
        return;
    }
    const std::size_t rows = recording_.rows();
    if (rows == written_) {
        return;
    }
    std::string text;
    for (; written_ < rows; ++written_) {
        for (std::size_t c = 0; c < Recording::kColumns; ++c) {
            // shortest text that reads back to the same double
            std::format_to(std::back_inserter(text), "{}{}", c ? "," : "", recording_.at(written_, c));
        }
        text += '\n';
    }
    std::fwrite(text.data(), 1, text.size(), file_);
    std::fflush(file_);
    ::fdatasync(::fileno(file_));
}

void PartialWriter::close_locked() {
    if (file_ != nullptr) {
        std::fflush(file_);
        ::fsync(::fileno(file_)); // the rows since the last periodic sync, before the file is renamed
        std::fclose(file_);
        file_ = nullptr;
    }
}

void PartialWriter::flush() {
    std::lock_guard lock(mutex_);
    write_pending_locked();
}

std::filesystem::path PartialWriter::finish() {
    stop_thread();
    std::lock_guard lock(mutex_);
    write_pending_locked();
    if (file_ == nullptr || std::ferror(file_)) {
        throw std::runtime_error(std::format("cannot write {}", part_.string()));
    }
    close_locked();
    const std::filesystem::path csv = data_dir_ / (stem_ + ".csv");
    std::filesystem::rename(sidecar_, data_dir_ / (stem_ + ".toml"));
    std::filesystem::rename(part_, csv);
    sync_dir(data_dir_);
    sync_dir(partial_dir_);
    return csv;
}

std::filesystem::path PartialWriter::abort(const std::string &reason) {
    stop_thread();
    std::lock_guard lock(mutex_);
    write_pending_locked();
    close_locked();
    std::string escaped;
    for (char c : reason) {
        if (c == '"' || c == '\\') {
            escaped += '\\';
        }
        escaped += c;
    }
    const std::size_t rows = recording_.rows();
    const std::string extra =
        std::format("aborted = \"{}\"\nrows = {}  # of {}\naborted_at = {}  # excitation time [s]\n", escaped, rows,
                    recording_.capacity(), toml_float(rows ? recording_.at(rows - 1, 0) : 0.0));
    const std::filesystem::path csv = partial_dir_ / (stem_ + ".aborted.csv");
    write_file_durably(partial_dir_ / (stem_ + ".aborted.toml"), sidecar_toml(recording_, extra));
    std::filesystem::remove(sidecar_);
    std::filesystem::rename(part_, csv);
    sync_dir(partial_dir_);
    return csv;
}

} // namespace aliengo
