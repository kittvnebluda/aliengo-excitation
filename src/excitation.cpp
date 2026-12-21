#include "excitation.h"

#include <cmath>
#include <format>
#include <numbers>

namespace aliengo {

double chirp(double t, double f0, double f1, double duration) {
    const double phase = 2.0 * std::numbers::pi * (f0 * t + ((f1 - f0) / (2.0 * duration)) * t * t);
    return std::sin(phase);
}

double steps(double t, double hold, const std::vector<double> &scales) {
    const auto k = static_cast<std::size_t>(std::floor(t / hold + 1e-9));
    const double sign = (k % 2 == 0) ? 1.0 : -1.0;
    return sign * scales[k % scales.size()];
}

std::size_t num_samples(const ExcitationConfig &excitation) {
    return static_cast<std::size_t>(excitation.duration / kDt + 1e-9);
}

double sample_time(std::size_t k) { return static_cast<double>(k) * kDt; }

double signal(const ExcitationConfig &excitation, double t) {
    if (is_step(excitation.type)) {
        return steps(t, excitation.hold, excitation.scales);
    }
    return chirp(t, excitation.f0, excitation.f1, excitation.duration);
}

JointArray target(const ExcitationConfig &excitation, double t) {
    const double s = signal(excitation, t);
    const JointArray center = mirrored_legs(excitation.center);
    const JointArray amplitude = mirrored_legs(excitation.amplitude);
    JointArray out{};
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        out[j] = center[j] + amplitude[j] * s;
    }
    return out;
}

JointArray first_pose(const ExcitationConfig &excitation) { return target(excitation, 0.0); }

std::optional<std::string> check_targets(const ExcitationConfig &excitation, const std::array<Limits, 3> &limits) {
    const std::size_t n = num_samples(excitation);
    for (std::size_t k = 0; k < n; ++k) {
        const JointArray q = target(excitation, sample_time(k));
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const Limits &lim = limits[joint_type(j)];
            if (q[j] < lim[0] || q[j] > lim[1]) {
                return std::format("{} target {:+.3f} at t = {:.3f} s is outside [{:+.3f}, {:+.3f}]", kJointNames[j],
                                   q[j], sample_time(k), lim[0], lim[1]);
            }
        }
    }
    return std::nullopt;
}

} // namespace aliengo
