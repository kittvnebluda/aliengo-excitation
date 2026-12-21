#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "config.h"
#include "joints.h"

namespace aliengo {

// Ports of pace-mjlab's excitation.py, in [-1, 1].
// Linear chirp from f0 to f1 [Hz] over duration [s].
double chirp(double t, double f0, double f1, double duration);
// Steps held for hold [s]: the k-th level is (-1)^k * scales[k % scales.size()].
double steps(double t, double hold, const std::vector<double> &scales);

// Samples of an excitation: t_k = k * kDt for k < num_samples, i.e. linspace(0, (n - 1) * kDt, n).
std::size_t num_samples(const ExcitationConfig &excitation);
double sample_time(std::size_t k);

double signal(const ExcitationConfig &excitation, double t);
// Joint targets in joint order: center + amplitude * signal, mirrored on the left hips.
JointArray target(const ExcitationConfig &excitation, double t);
JointArray first_pose(const ExcitationConfig &excitation);

// The first sample whose target leaves the joint limits, as a message; nullopt when the whole excitation is inside.
std::optional<std::string> check_targets(const ExcitationConfig &excitation, const std::array<Limits, 3> &limits);

} // namespace aliengo
