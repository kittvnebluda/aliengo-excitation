#include <doctest/doctest.h>

#include "excitation.h"

using namespace aliengo;

// Reference values from pace-mjlab's excitation.py (chirp(t, 0.1, 2.0, 20.0) and steps(t, 1.0, [1, 0.4, 0.8, 0.6])).
TEST_CASE("chirp and steps match excitation.py") {
    const double ts[] = {0.0, 0.37, 1.234, 7.5, 19.998};
    const double chirps[] = {0.0, 0.26994493179961015, 0.9424264762467521, 0.4713967368259969, -0.025128902015100086};
    for (int i = 0; i < 5; ++i) {
        CHECK(chirp(ts[i], 0.1, 2.0, 20.0) == doctest::Approx(chirps[i]).epsilon(1e-9));
    }
    const double step_ts[] = {0.0, 0.5, 1.0, 1.7, 2.0, 3.9, 4.0, 5.2};
    const double levels[] = {1.0, 1.0, -0.4, -0.4, 0.8, -0.6, 1.0, -0.4};
    for (int i = 0; i < 8; ++i) {
        CHECK(steps(step_ts[i], 1.0, {1.0, 0.4, 0.8, 0.6}) == doctest::Approx(levels[i]));
    }
}

TEST_CASE("steps change level on the exact sample") {
    // 500 * kDt is not exactly 1.0 in floating point
    CHECK(steps(sample_time(499), 1.0, {1.0, 0.4}) == 1.0);
    CHECK(steps(sample_time(500), 1.0, {1.0, 0.4}) == -0.4);
}

TEST_CASE("targets are mirrored on the left hips and start at the first pose") {
    const Config config = default_config();
    const ExcitationConfig &chirp_cfg = config.excitation(ExcitationType::Chirp);
    CHECK(num_samples(chirp_cfg) == 10000);
    const JointArray pose = first_pose(chirp_cfg);
    CHECK(pose[0] == doctest::Approx(-0.45)); // FR hip
    CHECK(pose[3] == doctest::Approx(0.45));  // FL hip
    CHECK(pose[2] == doctest::Approx(-1.7));  // FR calf

    const ExcitationConfig &hip = config.excitation(ExcitationType::StepHip);
    const JointArray step_pose = first_pose(hip);
    CHECK(step_pose[0] == doctest::Approx(-0.5 - 0.15)); // center + amplitude * scales[0]
    CHECK(step_pose[9] == doctest::Approx(0.5 + 0.15));  // RL hip mirrored
    CHECK(step_pose[1] == doctest::Approx(0.6));
}

TEST_CASE("default excitations stay inside the joint limits, a wide one does not") {
    Config config = default_config();
    for (const ExcitationConfig &e : config.excitations) {
        CHECK_FALSE(check_targets(e, config.common.limits).has_value());
    }
    ExcitationConfig &e = config.excitation(ExcitationType::Chirp);
    e.amplitude[0] = 1.0;
    CHECK(check_targets(e, config.common.limits).has_value());
}
