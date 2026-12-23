#include <doctest/doctest.h>

#include "controller.h"
#include "excitation.h"
#include "fake_robot.h"

#include <cmath>
#include <numbers>
#include <vector>

using namespace aliengo;

namespace {

ExcitationConfig short_chirp() {
    ExcitationConfig e = default_config().excitation(ExcitationType::Chirp);
    e.duration = 1.0;
    return e;
}

CommonConfig fast_common() {
    CommonConfig c;
    c.ramp_time = 0.5;
    c.settle_timeout = 1.0;
    c.stop_hold = 0.1;
    c.damp_time = 0.1;
    return c;
}

// Ticks the controller on the fake robot; returns the number of ticks until Idle (or max_ticks).
int run(Controller &controller, FakeRobot &robot, int max_ticks, bool fresh = true) {
    for (int i = 0; i < max_ticks; ++i) {
        RobotState state;
        robot.read(state);
        robot.step(controller.tick(state, fresh, i * kDt));
        if (controller.idle()) {
            return i;
        }
    }
    return max_ticks;
}

} // namespace

TEST_CASE("a run ramps, settles, records every sample and frees the legs") {
    FakeRobot robot;
    Controller controller(fast_common());
    run(controller, robot, 5); // connect
    REQUIRE_FALSE(controller.start(short_chirp()).has_value());
    CHECK(controller.snapshot().phase == Phase::Ramp);
    run(controller, robot, 5000);
    CHECK(controller.idle());
    CHECK_FALSE(controller.snapshot().aborted);

    std::optional<RunResult> result = controller.take_result();
    REQUIRE(result.has_value());
    CHECK_FALSE(result->aborted);
    const Recording &recording = result->recording;
    CHECK(recording.rows() == 500);
    CHECK(recording.at(0, 0) == 0.0);
    CHECK(recording.at(499, 0) == doctest::Approx(499 * kDt));
    // des_dof_pos of row 0 is the first pose; dof_pos follows it
    const JointArray pose = first_pose(short_chirp());
    CHECK(recording.at(0, 2 + kNumJoints) == doctest::Approx(pose[0]));
    CHECK(recording.at(0, 2) == doctest::Approx(pose[0]).epsilon(0.05));
    CHECK_FALSE(controller.take_result().has_value());
}

TEST_CASE("the recording's IMU orientation is the mean in Idle before the start") {
    Controller controller(fast_common());
    RobotState state;
    state.rpy = {0.125, -0.25, 3.1};
    controller.tick(state, true, 0.0);
    state.rpy[2] = -3.1; // across +-pi
    controller.tick(state, true, kDt);
    REQUIRE_FALSE(controller.start(short_chirp()).has_value());
    const std::array<double, 3> rpy = controller.recording().imu_rpy();
    CHECK(rpy[0] == doctest::Approx(0.125));
    CHECK(rpy[1] == doctest::Approx(-0.25));
    CHECK(std::abs(rpy[2]) == doctest::Approx(std::numbers::pi));
}

TEST_CASE("row k holds the state read on tick k and the target sent on it") {
    FakeRobot robot;
    Controller controller(fast_common());
    run(controller, robot, 5);
    REQUIRE_FALSE(controller.start(short_chirp()).has_value());
    // tick until the excitation records, keeping what each tick read and sent
    std::vector<double> read_q, sent_q;
    for (int i = 0; i < 5000 && controller.recording().rows() < 10; ++i) {
        RobotState state;
        robot.read(state);
        const std::size_t before = controller.recording().rows();
        const RobotCommand command = controller.tick(state, true, i * kDt);
        if (controller.recording().rows() > before) {
            read_q.push_back(state.q[1]);
            sent_q.push_back(command.q[1]);
        }
        robot.step(command);
    }
    const Recording recording = controller.recording();
    REQUIRE(recording.rows() == 10);
    for (std::size_t k = 0; k < 10; ++k) {
        CHECK(recording.at(k, 2 + 1) == read_q[k]);              // dof_pos/FR_thigh_joint
        CHECK(recording.at(k, 2 + kNumJoints + 1) == sent_q[k]); // des_dof_pos/FR_thigh_joint
    }
}

TEST_CASE("an abort damps, frees and reports the rows recorded so far") {
    FakeRobot robot;
    Controller controller(fast_common());
    run(controller, robot, 5);
    REQUIRE_FALSE(controller.start(short_chirp()).has_value());
    run(controller, robot, 400); // into the excitation
    controller.abort("test");
    RobotState state;
    robot.read(state);
    robot.step(controller.tick(state, true, 0.0));
    CHECK(controller.snapshot().phase == Phase::Damp);
    run(controller, robot, 1000);
    CHECK(controller.idle());
    CHECK(controller.snapshot().aborted);
    std::optional<RunResult> result = controller.take_result();
    REQUIRE(result.has_value());
    CHECK(result->aborted);
    CHECK(result->reason == "test");
    CHECK(result->recording.rows() > 0);
    CHECK(result->recording.rows() < 500);
}

TEST_CASE("communication loss aborts") {
    FakeRobot robot;
    Controller controller(fast_common());
    run(controller, robot, 5);
    REQUIRE_FALSE(controller.start(short_chirp()).has_value());
    run(controller, robot, 1000, false);
    CHECK(controller.snapshot().message.find("communication lost") != std::string::npos);
    CHECK(controller.take_result()->aborted);
}

TEST_CASE("an unreachable first pose aborts after the settle timeout") {
    FakeRobot robot;
    Controller controller(fast_common());
    run(controller, robot, 5);
    ExcitationConfig e = short_chirp();
    e.kp = {0.0, 0.0, 0.0}; // no stiffness, the legs never get there
    REQUIRE_FALSE(controller.start(e).has_value());
    run(controller, robot, 5000);
    CHECK(controller.snapshot().message.find("first pose not reached") != std::string::npos);
    const std::optional<RunResult> result = controller.take_result();
    REQUIRE(result.has_value());
    CHECK(result->aborted);
    CHECK(result->recording.rows() == 0);
}

TEST_CASE("start is refused without state and outside the limits") {
    FakeRobot robot;
    Controller controller(fast_common());
    CHECK(controller.start(short_chirp()).has_value()); // nothing received yet
    run(controller, robot, 5);
    ExcitationConfig e = short_chirp();
    e.center[2] = -3.0;
    CHECK(controller.start(e).has_value());
    CHECK(controller.idle());
}
