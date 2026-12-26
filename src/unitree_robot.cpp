#include "unitree_robot.h"

#include <atomic>

#include "config.h"
#include "unitree_legged_sdk/unitree_legged_sdk.h" // IWYU pragma: keep (umbrella header)

namespace aliengo {

namespace {

namespace sdk = UNITREE_LEGGED_SDK;

constexpr std::uint16_t kLocalPort = 8082;
constexpr std::uint16_t kTargetPort = 8007;
constexpr char kTargetIp[] = "192.168.123.10";
// Aliengo low-level packet sizes, from the SDK's aliengo examples.
constexpr int kLowCmdLength = 610;
constexpr int kLowStateLength = 771;
constexpr std::uint8_t kServoMode = 0x0A;

std::atomic<const char *> g_exit_reason{nullptr};

class UnitreeRobot : public Robot {
  public:
    explicit UnitreeRobot(int power_protect)
        : power_protect_(power_protect), safe_(sdk::LeggedType::Aliengo),
          udp_(kLocalPort, kTargetIp, kTargetPort, kLowCmdLength, kLowStateLength) {
        udp_.InitCmdData(cmd_);
        cmd_.levelFlag = sdk::LOWLEVEL;
        sdk::InitEnvironment();
    }

    ~UnitreeRobot() override { stop(); }

    void start(std::function<void()> tick) override {
        tick_ = std::move(tick);
        control_ = std::make_unique<sdk::LoopFunc>("control_loop", kDt, boost::bind(&UnitreeRobot::control, this));
        send_ = std::make_unique<sdk::LoopFunc>("udp_send", kDt, 3, boost::bind(&UnitreeRobot::send, this));
        recv_ = std::make_unique<sdk::LoopFunc>("udp_recv", kDt, 3, boost::bind(&UnitreeRobot::recv, this));
        send_->start();
        recv_->start();
        control_->start();
    }

    void stop() override {
        // control first, so the last command it set keeps being sent until the UDP loops stop
        for (auto *loop : {&control_, &send_, &recv_}) {
            if (*loop) {
                (*loop)->shutdown();
                loop->reset();
            }
        }
    }

    bool read(RobotState &state) override {
        udp_.GetRecv(low_state_);
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            const sdk::MotorState &motor = low_state_.motorState[j];
            state.q[j] = motor.q;
            state.dq[j] = motor.dq;
            state.tau[j] = motor.tauEst;
        }
        for (std::size_t i = 0; i < state.rpy.size(); ++i) {
            state.rpy[i] = low_state_.imu.rpy[i];
        }
        const std::uint64_t received = udp_.udpState.RecvCount;
        const bool fresh = received != last_received_;
        last_received_ = received;
        received_ = received;
        lost_ = udp_.udpState.RecvLoseError;
        return fresh;
    }

    void write(const RobotCommand &command) override {
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            sdk::MotorCmd &motor = cmd_.motorCmd[j];
            motor.mode = kServoMode;
            switch (command.mode) {
            case CommandMode::Free:
                motor.q = sdk::PosStopF;
                motor.dq = sdk::VelStopF;
                motor.Kp = 0.0f;
                motor.Kd = 0.0f;
                motor.tau = 0.0f;
                break;
            case CommandMode::Damping:
                motor.q = sdk::PosStopF;
                motor.dq = 0.0f;
                motor.Kp = 0.0f;
                motor.Kd = static_cast<float>(command.kd[j]);
                motor.tau = 0.0f;
                break;
            case CommandMode::Position:
                motor.q = static_cast<float>(command.q[j]);
                motor.dq = static_cast<float>(command.dq[j]);
                motor.Kp = static_cast<float>(command.kp[j]);
                motor.Kd = static_cast<float>(command.kd[j]);
                motor.tau = static_cast<float>(command.tau[j]);
                break;
            }
        }
        if (power_protect_ > 0) {
            // PowerProtect prints "Error: Power Protection." and calls exit() when it trips
            g_exit_reason = "unitree_legged_sdk power protection tripped (Safety::PowerProtect, power_protect in the "
                            "config): the SDK called exit()";
            safe_.PowerProtect(cmd_, low_state_, power_protect_);
            g_exit_reason = nullptr;
        }
        udp_.SetSend(cmd_);
        sent_ = udp_.udpState.SendCount;
    }

    CommStats stats() const override { return {.received = received_, .lost = lost_, .sent = sent_}; }
    const char *name() const override { return "unitree"; }

  private:
    void control() { tick_(); }
    void send() { udp_.Send(); }
    void recv() { udp_.Recv(); }

    int power_protect_;
    sdk::Safety safe_;
    sdk::UDP udp_;
    sdk::LowCmd cmd_ = {};
    sdk::LowState low_state_ = {};
    std::function<void()> tick_;
    std::unique_ptr<sdk::LoopFunc> control_, send_, recv_;
    std::uint64_t last_received_ = 0;
    std::atomic<std::uint64_t> received_{0}, lost_{0}, sent_{0};
};

} // namespace

std::unique_ptr<Robot> make_unitree_robot(int power_protect) { return std::make_unique<UnitreeRobot>(power_protect); }

const char *unitree_exit_reason() { return g_exit_reason.load(); }

} // namespace aliengo
