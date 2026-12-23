#include <rcutils/logging.h>

#include <chrono>
#include <string>
#include <thread>
#include <tuple>

#include "direct_hardware_fixture.hpp"
#include "problem_capture.hpp"

namespace dynamixel_ros_control::test {

// A failure on the cyclic path repeats at the control rate, so it is reported once per second
using LoggingTest = DirectHardwareTest;

TEST_F(LoggingTest, DebugOnOneComponentLeavesTheOthersAlone)
{
  initComponent("athena_flipper_interface");
  params_.hardware_info.hardware_parameters["debug"] = "true";
  ASSERT_EQ(hardware_->init(params_), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(rcutils_logging_get_logger_effective_level("dynamixel_ros_control.athena_flipper_interface"),
            RCUTILS_LOG_SEVERITY_DEBUG);
  EXPECT_NE(rcutils_logging_get_logger_effective_level("dynamixel_ros_control.athena_arm_interface"),
            RCUTILS_LOG_SEVERITY_DEBUG)
      << "debug on the flippers switched the arm to DEBUG too";
}

TEST_F(LoggingTest, AModeSwitchLogsWhereItsTimeWent)
{
  startComponent("athena_arm_interface");
  const ProblemCapture capture(RCUTILS_LOG_SEVERITY_INFO);
  ASSERT_EQ(hardware_->perform_command_mode_switch({"arm_joint_1/velocity", "arm_joint_2/velocity"}, {}),
            hardware_interface::return_type::OK);
  EXPECT_FALSE(capture.loggerOf("changed the mode of 2 joint(s) (").empty())
      << "the timing of a mode switch did not name its mode changes";
  EXPECT_FALSE(capture.loggerOf("group reads").empty()) << "the timing of a mode switch did not name its transfers";
}

TEST_F(LoggingTest, AFailingBusIsReportedOncePerSecond)
{
  startComponent("athena_flipper_interface");
  const ProblemCapture capture;
  MockDynamixelManager::instance().setGlobalCommunicationError(true);
  // Below the consecutive error threshold, so every cycle still returns OK
  cycles(10);
  MockDynamixelManager::instance().setGlobalCommunicationError(false);
  // One line for the failed read. The sync write carries no status, so it does not fail.
  EXPECT_EQ(capture.count(), 1u) << "a failing bus logged at the control rate, or not at all";
  EXPECT_FALSE(capture.loggerOf("Sync read failed").empty()) << "the failed read was not reported";
}

TEST_F(LoggingTest, AStallWhileActiveIsReportedAsBusSilence)
{
  startComponent("athena_flipper_interface");
  const ProblemCapture capture;
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  cycles(1);
  EXPECT_FALSE(capture.loggerOf("The bus was silent for").empty())
      << "a stall past the watchdog window went unreported";
}

TEST_F(LoggingTest, AReconnectIsNotReportedAsBusSilence)
{
  startComponent("athena_flipper_interface");
  ASSERT_EQ(hardware_->on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  ASSERT_EQ(hardware_->on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  const ProblemCapture capture;
  cycles(1);
  EXPECT_TRUE(capture.loggerOf("The bus was silent for").empty())
      << "the time without a watchdog armed was reported as a stall";
}

TEST_F(LoggingTest, ACommandWithoutARawValueIsReportedOnce)
{
  startComponent("athena_flipper_interface");
  startInterface("flipper_fl_joint/position", 0.0);
  cycles(2);
  const ProblemCapture capture;
  setCommand("flipper_fl_joint/position", 1e15);
  cycles(10);
  EXPECT_EQ(capture.count(), 1u) << "an unencodable command logged at the control rate";
}

TEST_F(LoggingTest, AControlModeThatCannotBeReadIsReported)
{
  initComponent("athena_flipper_interface");
  ASSERT_EQ(hardware_->init(params_), hardware_interface::CallbackReturn::SUCCESS);
  std::ignore = hardware_->on_export_state_interfaces();
  std::ignore = hardware_->on_export_command_interfaces();
  ASSERT_EQ(hardware_->on_configure(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  configured_ = true;
  const auto motor = MockDynamixelManager::instance().getMotor(FLIPPER_FL_ID);
  motor->setRegisterReadFaultCount("operating_mode", 100);
  const ProblemCapture capture;
  EXPECT_EQ(hardware_->on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  EXPECT_FALSE(capture.loggerOf("attempts. Aborting activation").empty())
      << "the last failed control mode read was not logged";
}

TEST_F(LoggingTest, AnLedFailureNamesItsComponent)
{
  startComponent("athena_flipper_interface");
  const ProblemCapture capture;
  MockDynamixelManager::instance().setSyncWriteTransmissionFailure(true);
  EXPECT_EQ(hardware_->on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  MockDynamixelManager::instance().setSyncWriteTransmissionFailure(false);
  configured_ = false;
  EXPECT_EQ(capture.loggerOf("Failed to write LED colors"), "dynamixel_ros_control.athena_flipper_interface");
}

class PowerCutLoggingTest : public LoggingTest
{
protected:
  void TearDown() override
  {
    MockDynamixelManager::instance().setGlobalCommunicationError(false);
    LoggingTest::TearDown();
  }

  void initFlippers()
  {
    initComponent("athena_flipper_interface");
    ASSERT_EQ(hardware_->init(params_), hardware_interface::CallbackReturn::SUCCESS);
    std::ignore = hardware_->on_export_state_interfaces();
    std::ignore = hardware_->on_export_command_interfaces();
  }
};

// A start with the power off is one fault, so it must not log one per servo and ping attempt
TEST_F(PowerCutLoggingTest, AStartWithThePowerOffIsOneLine)
{
  initFlippers();
  MockDynamixelManager::instance().setGlobalCommunicationError(true);
  const ProblemCapture capture;
  EXPECT_EQ(hardware_->on_configure(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::FAILURE);
  EXPECT_FALSE(capture.loggerOf("is the power off?").empty()) << "the silent bus was not reported";
  EXPECT_EQ(capture.count(), 2u) << "expected the silent bus and the failed configure, nothing per servo";
}

TEST_F(PowerCutLoggingTest, OneSilentServoOnAnAnsweringBusIsReportedByName)
{
  initFlippers();
  MockDynamixelManager::instance().getMotor(FLIPPER_FL_ID)->setCommunicationFault(CommunicationFault::DISCONNECTED);
  const ProblemCapture capture;
  EXPECT_EQ(hardware_->on_configure(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::FAILURE);
  EXPECT_FALSE(capture.loggerOf("'flipper_fl_joint' (ID " + std::to_string(FLIPPER_FL_ID) + ") does not answer").empty())
      << "the one silent servo was not named";
  EXPECT_TRUE(capture.loggerOf("is the power off?").empty()) << "one silent servo was taken for a silent bus";
}

}  // namespace dynamixel_ros_control::test
