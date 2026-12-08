// Copyright (c) 2024 Team Hector, TU Darmstadt
// SPDX-License-Identifier: BSD-3-Clause

#include "test_hardware_interface_common.hpp"

namespace dynamixel_ros_control::test {

// ============================================================================
// LED Color Tests
// ============================================================================

TEST_F(HardwareInterfaceTest, LED_MagentaWhenActiveAndTorqueOnWithoutController)
{
  // Hardware interface is active with torque on by default (torque_on_startup: true), and nothing commands the arm
  std::this_thread::sleep_for(500ms);  // Allow time for LED update

  for (uint8_t id : ARM_MOTOR_IDS) {
    verifyLEDColor(id, COLOR_MAGENTA_R, COLOR_MAGENTA_G, COLOR_MAGENTA_B);
  }
}

// An e-stop of the controller manager stops the controllers, and the LEDs must show the joints only held
TEST_F(HardwareInterfaceTest, LED_BlueWhileAControllerCommandsAndMagentaOnceItStops)
{
  ASSERT_TRUE(loadAndActivateController("arm_position_controller"));
  for (uint8_t id : ARM_MOTOR_IDS) {
    verifyLEDColor(id, COLOR_BLUE_R, COLOR_BLUE_G, COLOR_BLUE_B);
  }

  ASSERT_TRUE(switch_controllers({}, {"arm_position_controller"}));
  for (uint8_t id : ARM_MOTOR_IDS) {
    verifyLEDColor(id, COLOR_MAGENTA_R, COLOR_MAGENTA_G, COLOR_MAGENTA_B);
  }
}

TEST_F(HardwareInterfaceTest, LED_WhiteWhenHardwareInterfaceInactive)
{
  // Test that LED is white when hardware interface is deactivated (inactive state)
  // White indicates the hardware interface is not active (safe but not operational)

  // 1. Verify initial state. The LED should be magenta (active, torque on, no controller)
  std::this_thread::sleep_for(300ms);
  for (uint8_t id : ARM_MOTOR_IDS) {
    verifyLEDColor(id, COLOR_MAGENTA_R, COLOR_MAGENTA_G, COLOR_MAGENTA_B);
  }

  // 2. Deactivate the hardware interface
  EXPECT_TRUE(
      setHardwareComponentState("athena_arm_interface", lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive"))
      << "Hardware interface deactivation should succeed";

  // 3. Wait for LED update
  std::this_thread::sleep_for(500ms);

  // 4. Verify LED is white (inactive state)
  for (uint8_t id : ARM_MOTOR_IDS) {
    verifyLEDColor(id, COLOR_WHITE_R, COLOR_WHITE_G, COLOR_WHITE_B);
  }
}

TEST_F(HardwareInterfaceTest, LED_MagentaAfterReactivation)
{
  // Test that LED leaves white after hardware interface is reactivated

  // 1. Deactivate the hardware interface
  ASSERT_TRUE(
      setHardwareComponentState("athena_arm_interface", lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive"))
      << "Deactivation should succeed";

  std::this_thread::sleep_for(300ms);

  // Verify LED is white
  verifyLEDColor(ARM_JOINT_1_ID, COLOR_WHITE_R, COLOR_WHITE_G, COLOR_WHITE_B);

  // 2. Reactivate the hardware interface
  EXPECT_TRUE(
      setHardwareComponentState("athena_arm_interface", lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active"))
      << "Reactivation should succeed";

  std::this_thread::sleep_for(500ms);

  // 3. Verify LED is magenta (active state with torque on, torque_on_startup: true, no controller)
  for (uint8_t id : ARM_MOTOR_IDS) {
    verifyLEDColor(id, COLOR_MAGENTA_R, COLOR_MAGENTA_G, COLOR_MAGENTA_B);
  }
}

}  // namespace dynamixel_ros_control::test
