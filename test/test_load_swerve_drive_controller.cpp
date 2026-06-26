// Copyright (c) 2024, Swerve Drive Controller Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gmock/gmock.h>
#include <memory>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/utilities.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

TEST(TestLoadSwerveDriveController, load_controller)
{
  auto controller_manager = std::make_shared<controller_manager::ControllerManager>(
    std::make_unique<hardware_interface::ResourceManager>(
      ros2_control_test_assets::minimal_robot_urdf()),
    rclcpp::get_logger("test"));

  const std::string test_controller_type = "swerve_drive_controller/SwerveDriveController";

  // Check that the controller can be found via pluginlib
  ASSERT_EQ(
    controller_manager::ControllerManagerInterface::return_type::OK,
    controller_manager->load_controller("test_swerve_controller", test_controller_type));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
