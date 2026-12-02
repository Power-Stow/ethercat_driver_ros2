// Copyright 2026 Power Stow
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

#include <gtest/gtest.h>

#include <cmath>

#include "ethercat_driver/ethercat_driver.hpp"

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>

namespace ethercat_driver
{

// on_activate() resets the commands before it requests the master, which a test has no access to,
// so the reset is called directly.
class TestHelperEthercatDriverCommands : public EthercatDriver
{
public:
  using EthercatDriver::hw_gpio_commands_;
  using EthercatDriver::hw_sensor_commands_;
  using EthercatDriver::reset_commands;
};

}  // namespace ethercat_driver

namespace
{

// Without an ec_module, on_init() loads no slave and only sizes the command storage.
constexpr char kUrdf[] =
  R"(
<robot name="command_release">
  <link name="base_link"/>
  <ros2_control name="ethercat" type="system">
    <hardware>
      <plugin>ethercat_driver/EthercatDriver</plugin>
    </hardware>
    <gpio name="digital_io">
      <state_interface name="input_1"/>
      <command_interface name="output_1"/>
      <command_interface name="output_2"/>
    </gpio>
    <sensor name="encoder">
      <state_interface name="position"/>
      <command_interface name="reset"/>
    </sensor>
  </ros2_control>
</robot>
)";

class EthercatDriverCommandRelease : public ::testing::Test
{
protected:
  void SetUp() override
  {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = hardware_interface::parse_control_resources_from_urdf(kUrdf).at(0);
    ASSERT_EQ(driver_.on_init(params), hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(driver_.hw_gpio_commands_.size(), 1u);
    ASSERT_EQ(driver_.hw_gpio_commands_[0].size(), 2u);
    ASSERT_EQ(driver_.hw_sensor_commands_.size(), 1u);
    ASSERT_EQ(driver_.hw_sensor_commands_[0].size(), 1u);

    driver_.hw_gpio_commands_[0][0] = 1.0;
    driver_.hw_gpio_commands_[0][1] = 1.0;
    driver_.hw_sensor_commands_[0][0] = 1.0;
  }

  ethercat_driver::TestHelperEthercatDriverCommands driver_;
};

}  // namespace

TEST_F(EthercatDriverCommandRelease, released_gpio_command_returns_to_nan)
{
  ASSERT_EQ(
    driver_.perform_command_mode_switch({}, {"digital_io/output_1"}),
    hardware_interface::return_type::OK);

  EXPECT_TRUE(std::isnan(driver_.hw_gpio_commands_[0][0]));
  EXPECT_DOUBLE_EQ(driver_.hw_gpio_commands_[0][1], 1.0);
}

TEST_F(EthercatDriverCommandRelease, started_and_unmatched_gpio_commands_are_left_alone)
{
  // A name is matched as a whole,
  // so a prefix, another GPIO or a bare interface name releases nothing.
  ASSERT_EQ(
    driver_.perform_command_mode_switch(
      {"digital_io/output_1"}, {"digital_io/output", "other_io/output_2", "output_2"}),
    hardware_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(driver_.hw_gpio_commands_[0][0], 1.0);
  EXPECT_DOUBLE_EQ(driver_.hw_gpio_commands_[0][1], 1.0);
}

TEST_F(EthercatDriverCommandRelease, reset_sets_every_gpio_and_sensor_command_to_nan)
{
  driver_.reset_commands();

  EXPECT_TRUE(std::isnan(driver_.hw_gpio_commands_[0][0]));
  EXPECT_TRUE(std::isnan(driver_.hw_gpio_commands_[0][1]));
  EXPECT_TRUE(std::isnan(driver_.hw_sensor_commands_[0][0]));
}
