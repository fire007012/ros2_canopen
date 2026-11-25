// Copyright (c) 2023, Fraunhofer IPA
// Copyright (c) 2022, StoglRobotics
// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt) (template)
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
#ifndef CANOPEN_ROS2_CONTROL__ROBOT_SYSTEM_HPP_
#define CANOPEN_ROS2_CONTROL__ROBOT_SYSTEM_HPP_

#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include "canopen_402_driver/cia402_driver.hpp"
#include "canopen_core/configuration_manager.hpp"
#include "canopen_core/device_container.hpp"
#include "canopen_ros2_control/cia402_data.hpp"
#include "canopen_ros2_control/visibility_control.h"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "robot_safety/domain.hpp"
#include "robot_safety/runtime.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"
namespace canopen_ros2_control
{
class RobotSystem : public hardware_interface::SystemInterface
{
public:
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  RobotSystem() : hardware_interface::SystemInterface() {}
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  ~RobotSystem() { clean(); }

  /**
   * @brief Initialize the hardware interface
   *
   * Fetch the hardware info stored in the urdf.
   * Specifically these values:
   * - bus_config
   * - master_config
   * - can_interface_name
   * - master_bin
   *
   * @param info
   * @return hardware_interface::CallbackReturn
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  /**
   * @brief Configure the hardware interface
   *
   * Create the device container and the executor.
   * Start the threads for running the canopen stack.
   *
   * @param info
   * @return hardware_interface::CallbackReturn
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Export the state interfaces for this system.
   *
   * The state interface of each cia402 device contains the following:
   * - Position
   * - Velocity
   *
   * @return std::vector<hardware_interface::StateInterface>
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /**
   * @brief Export the command interfaces for this system.
   *
   * The command interface of each cia402 device contains the following:
   * - Position
   * - Velocity
   * - Effort
   * - Operation Mode
   * - Init Command
   * - Halt Command
   * - Recover Command
   *
   * @return std::vector<hardware_interface::CommandInterface>
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /**
   * @brief Cleanup the hardware interface
   *
   * @param previous_state
   * @return hardware_interface::CallbackReturn
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Shutdown the hardware interface
   *
   * @param previous_state
   * @return hardware_interface::CallbackReturn
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Activate the hardware interface
   *
   * @param previous_state
   * @return hardware_interface::CallbackReturn
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Deactivate the hardware interface
   *
   * @param previous_state
   * @return hardware_interface::CallbackReturn
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Read the state from the hardware interface
   *
   * @return hardware_interface::return_type
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * @brief Write the command to the hardware interface
   *
   * @return hardware_interface::return_type
   */
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  { clean(); return hardware_interface::CallbackReturn::SUCCESS; }
protected:
  std::shared_ptr<robot_safety::Domain> safety_;
  uint64_t safety_epoch_ = 0;
  bool grouped_ = false;
  std::shared_ptr<robot_safety::Runtime> guard_, backend_services_;
  void startBackendServices();
  void initializeGroup(const std::string & group);
  void prepareGroup(const std::string & group);
  void stopGroup(const std::string & group);
  void startStopWorker();
  void stopStopWorker();
  std::mutex stop_mutex_;
  std::condition_variable stop_cv_;
  std::deque<std::pair<std::string, std::shared_ptr<ros2_canopen::Cia402Driver>>> stop_queue_;
  bool stop_worker_running_ = false;
  bool stop_worker_stopping_ = false;
  std::thread stop_thread_;
  bool configured_ok_ = false;
  std::atomic<bool> hardware_active_{false};
  std::string configure_error_;
  std::shared_ptr<rclcpp::Node> runtime_node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_service_, status_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr running_service_;
  std::shared_ptr<ros2_canopen::DeviceContainer> device_container_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::vector<Cia402Data> robot_motor_data_;
  std::string bus_config_;
  std::string master_config_;
  std::string master_bin_;
  std::string can_interface_;
  std::unique_ptr<std::thread> spin_thread_;
  std::unique_ptr<std::thread> init_thread_;
  rclcpp::Logger robot_system_logger = rclcpp::get_logger("robot_system");

private:
  /**
   * @brief Spins the ROS executor
   *
   */
  void spin();
  void clean();

  /**
   * @brief Initialize the device container
   *
   */
  void initDeviceContainer();
};
}  // namespace canopen_ros2_control

#endif
