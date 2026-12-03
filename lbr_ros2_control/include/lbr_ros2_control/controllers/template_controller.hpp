#ifndef LBR_ROS2_CONTROL__CONTROLLERS__TEMPLATE_CONTROLLER_HPP_
#define LBR_ROS2_CONTROL__CONTROLLERS__TEMPLATE_CONTROLLER_HPP_

#include <limits>
#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "lbr_fri_ros2/types.hpp"

namespace lbr_ros2_control {
/**
 * Template for project-specific LBR controllers. As-is it claims the measured joint
 * positions (read-only) and republishes them on '<controller_name>/joint_positions'.
 *
 * To turn this into a commanding controller:
 *   1. return the desired interfaces from command_interface_configuration()
 *      (e.g. '<robot_name>_A1/position' ... '<robot_name>_A7/position'),
 *   2. write to command_interfaces_ in update(),
 *   3. spawn it with require_commanding_wait true (see lbr_system_interface.xacro) and a
 *      motion overlay on the robot.
 * New controllers additionally need an entry in plugin_description_files/controllers.xml
 * and in the controller_manager section of the config/controllers YAML.
 */
class TemplateController : public controller_interface::ControllerInterface {
public:
  TemplateController() = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::return_type update(const rclcpp::Time &time,
                                           const rclcpp::Duration &period) override;

  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &previous_state) override;

  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous_state) override;

  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

protected:
  std::string robot_name_;

  std_msgs::msg::Float64MultiArray joint_positions_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_ptr_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>
      rt_publisher_ptr_;
};
} // namespace lbr_ros2_control
#endif // LBR_ROS2_CONTROL__CONTROLLERS__TEMPLATE_CONTROLLER_HPP_
