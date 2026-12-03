#include "lbr_ros2_control/controllers/template_controller.hpp"

namespace lbr_ros2_control {
controller_interface::InterfaceConfiguration
TemplateController::command_interface_configuration() const {
  // NONE: this template does not command the robot; claim command interfaces here
  // (e.g. robot_name_ + "_A1/" + hardware_interface::HW_IF_POSITION) for a real controller
  return controller_interface::InterfaceConfiguration{
      controller_interface::interface_configuration_type::NONE};
}

controller_interface::InterfaceConfiguration
TemplateController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config{
      controller_interface::interface_configuration_type::INDIVIDUAL};
  for (std::size_t i = 0; i < lbr_fri_ros2::N_JNTS; ++i) {
    config.names.push_back(robot_name_ + "_A" + std::to_string(i + 1) + "/" +
                           hardware_interface::HW_IF_POSITION);
  }
  return config;
}

controller_interface::CallbackReturn TemplateController::on_init() {
  try {
    publisher_ptr_ =
        this->get_node()->create_publisher<std_msgs::msg::Float64MultiArray>("joint_positions", 1);
    rt_publisher_ptr_ =
        std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
            publisher_ptr_);
    this->get_node()->declare_parameter("robot_name", "lbr");
    robot_name_ = this->get_node()->get_parameter("robot_name").as_string();
    joint_positions_.data.resize(lbr_fri_ros2::N_JNTS,
                                 std::numeric_limits<double>::quiet_NaN());
  } catch (const std::exception &e) {
    RCLCPP_ERROR_STREAM(this->get_node()->get_logger(),
                        "Failed to initialize template controller with: " << e.what() << ".");
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type TemplateController::update(const rclcpp::Time & /*time*/,
                                                             const rclcpp::Duration & /*period*/) {
  // state_interfaces_ is ordered as claimed in state_interface_configuration()
  for (std::size_t i = 0; i < lbr_fri_ros2::N_JNTS; ++i) {
    auto position = state_interfaces_[i].get_optional();
    if (!position.has_value()) {
      return controller_interface::return_type::OK;
    }
    joint_positions_.data[i] = *position;
  }
  rt_publisher_ptr_->try_publish(joint_positions_);
  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn
TemplateController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
TemplateController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
TemplateController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
  return controller_interface::CallbackReturn::SUCCESS;
}
} // namespace lbr_ros2_control

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(lbr_ros2_control::TemplateController,
                       controller_interface::ControllerInterface)
