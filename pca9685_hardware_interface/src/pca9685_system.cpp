#include "pca9685_hardware_interface/pca9685_system.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pca9685_hardware_interface
{

hardware_interface::CallbackReturn Pca9685SystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Hardware-level parameters (from <hardware><param> tags)
  std::string i2c_bus = info_.hardware_parameters.count("i2c_bus")
    ? info_.hardware_parameters.at("i2c_bus") : "/dev/i2c-1";
  int i2c_address = info_.hardware_parameters.count("i2c_address")
    ? std::stoi(info_.hardware_parameters.at("i2c_address"), nullptr, 0) : 0x40;
  double pwm_freq = info_.hardware_parameters.count("pwm_frequency")
    ? std::stod(info_.hardware_parameters.at("pwm_frequency")) : 50.0;

  pca_ = std::make_unique<PiPCA9685::PCA9685>(i2c_bus, i2c_address);
  pca_->set_pwm_freq(pwm_freq);

  // Parse per-joint servo parameters
  for (const hardware_interface::ComponentInfo & joint : info_.joints)
  {
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("Pca9685SystemHardware"),
        "Joint '%s' has %zu command interfaces. Expected 1.", joint.name.c_str(),
        joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("Pca9685SystemHardware"),
        "Joint '%s' has '%s' command interface. Expected '%s'.", joint.name.c_str(),
        joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    ServoJoint sj;
    sj.channel     = std::stoi(joint.parameters.at("channel"));
    sj.pulse_min_us = std::stod(joint.parameters.at("pulse_min_us"));
    sj.pulse_max_us = std::stod(joint.parameters.at("pulse_max_us"));
    sj.angle_min   = std::stod(joint.parameters.at("angle_min"));
    sj.angle_max   = std::stod(joint.parameters.at("angle_max"));
    sj.command     = std::numeric_limits<double>::quiet_NaN();
    sj.state       = std::numeric_limits<double>::quiet_NaN();

    RCLCPP_INFO(
      rclcpp::get_logger("Pca9685SystemHardware"),
      "Joint '%s': channel=%d, pulse=[%.0f,%.0f]us, angle=[%.4f,%.4f]rad",
      joint.name.c_str(), sj.channel, sj.pulse_min_us, sj.pulse_max_us,
      sj.angle_min, sj.angle_max);

    joints_.push_back(sj);
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Pca9685SystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (auto i = 0u; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].state));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> Pca9685SystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (auto i = 0u; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].command));
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn Pca9685SystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (auto & joint : joints_)
  {
    if (std::isnan(joint.command))
    {
      joint.command = 0.0;
    }
    joint.state = joint.command;
  }

  RCLCPP_INFO(rclcpp::get_logger("Pca9685SystemHardware"), "Successfully activated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Pca9685SystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("Pca9685SystemHardware"), "Successfully deactivated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type Pca9685SystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Open-loop: report commanded position as current state
  for (auto & joint : joints_)
  {
    joint.state = joint.command;
  }
  return hardware_interface::return_type::OK;
}

double Pca9685SystemHardware::angle_to_pulse_ms(const ServoJoint & joint, double angle)
{
  double clamped = std::clamp(angle, joint.angle_min, joint.angle_max);
  double ratio = (clamped - joint.angle_min) / (joint.angle_max - joint.angle_min);
  double pulse_us = joint.pulse_min_us + ratio * (joint.pulse_max_us - joint.pulse_min_us);
  return pulse_us / 1000.0;  // convert microseconds to milliseconds
}

hardware_interface::return_type Pca9685SystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (auto & joint : joints_)
  {
    double pulse_ms = angle_to_pulse_ms(joint, joint.command);
    pca_->set_pwm_ms(joint.channel, pulse_ms);
  }
  return hardware_interface::return_type::OK;
}

}  // namespace pca9685_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  pca9685_hardware_interface::Pca9685SystemHardware, hardware_interface::SystemInterface)
