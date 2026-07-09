#ifndef EIRIARM_CONTROLLERS__W3_WAIST_HARDWARE_INTERFACE_HPP_
#define EIRIARM_CONTROLLERS__W3_WAIST_HARDWARE_INTERFACE_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "w3_robot_bridge/msg/motor_command_array.hpp"
#include "w3_robot_bridge/msg/motor_state_array.hpp"

namespace eiriarm_controllers
{

class W3WaistHardwareInterface : public hardware_interface::SystemInterface
{
public:
  W3WaistHardwareInterface();
  ~W3WaistHardwareInterface() override = default;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct JointCfg
  {
    std::string name;
    int channel{2};
    int slot{0};
    double lower{-3.14159265358979323846};
    double upper{3.14159265358979323846};
  };

  static bool parse_int(const std::string & value, int & out);
  static bool parse_double(const std::string & value, double & out);
  static double clamp(double value, double lo, double hi);

  void on_motor_state(const w3_robot_bridge::msg::MotorStateArray::SharedPtr msg);
  void publish_query_all();
  void publish_brake_all();
  void publish_position_commands();
  bool all_feedback_seen() const;

  std::vector<JointCfg> joints_;
  std::map<std::pair<int, int>, size_t> joint_by_channel_slot_;

  std::vector<double> state_pos_;
  std::vector<double> state_vel_;
  std::vector<double> state_eff_;
  std::vector<double> cmd_pos_;
  std::vector<double> cmd_vel_;
  std::vector<double> cmd_kp_;
  std::vector<double> cmd_kd_;
  std::vector<bool> feedback_seen_;
  std::vector<rclcpp::Time> last_feedback_stamp_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<w3_robot_bridge::msg::MotorStateArray>::SharedPtr state_sub_;
  rclcpp::Publisher<w3_robot_bridge::msg::MotorCommandArray>::SharedPtr cmd_pub_;

  std::string motor_topic_ns_{"/w3_robot_bridge_node"};
  double command_period_sec_{0.02};
  double activate_timeout_sec_{2.0};
  bool brake_on_deactivate_{true};
  bool active_{false};
  std::chrono::steady_clock::time_point last_publish_time_{};
};

}  // namespace eiriarm_controllers

#endif  // EIRIARM_CONTROLLERS__W3_WAIST_HARDWARE_INTERFACE_HPP_
