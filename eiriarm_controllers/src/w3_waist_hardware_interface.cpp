#include "eiriarm_controllers/w3_waist_hardware_interface.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <thread>

namespace eiriarm_controllers
{

W3WaistHardwareInterface::W3WaistHardwareInterface() = default;

bool W3WaistHardwareInterface::parse_int(const std::string & value, int & out)
{
  try {
    out = std::stoi(value);
    return true;
  } catch (...) {
    return false;
  }
}

bool W3WaistHardwareInterface::parse_double(const std::string & value, double & out)
{
  try {
    out = std::stod(value);
    return true;
  } catch (...) {
    return false;
  }
}

double W3WaistHardwareInterface::clamp(double value, double lo, double hi)
{
  return std::max(lo, std::min(value, hi));
}

hardware_interface::CallbackReturn W3WaistHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (auto it = info_.hardware_parameters.find("motor_topic_ns");
      it != info_.hardware_parameters.end()) {
    motor_topic_ns_ = it->second;
  }
  if (auto it = info_.hardware_parameters.find("command_period_sec");
      it != info_.hardware_parameters.end()) {
    parse_double(it->second, command_period_sec_);
  }
  if (auto it = info_.hardware_parameters.find("activate_timeout_sec");
      it != info_.hardware_parameters.end()) {
    parse_double(it->second, activate_timeout_sec_);
  }
  if (auto it = info_.hardware_parameters.find("brake_on_deactivate");
      it != info_.hardware_parameters.end()) {
    brake_on_deactivate_ = (it->second == "true" || it->second == "1");
  }
  command_period_sec_ = std::max(0.005, command_period_sec_);
  activate_timeout_sec_ = std::max(0.2, activate_timeout_sec_);

  joints_.clear();
  joints_.reserve(info_.joints.size());
  joint_by_channel_slot_.clear();

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & jinfo = info_.joints[i];
    JointCfg j;
    j.name = jinfo.name;

    auto get = [&jinfo](const std::string & key) -> std::string {
      auto it = jinfo.parameters.find(key);
      return it == jinfo.parameters.end() ? std::string{} : it->second;
    };

    if (!parse_int(get("channel"), j.channel)) {
      RCLCPP_ERROR(
        rclcpp::get_logger("W3WaistHardwareInterface"),
        "Joint '%s' missing/invalid <param name=\"channel\">", j.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (!parse_int(get("slot"), j.slot)) {
      RCLCPP_ERROR(
        rclcpp::get_logger("W3WaistHardwareInterface"),
        "Joint '%s' missing/invalid <param name=\"slot\">", j.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (j.channel != 2) {
      RCLCPP_ERROR(
        rclcpp::get_logger("W3WaistHardwareInterface"),
        "Joint '%s' channel=%d, expected W3 Tigertoe channel 2", j.name.c_str(), j.channel);
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (j.slot < 0 || j.slot > 5) {
      RCLCPP_ERROR(
        rclcpp::get_logger("W3WaistHardwareInterface"),
        "Joint '%s' slot=%d out of can2 range [0,5]", j.name.c_str(), j.slot);
      return hardware_interface::CallbackReturn::ERROR;
    }
    double value = 0.0;
    if (parse_double(get("urdf_lower"), value)) {
      j.lower = value;
    }
    if (parse_double(get("urdf_upper"), value)) {
      j.upper = value;
    }
    if (j.upper <= j.lower) {
      RCLCPP_ERROR(
        rclcpp::get_logger("W3WaistHardwareInterface"),
        "Joint '%s' invalid limits [%.3f, %.3f]", j.name.c_str(), j.lower, j.upper);
      return hardware_interface::CallbackReturn::ERROR;
    }

    const auto key = std::make_pair(j.channel, j.slot);
    if (joint_by_channel_slot_.count(key) != 0) {
      RCLCPP_ERROR(
        rclcpp::get_logger("W3WaistHardwareInterface"),
        "Duplicate W3 can2 slot for joint '%s': slot %d", j.name.c_str(), j.slot);
      return hardware_interface::CallbackReturn::ERROR;
    }
    joint_by_channel_slot_[key] = i;
    joints_.push_back(std::move(j));
  }

  const size_t n = joints_.size();
  state_pos_.assign(n, 0.0);
  state_vel_.assign(n, 0.0);
  state_eff_.assign(n, 0.0);
  cmd_pos_.assign(n, 0.0);
  cmd_vel_.assign(n, 0.0);
  cmd_kp_.assign(n, 0.0);
  cmd_kd_.assign(n, 0.0);
  feedback_seen_.assign(n, false);
  last_feedback_stamp_.assign(n, rclcpp::Time(0, 0, RCL_ROS_TIME));

  for (const auto & j : joints_) {
    RCLCPP_INFO(
      rclcpp::get_logger("W3WaistHardwareInterface"),
      "%-18s W3 can%d.slot%d Tigertoe position mode, limits=[%+.3f,%+.3f]",
      j.name.c_str(), j.channel, j.slot, j.lower, j.upper);
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn W3WaistHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  node_ = std::make_shared<rclcpp::Node>("w3_waist_hardware_interface");
  rclcpp::QoS qos(rclcpp::KeepLast(50));
  qos.best_effort();

  const std::string state_topic = motor_topic_ns_ + "/state";
  const std::string command_topic = motor_topic_ns_ + "/commands";
  state_sub_ = node_->create_subscription<w3_robot_bridge::msg::MotorStateArray>(
    state_topic, qos,
    [this](w3_robot_bridge::msg::MotorStateArray::SharedPtr msg) {
      on_motor_state(msg);
    });
  cmd_pub_ = node_->create_publisher<w3_robot_bridge::msg::MotorCommandArray>(
    command_topic, qos);

  RCLCPP_INFO(
    node_->get_logger(),
    "W3 waist hardware configured: sub %s, pub %s, query+set %.1f Hz",
    state_topic.c_str(), command_topic.c_str(), 1.0 / command_period_sec_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
W3WaistHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  out.reserve(joints_.size() * 3);
  for (size_t i = 0; i < joints_.size(); ++i) {
    out.emplace_back(joints_[i].name, hardware_interface::HW_IF_POSITION, &state_pos_[i]);
    out.emplace_back(joints_[i].name, hardware_interface::HW_IF_VELOCITY, &state_vel_[i]);
    out.emplace_back(joints_[i].name, hardware_interface::HW_IF_EFFORT, &state_eff_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface>
W3WaistHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  out.reserve(joints_.size() * 4);
  for (size_t i = 0; i < joints_.size(); ++i) {
    out.emplace_back(joints_[i].name, hardware_interface::HW_IF_POSITION, &cmd_pos_[i]);
    out.emplace_back(joints_[i].name, hardware_interface::HW_IF_VELOCITY, &cmd_vel_[i]);
    out.emplace_back(joints_[i].name, "stiffness", &cmd_kp_[i]);
    out.emplace_back(joints_[i].name, "damping", &cmd_kd_[i]);
  }
  return out;
}

void W3WaistHardwareInterface::on_motor_state(
  const w3_robot_bridge::msg::MotorStateArray::SharedPtr msg)
{
  for (const auto & motor : msg->motors) {
    auto it = joint_by_channel_slot_.find(
      std::make_pair(static_cast<int>(motor.channel), static_cast<int>(motor.motor_index)));
    if (it == joint_by_channel_slot_.end() || !motor.online) {
      continue;
    }

    const size_t idx = it->second;
    const rclcpp::Time stamp = msg->header.stamp;
    const double new_pos = clamp(
      static_cast<double>(motor.position), joints_[idx].lower, joints_[idx].upper);

    if (feedback_seen_[idx]) {
      const double dt = (stamp - last_feedback_stamp_[idx]).seconds();
      if (dt > 1e-4) {
        state_vel_[idx] = (new_pos - state_pos_[idx]) / dt;
      }
    } else {
      cmd_pos_[idx] = new_pos;
      state_vel_[idx] = 0.0;
    }

    state_pos_[idx] = new_pos;
    state_eff_[idx] = 0.0;
    feedback_seen_[idx] = true;
    last_feedback_stamp_[idx] = stamp;
  }
}

bool W3WaistHardwareInterface::all_feedback_seen() const
{
  return std::all_of(feedback_seen_.begin(), feedback_seen_.end(), [](bool v) { return v; });
}

void W3WaistHardwareInterface::publish_query_all()
{
  w3_robot_bridge::msg::MotorCommandArray msg;
  msg.header.stamp = node_->now();
  msg.commands.reserve(joints_.size());
  for (const auto & j : joints_) {
    w3_robot_bridge::msg::MotorCommand cmd;
    cmd.channel = static_cast<uint8_t>(j.channel);
    cmd.motor_index = static_cast<uint8_t>(j.slot);
    cmd.mode = w3_robot_bridge::msg::MotorCommand::MODE_GET_POSITION;
    msg.commands.push_back(cmd);
  }
  cmd_pub_->publish(msg);
}

void W3WaistHardwareInterface::publish_brake_all()
{
  w3_robot_bridge::msg::MotorCommandArray msg;
  msg.header.stamp = node_->now();
  msg.commands.reserve(joints_.size());
  for (const auto & j : joints_) {
    w3_robot_bridge::msg::MotorCommand cmd;
    cmd.channel = static_cast<uint8_t>(j.channel);
    cmd.motor_index = static_cast<uint8_t>(j.slot);
    cmd.mode = w3_robot_bridge::msg::MotorCommand::MODE_BRAKE;
    msg.commands.push_back(cmd);
  }
  cmd_pub_->publish(msg);
}

void W3WaistHardwareInterface::publish_position_commands()
{
  w3_robot_bridge::msg::MotorCommandArray msg;
  msg.header.stamp = node_->now();
  msg.commands.reserve(joints_.size() * 2);

  for (const auto & j : joints_) {
    w3_robot_bridge::msg::MotorCommand query;
    query.channel = static_cast<uint8_t>(j.channel);
    query.motor_index = static_cast<uint8_t>(j.slot);
    query.mode = w3_robot_bridge::msg::MotorCommand::MODE_GET_POSITION;
    msg.commands.push_back(query);
  }

  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto & j = joints_[i];
    w3_robot_bridge::msg::MotorCommand cmd;
    cmd.channel = static_cast<uint8_t>(j.channel);
    cmd.motor_index = static_cast<uint8_t>(j.slot);
    cmd.mode = w3_robot_bridge::msg::MotorCommand::MODE_SET_POSITION;
    cmd.position = static_cast<float>(clamp(cmd_pos_[i], j.lower, j.upper));
    msg.commands.push_back(cmd);
  }

  cmd_pub_->publish(msg);
}

hardware_interface::CallbackReturn W3WaistHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  std::fill(feedback_seen_.begin(), feedback_seen_.end(), false);
  const auto period = std::chrono::duration<double>(command_period_sec_);
  const auto timeout = std::chrono::duration<double>(activate_timeout_sec_);
  const auto t0 = std::chrono::steady_clock::now();

  RCLCPP_INFO(
    node_->get_logger(),
    "W3 waist activate: querying Tigertoe positions at %.1f Hz (timeout %.1fs)...",
    1.0 / command_period_sec_, activate_timeout_sec_);

  while (rclcpp::ok()) {
    rclcpp::spin_some(node_);
    if (all_feedback_seen()) {
      for (size_t i = 0; i < joints_.size(); ++i) {
        cmd_pos_[i] = state_pos_[i];
        cmd_vel_[i] = 0.0;
        cmd_kp_[i] = 0.0;
        cmd_kd_[i] = 0.0;
      }
      active_ = true;
      last_publish_time_ =
        std::chrono::steady_clock::now() -
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
      RCLCPP_INFO(node_->get_logger(), "W3 waist activated; holding current positions.");
      return hardware_interface::CallbackReturn::SUCCESS;
    }
    if (std::chrono::steady_clock::now() - t0 > timeout) {
      break;
    }
    publish_query_all();
    std::this_thread::sleep_for(period);
  }

  std::string missing;
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (!feedback_seen_[i]) {
      if (!missing.empty()) {
        missing += ", ";
      }
      char buf[64];
      std::snprintf(
        buf, sizeof(buf), "%s(can2.slot%d)", joints_[i].name.c_str(), joints_[i].slot);
      missing += buf;
    }
  }
  RCLCPP_ERROR(
    node_->get_logger(),
    "W3 waist activate timed out; no Tigertoe feedback for: %s", missing.c_str());
  return hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn W3WaistHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  if (brake_on_deactivate_) {
    publish_brake_all();
    RCLCPP_INFO(node_->get_logger(), "W3 waist deactivated; sent Tigertoe brake.");
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type W3WaistHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  rclcpp::spin_some(node_);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type W3WaistHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!active_) {
    return hardware_interface::return_type::OK;
  }

  const auto now = std::chrono::steady_clock::now();
  if (last_publish_time_.time_since_epoch().count() != 0 &&
      std::chrono::duration<double>(now - last_publish_time_).count() < command_period_sec_) {
    return hardware_interface::return_type::OK;
  }
  last_publish_time_ = now;

  for (size_t i = 0; i < joints_.size(); ++i) {
    if (!std::isfinite(cmd_pos_[i])) {
      cmd_pos_[i] = state_pos_[i];
    }
    cmd_pos_[i] = clamp(cmd_pos_[i], joints_[i].lower, joints_[i].upper);
  }

  publish_position_commands();
  return hardware_interface::return_type::OK;
}

}  // namespace eiriarm_controllers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  eiriarm_controllers::W3WaistHardwareInterface,
  hardware_interface::SystemInterface)
