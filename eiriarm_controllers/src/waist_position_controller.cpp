#include "eiriarm_controllers/waist_position_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace eiriarm_controllers
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
}

WaistPositionController::WaistPositionController() = default;

controller_interface::InterfaceConfiguration
WaistPositionController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & name : joint_names_) {
    cfg.names.push_back(name + "/" + hardware_interface::HW_IF_POSITION);
    cfg.names.push_back(name + "/" + hardware_interface::HW_IF_VELOCITY);
    cfg.names.push_back(name + "/stiffness");
    cfg.names.push_back(name + "/damping");
  }
  return cfg;
}

controller_interface::InterfaceConfiguration
WaistPositionController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & name : joint_names_) {
    cfg.names.push_back(name + "/" + hardware_interface::HW_IF_POSITION);
    cfg.names.push_back(name + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return cfg;
}

controller_interface::CallbackReturn WaistPositionController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>(
      "joints",
      {"joint1", "joint2", "waist_pitch_joint", "waist_yaw_joint"});
    auto_declare<std::vector<double>>("kp_gains", {1600.0, 1600.0, 600.0, 400.0});
    auto_declare<std::vector<double>>("kd_gains", {180.0, 180.0, 60.0, 40.0});
    auto_declare<std::vector<double>>(
      "min_positions", {0.0, 0.0, 0.0, -1.5708});
    auto_declare<std::vector<double>>(
      "max_positions", {2.0944, 2.0944, 3.926991, 1.5708});
    auto_declare<std::vector<double>>("max_velocities", {0.8, 0.8, 0.8, 0.8});
    auto_declare<std::vector<double>>("startup_positions", {0.0, 0.0, 0.0, 0.0});
    auto_declare<bool>("use_startup_positions_on_activate", true);
    auto_declare<std::vector<double>>("joint1_origin_xz", {0.0084709, 0.057});
    auto_declare<std::vector<double>>("link1_vector_xz", {-0.41, 0.06});
    auto_declare<std::vector<double>>("link2_vector_xz", {0.4085, 0.19});
    auto_declare<double>("planar_filter_alpha", 0.35);
    auto_declare<double>("tracker_filter_alpha", 0.35);
    auto_declare<double>("yaw_scale", 1.0);
    auto_declare<double>("pitch_scale", 1.0);
    auto_declare<std::string>("planar_target_topic", "/waist_controller/planar_target");
    auto_declare<std::string>("planar_state_topic", "/waist_controller/planar_state");
    auto_declare<std::string>("tracker_pose_topic", "/waist_controller/tracker_pose");
    auto_declare<std::string>("grip_topic", "/waist_controller/grip_active");
    auto_declare<std::string>("joint_command_topic", "/waist_controller/joint_command");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "WaistPositionController init failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WaistPositionController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto node = get_node();
  joint_names_ = node->get_parameter("joints").as_string_array();
  if (joint_names_.size() != kJointCount) {
    RCLCPP_ERROR(node->get_logger(), "waist controller requires exactly 4 joints");
    return controller_interface::CallbackReturn::ERROR;
  }

  kp_gains_ = node->get_parameter("kp_gains").as_double_array();
  kd_gains_ = node->get_parameter("kd_gains").as_double_array();
  min_positions_ = node->get_parameter("min_positions").as_double_array();
  max_positions_ = node->get_parameter("max_positions").as_double_array();
  max_velocities_ = node->get_parameter("max_velocities").as_double_array();
  startup_positions_ = node->get_parameter("startup_positions").as_double_array();
  use_startup_positions_on_activate_ =
    node->get_parameter("use_startup_positions_on_activate").as_bool();
  if (kp_gains_.size() != kJointCount || kd_gains_.size() != kJointCount ||
      min_positions_.size() != kJointCount || max_positions_.size() != kJointCount ||
      max_velocities_.size() != kJointCount || startup_positions_.size() != kJointCount)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "all waist gain/limit/startup arrays must have length 4");
    return controller_interface::CallbackReturn::ERROR;
  }

  auto set_pair = [](const std::vector<double> & values, std::array<double, 2> & out) {
    if (values.size() == 2) {
      out[0] = values[0];
      out[1] = values[1];
    }
  };
  set_pair(node->get_parameter("joint1_origin_xz").as_double_array(), joint1_origin_xz_);
  set_pair(node->get_parameter("link1_vector_xz").as_double_array(), link1_vector_xz_);
  set_pair(node->get_parameter("link2_vector_xz").as_double_array(), link2_vector_xz_);

  planar_filter_alpha_ = clamp(
    node->get_parameter("planar_filter_alpha").as_double(), 0.0, 1.0);
  tracker_filter_alpha_ = clamp(
    node->get_parameter("tracker_filter_alpha").as_double(), 0.0, 1.0);
  yaw_scale_ = node->get_parameter("yaw_scale").as_double();
  pitch_scale_ = node->get_parameter("pitch_scale").as_double();
  planar_target_topic_ = node->get_parameter("planar_target_topic").as_string();
  planar_state_topic_ = node->get_parameter("planar_state_topic").as_string();
  tracker_pose_topic_ = node->get_parameter("tracker_pose_topic").as_string();
  grip_topic_ = node->get_parameter("grip_topic").as_string();
  joint_command_topic_ = node->get_parameter("joint_command_topic").as_string();

  planar_target_sub_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
    planar_target_topic_, 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
      planar_target_buffer_.writeFromNonRT(
        std::make_shared<geometry_msgs::msg::PointStamped>(*msg));
    });
  tracker_pose_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    tracker_pose_topic_, 10,
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      tracker_pose_buffer_.writeFromNonRT(
        std::make_shared<geometry_msgs::msg::PoseStamped>(*msg));
    });
  grip_sub_ = node->create_subscription<std_msgs::msg::Bool>(
    grip_topic_, 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      grip_buffer_.writeFromNonRT(std::make_shared<std_msgs::msg::Bool>(*msg));
    });
  joint_command_sub_ = node->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    joint_command_topic_, 10,
    [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
      auto command = std::make_shared<JointCommand>();
      command->sequence = ++joint_command_sequence_nonrt_;
      command->trajectory = *msg;
      joint_command_buffer_.writeFromNonRT(command);
    });
  planar_state_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>(
    planar_state_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());

  command_pos_.assign(kJointCount, 0.0);
  target_pos_.assign(kJointCount, 0.0);
  last_pos_.assign(kJointCount, 0.0);

  RCLCPP_INFO(
    node->get_logger(),
    "WaistPositionController configured: planar=%s planar_state=%s tracker=%s grip=%s joint_command=%s",
    planar_target_topic_.c_str(), planar_state_topic_.c_str(), tracker_pose_topic_.c_str(),
    grip_topic_.c_str(), joint_command_topic_.c_str());
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WaistPositionController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (command_interfaces_.size() != kJointCount * kCmdStride ||
      state_interfaces_.size() != kJointCount * kStateStride)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "waist controller interface count mismatch");
    return controller_interface::CallbackReturn::ERROR;
  }

  for (size_t i = 0; i < kJointCount; ++i) {
    const double q = state_interfaces_[i * kStateStride].get_value();
    command_pos_[i] = q;
    target_pos_[i] = use_startup_positions_on_activate_ ?
      clamp(startup_positions_[i], min_positions_[i], max_positions_[i]) : q;
    last_pos_[i] = q;
  }
  planar_target_buffer_.reset();
  tracker_pose_buffer_.reset();
  grip_buffer_.reset();
  joint_command_buffer_.reset();
  planar_target_received_ = false;
  tracker_grip_last_ = false;
  tracker_baseline_valid_ = false;
  joint_command_sequence_rt_ = 0;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WaistPositionController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (size_t i = 0; i < kJointCount; ++i) {
    const double q = state_interfaces_[i * kStateStride].get_value();
    command_interfaces_[i * kCmdStride + 0].set_value(q);
    command_interfaces_[i * kCmdStride + 1].set_value(0.0);
    command_interfaces_[i * kCmdStride + 2].set_value(0.0);
    command_interfaces_[i * kCmdStride + 3].set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

double WaistPositionController::clamp(double value, double lo, double hi)
{
  return std::max(lo, std::min(value, hi));
}

double WaistPositionController::wrap_angle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double WaistPositionController::shortest_angle_delta(double from, double to)
{
  return wrap_angle(to - from);
}

void WaistPositionController::pose_to_yaw_pitch(
  const geometry_msgs::msg::PoseStamped & msg, double & yaw, double & pitch)
{
  const auto & q = msg.pose.orientation;
  const double x = q.x;
  const double y = q.y;
  const double z = q.z;
  const double w = q.w;

  const double sinp = 2.0 * (w * y - z * x);
  pitch = std::asin(clamp(sinp, -1.0, 1.0));

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

void WaistPositionController::solve_planar_target(double x, double z)
{
  double q1 = target_pos_[kJoint1];
  double q2 = target_pos_[kJoint2];
  const double target_x = x - joint1_origin_xz_[0];
  const double target_z = z - joint1_origin_xz_[1];

  for (int iter = 0; iter < 12; ++iter) {
    const auto p = compute_planar_position(q1, q2);
    const double px = p[0] - joint1_origin_xz_[0];
    const double pz = p[1] - joint1_origin_xz_[1];
    const double ex = target_x - px;
    const double ez = target_z - pz;
    if (std::hypot(ex, ez) < 1e-4) {
      break;
    }

    const double eps = 1e-5;
    const auto p1 = compute_planar_position(q1 + eps, q2);
    const auto p2 = compute_planar_position(q1, q2 + eps);
    const double j11 = (p1[0] - p[0]) / eps;
    const double j21 = (p1[1] - p[1]) / eps;
    const double j12 = (p2[0] - p[0]) / eps;
    const double j22 = (p2[1] - p[1]) / eps;

    const double lambda2 = 1e-4;
    const double a = j11 * j11 + j12 * j12 + lambda2;
    const double b = j11 * j21 + j12 * j22;
    const double d = j21 * j21 + j22 * j22 + lambda2;
    const double det = a * d - b * b;
    if (std::abs(det) < 1e-12) {
      break;
    }
    const double y0 = (d * ex - b * ez) / det;
    const double y1 = (-b * ex + a * ez) / det;
    const double dq1 = j11 * y0 + j21 * y1;
    const double dq2 = j12 * y0 + j22 * y1;

    q1 = clamp(q1 + 0.6 * dq1, min_positions_[kJoint1], max_positions_[kJoint1]);
    q2 = clamp(q2 + 0.6 * dq2, min_positions_[kJoint2], max_positions_[kJoint2]);
  }

  const double alpha = planar_filter_alpha_;
  target_pos_[kJoint1] = (1.0 - alpha) * target_pos_[kJoint1] + alpha * q1;
  target_pos_[kJoint2] = (1.0 - alpha) * target_pos_[kJoint2] + alpha * q2;
}

std::array<double, 2> WaistPositionController::compute_planar_position(
  double q1, double q2) const
{
  const double c1 = std::cos(q1);
  const double s1 = std::sin(q1);
  const double c12 = std::cos(q1 - q2);
  const double s12 = std::sin(q1 - q2);
  const double x1 = c1 * link1_vector_xz_[0] + s1 * link1_vector_xz_[1];
  const double z1 = -s1 * link1_vector_xz_[0] + c1 * link1_vector_xz_[1];
  const double x2 = c12 * link2_vector_xz_[0] + s12 * link2_vector_xz_[1];
  const double z2 = -s12 * link2_vector_xz_[0] + c12 * link2_vector_xz_[1];
  return std::array<double, 2>{
    joint1_origin_xz_[0] + x1 + x2,
    joint1_origin_xz_[1] + z1 + z2};
}

void WaistPositionController::publish_planar_state()
{
  if (!planar_state_pub_ || planar_state_pub_->get_subscription_count() == 0) {
    return;
  }
  const double q1 = state_interfaces_[kJoint1 * kStateStride].get_value();
  const double q2 = state_interfaces_[kJoint2 * kStateStride].get_value();
  const auto pos = compute_planar_position(q1, q2);
  geometry_msgs::msg::PointStamped msg;
  msg.header.stamp = get_node()->now();
  msg.header.frame_id = "base_footprint";
  msg.point.x = pos[0];
  msg.point.y = 0.0;
  msg.point.z = pos[1];
  planar_state_pub_->publish(msg);
}

void WaistPositionController::process_tracker_command()
{
  bool grip_active = false;
  auto * grip_msg = grip_buffer_.readFromRT();
  if (grip_msg && *grip_msg) {
    grip_active = (*grip_msg)->data;
  }

  auto * pose_msg = tracker_pose_buffer_.readFromRT();
  if (!grip_active) {
    if (tracker_grip_last_) {
      target_pos_[kYaw] = state_interfaces_[kYaw * kStateStride].get_value();
      target_pos_[kPitch] = state_interfaces_[kPitch * kStateStride].get_value();
    }
    tracker_grip_last_ = false;
    tracker_baseline_valid_ = false;
    return;
  }

  if (!pose_msg || !*pose_msg) {
    tracker_grip_last_ = true;
    return;
  }

  double yaw = 0.0;
  double pitch = 0.0;
  pose_to_yaw_pitch(**pose_msg, yaw, pitch);

  if (!tracker_grip_last_ || !tracker_baseline_valid_) {
    tracker_ref_yaw_ = yaw;
    tracker_ref_pitch_ = pitch;
    waist_ref_yaw_ = state_interfaces_[kYaw * kStateStride].get_value();
    waist_ref_pitch_ = state_interfaces_[kPitch * kStateStride].get_value();
    tracker_baseline_valid_ = true;
  }

  const double yaw_target = waist_ref_yaw_ +
    yaw_scale_ * shortest_angle_delta(tracker_ref_yaw_, yaw);
  const double pitch_target = waist_ref_pitch_ +
    pitch_scale_ * shortest_angle_delta(tracker_ref_pitch_, pitch);
  target_pos_[kYaw] = (1.0 - tracker_filter_alpha_) * target_pos_[kYaw] +
    tracker_filter_alpha_ * yaw_target;
  target_pos_[kPitch] = (1.0 - tracker_filter_alpha_) * target_pos_[kPitch] +
    tracker_filter_alpha_ * pitch_target;
  tracker_grip_last_ = true;
}

void WaistPositionController::process_joint_command()
{
  auto * command_msg = joint_command_buffer_.readFromRT();
  if (!command_msg || !*command_msg ||
      (*command_msg)->sequence == joint_command_sequence_rt_)
  {
    return;
  }

  joint_command_sequence_rt_ = (*command_msg)->sequence;
  const auto & trajectory = (*command_msg)->trajectory;
  if (trajectory.points.empty()) {
    return;
  }

  const auto & point = trajectory.points.front();
  const size_t count = std::min(trajectory.joint_names.size(), point.positions.size());
  for (size_t i = 0; i < count; ++i) {
    const auto it = std::find(joint_names_.begin(), joint_names_.end(), trajectory.joint_names[i]);
    if (it == joint_names_.end() || !std::isfinite(point.positions[i])) {
      continue;
    }
    const size_t joint_index = static_cast<size_t>(std::distance(joint_names_.begin(), it));
    target_pos_[joint_index] = point.positions[i];
  }

  tracker_grip_last_ = false;
  tracker_baseline_valid_ = false;
  planar_target_received_ = true;
}

void WaistPositionController::apply_limits_and_rate(double dt)
{
  if (dt <= 1e-6 || !std::isfinite(dt)) {
    dt = 1.0 / 300.0;
  }
  for (size_t i = 0; i < kJointCount; ++i) {
    target_pos_[i] = clamp(target_pos_[i], min_positions_[i], max_positions_[i]);
    const double max_step = std::max(0.0, max_velocities_[i]) * dt;
    const double error = target_pos_[i] - command_pos_[i];
    command_pos_[i] += clamp(error, -max_step, max_step);
    command_pos_[i] = clamp(command_pos_[i], min_positions_[i], max_positions_[i]);
  }
}

controller_interface::return_type WaistPositionController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  auto * planar_msg = planar_target_buffer_.readFromRT();
  if (planar_msg && *planar_msg) {
    solve_planar_target((*planar_msg)->point.x, (*planar_msg)->point.z);
    planar_target_received_ = true;
  } else if (!planar_target_received_) {
    target_pos_[kJoint1] = command_pos_[kJoint1];
    target_pos_[kJoint2] = command_pos_[kJoint2];
  }

  process_tracker_command();
  process_joint_command();
  apply_limits_and_rate(period.seconds());

  for (size_t i = 0; i < kJointCount; ++i) {
    const double velocity_ff = (command_pos_[i] - last_pos_[i]) /
      std::max(period.seconds(), 1e-6);
    command_interfaces_[i * kCmdStride + 0].set_value(command_pos_[i]);
    command_interfaces_[i * kCmdStride + 1].set_value(velocity_ff);
    command_interfaces_[i * kCmdStride + 2].set_value(kp_gains_[i]);
    command_interfaces_[i * kCmdStride + 3].set_value(kd_gains_[i]);
    last_pos_[i] = command_pos_[i];
  }
  publish_planar_state();
  return controller_interface::return_type::OK;
}

}  // namespace eiriarm_controllers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  eiriarm_controllers::WaistPositionController,
  controller_interface::ControllerInterface)
