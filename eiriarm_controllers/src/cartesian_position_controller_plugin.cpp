#include "eiriarm_controllers/cartesian_position_controller_plugin.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <Eigen/Geometry>
#include <Eigen/SVD>

namespace eiriarm_controllers
{

CartesianPositionControllerPlugin::CartesianPositionControllerPlugin()
: controller_interface::ControllerInterface()
{
}

controller_interface::InterfaceConfiguration
CartesianPositionControllerPlugin::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // MIT-mode command tuple per joint, MUST match kCmdStride in the header:
  //   kCmdStride*i + 0: position    (q_des from IK + smoothing)
  //   kCmdStride*i + 1: velocity    (v_ff = d/dt of smoothed q_command)
  //   kCmdStride*i + 2: stiffness   (motor kp from yaml)
  //   kCmdStride*i + 3: damping     (motor kd from yaml)
  // The DM motor's MIT loop computes:
  //   tau_motor = kp*(pos - q_meas) + kd*(vel - v_meas) + tau_ff
  // where tau_ff comes from gravity_compensation_controller via the
  // separate effort interface.
  for (const auto & joint_name : joint_names_) {
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
    config.names.push_back(joint_name + "/stiffness");
    config.names.push_back(joint_name + "/damping");
  }

  return config;
}

controller_interface::InterfaceConfiguration
CartesianPositionControllerPlugin::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // State stride MUST match kStateStride in the header:
  //   kStateStride*i + 0: measured position
  //   kStateStride*i + 1: measured velocity
  const auto & names = state_joint_names_.empty() ? joint_names_ : state_joint_names_;
  for (const auto & joint_name : names) {
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
  }

  return config;
}

controller_interface::CallbackReturn CartesianPositionControllerPlugin::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", std::vector<std::string>());
    auto_declare<std::vector<std::string>>("state_joints", std::vector<std::string>());
    // Per-joint motor PD gains. Length MUST equal len(joints), in the
    // same order; declared with empty defaults so on_configure() can
    // catch missing yaml entries explicitly.
    auto_declare<std::vector<double>>("kp_gains", std::vector<double>());
    auto_declare<std::vector<double>>("kd_gains", std::vector<double>());
    auto_declare<std::string>("left_ee_frame", "left_link_7");
    auto_declare<std::string>("right_ee_frame", "right_link_7");
    auto_declare<int>("ik_max_iter", 100);
    auto_declare<double>("ik_eps", 1e-4);
    auto_declare<double>("ik_damping", 1e-3);
    auto_declare<double>("ik_dt", 1.0);
    auto_declare<double>("position_interpolation_speed", 2.0);
    auto_declare<double>("cartesian_interpolation_rate", 50.0);
    auto_declare<bool>("singularity_detection_enabled", true);
    auto_declare<bool>("singularity_protection_enabled", true);
    auto_declare<double>("arm_straight_min_bend_angle", 0.20);
    auto_declare<double>("ik_min_singular_value", 1.0e-3);
    auto_declare<bool>("enable_arm_angle_control", false);
    auto_declare<double>("k_phi", 1.0);
    auto_declare<double>("phi_filter_alpha", 0.1);
    auto_declare<double>("tracker_scale", 1.0);
    auto_declare<double>("damping_ee", 1e-3);
    auto_declare<double>("damping_phi", 1e-2);
    auto_declare<double>("max_qdot_phi", 0.5);
    auto_declare<double>("max_qdot_total", 0.0);
    auto_declare<double>("arm_angle_min_axis_norm", 1e-4);
    auto_declare<std::string>("left_shoulder_frame", "left_link_1");
    auto_declare<std::string>("right_shoulder_frame", "right_link_1");
    auto_declare<std::string>("left_elbow_frame", "left_link_4");
    auto_declare<std::string>("right_elbow_frame", "right_link_4");
    auto_declare<std::string>("left_wrist_frame", "left_link_6");
    auto_declare<std::string>("right_wrist_frame", "right_link_6");

  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianPositionControllerPlugin::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Get parameters
  joint_names_ = get_node()->get_parameter("joints").as_string_array();
  const auto state_only_joint_names =
    get_node()->get_parameter("state_joints").as_string_array();
  kp_gains_   = get_node()->get_parameter("kp_gains").as_double_array();
  kd_gains_   = get_node()->get_parameter("kd_gains").as_double_array();
  left_ee_frame_ = get_node()->get_parameter("left_ee_frame").as_string();
  right_ee_frame_ = get_node()->get_parameter("right_ee_frame").as_string();
  ik_max_iter_ = get_node()->get_parameter("ik_max_iter").as_int();
  ik_eps_ = get_node()->get_parameter("ik_eps").as_double();
  ik_damping_ = get_node()->get_parameter("ik_damping").as_double();
  ik_dt_ = get_node()->get_parameter("ik_dt").as_double();
  position_interpolation_speed_ = get_node()->get_parameter("position_interpolation_speed").as_double();
  cartesian_interpolation_rate_ =
    get_node()->get_parameter("cartesian_interpolation_rate").as_double();
  singularity_detection_enabled_ =
    get_node()->get_parameter("singularity_detection_enabled").as_bool();
  singularity_protection_enabled_ =
    get_node()->get_parameter("singularity_protection_enabled").as_bool();
  arm_straight_min_bend_angle_ =
    get_node()->get_parameter("arm_straight_min_bend_angle").as_double();
  ik_min_singular_value_ = get_node()->get_parameter("ik_min_singular_value").as_double();
  enable_arm_angle_control_ = get_node()->get_parameter("enable_arm_angle_control").as_bool();
  k_phi_ = get_node()->get_parameter("k_phi").as_double();
  phi_filter_alpha_ = get_node()->get_parameter("phi_filter_alpha").as_double();
  tracker_scale_ = get_node()->get_parameter("tracker_scale").as_double();
  damping_ee_ = get_node()->get_parameter("damping_ee").as_double();
  damping_phi_ = get_node()->get_parameter("damping_phi").as_double();
  max_qdot_phi_ = get_node()->get_parameter("max_qdot_phi").as_double();
  max_qdot_total_ = get_node()->get_parameter("max_qdot_total").as_double();
  arm_angle_min_axis_norm_ = get_node()->get_parameter("arm_angle_min_axis_norm").as_double();
  left_shoulder_frame_ = get_node()->get_parameter("left_shoulder_frame").as_string();
  right_shoulder_frame_ = get_node()->get_parameter("right_shoulder_frame").as_string();
  left_elbow_frame_ = get_node()->get_parameter("left_elbow_frame").as_string();
  right_elbow_frame_ = get_node()->get_parameter("right_elbow_frame").as_string();
  left_wrist_frame_ = get_node()->get_parameter("left_wrist_frame").as_string();
  right_wrist_frame_ = get_node()->get_parameter("right_wrist_frame").as_string();

  if (joint_names_.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "No joints specified in 'joints' parameter!");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (kp_gains_.size() != joint_names_.size() ||
      kd_gains_.size() != joint_names_.size())
  {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "kp_gains (%zu) and kd_gains (%zu) must both have size == joints (%zu); "
                 "fill in dual_arm_controllers.yaml -> cartesian_position_controller.",
                 kp_gains_.size(), kd_gains_.size(), joint_names_.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  // Reject negatives -- DM expects non-negative kp/kd.
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    if (kp_gains_[i] < 0.0 || kd_gains_[i] < 0.0) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Joint '%s': negative gain (kp=%.3f, kd=%.3f) is not allowed",
                   joint_names_[i].c_str(), kp_gains_[i], kd_gains_[i]);
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  if (phi_filter_alpha_ < 0.0 || phi_filter_alpha_ > 1.0 ||
      damping_ee_ < 0.0 || damping_phi_ < 0.0 ||
      max_qdot_phi_ < 0.0 || max_qdot_total_ < 0.0 ||
      arm_angle_min_axis_norm_ <= 0.0)
  {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Invalid arm-angle parameters: alpha in [0,1], damping/max_qdot >=0, min_axis_norm >0 required");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (cartesian_interpolation_rate_ <= 0.0) {
    RCLCPP_WARN(get_node()->get_logger(),
                "cartesian_interpolation_rate <= 0; clamping to 50 Hz");
    cartesian_interpolation_rate_ = 50.0;
  }
  if (arm_straight_min_bend_angle_ < 0.0 || ik_min_singular_value_ < 0.0) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Invalid singularity parameters: bend and singular-value thresholds must be >= 0");
    return controller_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "Configuring CartesianPositionController with %zu joints", joint_names_.size());

  // Get URDF from robot_description parameter
  std::string robot_description;
  if (!get_node()->get_parameter("robot_description", robot_description)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get 'robot_description' parameter!");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (robot_description.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "robot_description parameter is empty!");
    return controller_interface::CallbackReturn::ERROR;
  }

  // Initialize dynamics library
  dynamics_ = std::make_unique<eiriarm_dynamics::EiriarmDynamics>();
  if (!dynamics_->initFromURDF(robot_description)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize dynamics from URDF!");
    return controller_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(get_node()->get_logger(), 
              "Dynamics initialized. nq=%d, nv=%d", 
              dynamics_->getNq(), dynamics_->getNv());

  // Resolve end-effector frame IDs
  left_frame_id_ = dynamics_->getFrameId(left_ee_frame_);
  right_frame_id_ = dynamics_->getFrameId(right_ee_frame_);
  left_shoulder_frame_id_ = dynamics_->getFrameId(left_shoulder_frame_);
  right_shoulder_frame_id_ = dynamics_->getFrameId(right_shoulder_frame_);
  left_elbow_frame_id_ = dynamics_->getFrameId(left_elbow_frame_);
  right_elbow_frame_id_ = dynamics_->getFrameId(right_elbow_frame_);
  left_wrist_frame_id_ = dynamics_->getFrameId(left_wrist_frame_);
  right_wrist_frame_id_ = dynamics_->getFrameId(right_wrist_frame_);

  if (left_frame_id_ < 0) {
    RCLCPP_ERROR(get_node()->get_logger(), 
                 "Left EE frame '%s' not found in model!", left_ee_frame_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (right_frame_id_ < 0) {
    RCLCPP_ERROR(get_node()->get_logger(), 
                 "Right EE frame '%s' not found in model!", right_ee_frame_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (enable_arm_angle_control_ || singularity_detection_enabled_) {
    if (left_shoulder_frame_id_ < 0 || left_elbow_frame_id_ < 0 || left_wrist_frame_id_ < 0) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Left shoulder/elbow/wrist frames not found: shoulder='%s' elbow='%s' wrist='%s'",
                   left_shoulder_frame_.c_str(), left_elbow_frame_.c_str(),
                   left_wrist_frame_.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    if (right_shoulder_frame_id_ < 0 || right_elbow_frame_id_ < 0 || right_wrist_frame_id_ < 0) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Right shoulder/elbow/wrist frames not found: shoulder='%s' elbow='%s' wrist='%s'",
                   right_shoulder_frame_.c_str(), right_elbow_frame_.c_str(),
                   right_wrist_frame_.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(get_node()->get_logger(), 
              "Left EE frame: %s (id=%d), Right EE frame: %s (id=%d)",
              left_ee_frame_.c_str(), left_frame_id_,
              right_ee_frame_.c_str(), right_frame_id_);
  RCLCPP_INFO(get_node()->get_logger(),
              "Arm-angle nullspace control: %s (k_phi=%.3f, alpha=%.3f, tracker_scale=%.3f)",
              enable_arm_angle_control_ ? "enabled" : "disabled",
              k_phi_, phi_filter_alpha_, tracker_scale_);

  // Initialize state vectors
  q_ = Eigen::VectorXd::Zero(dynamics_->getNq());
  v_ = Eigen::VectorXd::Zero(dynamics_->getNv());
  q_desired_ = Eigen::VectorXd::Zero(dynamics_->getNq());
  q_command_ = Eigen::VectorXd::Zero(dynamics_->getNq());

  // Build state interface list: state-only joints first, then all commanded joints.
  // In the waist+dual_arm model this lets FK/IK see the live waist pose while
  // this controller still commands only the arm joints.
  state_joint_names_.clear();
  auto append_unique_state_joint = [this](const std::string& name) {
    if (std::find(state_joint_names_.begin(), state_joint_names_.end(), name) ==
        state_joint_names_.end())
    {
      state_joint_names_.push_back(name);
    }
  };
  for (const auto& name : state_only_joint_names) {
    append_unique_state_joint(name);
  }
  for (const auto& name : joint_names_) {
    append_unique_state_joint(name);
  }

  std::map<std::string, int> joint_name_to_idx_v;
  for (int j = 1; j < dynamics_->getNumJoints() + 1; ++j) {
    const auto name = dynamics_->getJointName(j);
    if (!name.empty()) {
      joint_name_to_idx_v[name] = dynamics_->getJointIdxV(j);
    }
  }

  auto resolve_idx_v = [&](const std::string& name) {
    const auto it = joint_name_to_idx_v.find(name);
    return it == joint_name_to_idx_v.end() ? -1 : it->second;
  };

  const std::set<std::string> commanded_joints(joint_names_.begin(), joint_names_.end());
  state_joint_idx_v_.resize(state_joint_names_.size(), -1);
  state_only_joint_idx_v_.clear();
  for (size_t i = 0; i < state_joint_names_.size(); ++i) {
    state_joint_idx_v_[i] = resolve_idx_v(state_joint_names_[i]);
    if (state_joint_idx_v_[i] < 0) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "State joint '%s' not found in Pinocchio model!",
                   state_joint_names_[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    if (commanded_joints.find(state_joint_names_[i]) == commanded_joints.end()) {
      state_only_joint_idx_v_.push_back(state_joint_idx_v_[i]);
    }
  }

  joint_idx_v_.resize(joint_names_.size(), -1);
  command_state_indices_.resize(joint_names_.size(), 0);
  left_joint_idx_v_.clear();
  right_joint_idx_v_.clear();
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    joint_idx_v_[i] = resolve_idx_v(joint_names_[i]);
    if (joint_idx_v_[i] < 0) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Joint '%s' not found in Pinocchio model!", joint_names_[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }

    const auto state_it =
      std::find(state_joint_names_.begin(), state_joint_names_.end(), joint_names_[i]);
    if (state_it == state_joint_names_.end()) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Internal error: commanded joint '%s' missing from state interface list",
                   joint_names_[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    command_state_indices_[i] =
      static_cast<size_t>(std::distance(state_joint_names_.begin(), state_it));

    RCLCPP_INFO(get_node()->get_logger(),
                "  %-15s  idx_v=%2d  kp=%6.2f  kd=%6.3f",
                joint_names_[i].c_str(), joint_idx_v_[i],
                kp_gains_[i], kd_gains_[i]);
    if (joint_names_[i].find("left_") == 0) {
      left_joint_idx_v_.push_back(joint_idx_v_[i]);
    } else if (joint_names_[i].find("right_") == 0) {
      right_joint_idx_v_.push_back(joint_idx_v_[i]);
    }
  }

  if (!state_only_joint_idx_v_.empty()) {
    RCLCPP_INFO(get_node()->get_logger(),
                "Reading %zu state-only joints for FK/IK context; commanding %zu joints",
                state_only_joint_idx_v_.size(), joint_names_.size());
  }

  // Create subscribers for target poses with realtime buffer
  left_target_sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
    "~/left_target_pose", 10,
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      this->leftTargetCallback(msg);
    });

  right_target_sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
    "~/right_target_pose", 10,
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      this->rightTargetCallback(msg);
    });

  left_target_trajectory_sub_ =
    get_node()->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
    "~/left_target_trajectory", 10,
    [this](const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg) {
      this->leftTargetTrajectoryCallback(msg);
    });

  right_target_trajectory_sub_ =
    get_node()->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
    "~/right_target_trajectory", 10,
    [this](const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg) {
      this->rightTargetTrajectoryCallback(msg);
    });

  left_delta_trajectory_sub_ =
    get_node()->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
    "~/left_delta_trajectory", 10,
    [this](const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg) {
      this->leftDeltaTrajectoryCallback(msg);
    });

  right_delta_trajectory_sub_ =
    get_node()->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
    "~/right_delta_trajectory", 10,
    [this](const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg) {
      this->rightDeltaTrajectoryCallback(msg);
    });

  left_hand_point_sub_ = get_node()->create_subscription<geometry_msgs::msg::PointStamped>(
    "~/left_hand_point", 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
      this->leftHandPointCallback(msg);
    });

  right_hand_point_sub_ = get_node()->create_subscription<geometry_msgs::msg::PointStamped>(
    "~/right_hand_point", 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
      this->rightHandPointCallback(msg);
    });

  left_tracker_point_sub_ = get_node()->create_subscription<geometry_msgs::msg::PointStamped>(
    "~/left_tracker_point", 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
      this->leftTrackerPointCallback(msg);
    });

  right_tracker_point_sub_ = get_node()->create_subscription<geometry_msgs::msg::PointStamped>(
    "~/right_tracker_point", 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
      this->rightTrackerPointCallback(msg);
    });

  left_arm_angle_reset_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
    "~/left_arm_angle_reset", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      this->leftArmAngleResetCallback(msg);
    });

  right_arm_angle_reset_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
    "~/right_arm_angle_reset", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      this->rightArmAngleResetCallback(msg);
    });

  // Create homing subscriber
  homing_sub_ = get_node()->create_subscription<std_msgs::msg::String>(
    "~/joint_homing", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      this->homingCallback(msg);
    });

  // Create feedback publisher
  feedback_pub_ = get_node()->create_publisher<sensor_msgs::msg::JointState>(
    "~/joint_position_feedback", 10);
  homing_status_pub_ = get_node()->create_publisher<std_msgs::msg::String>(
    "~/homing_status", 10);
  left_homing_fk_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
    "~/left_homing_fk", 10);
  right_homing_fk_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
    "~/right_homing_fk", 10);
  // Live EE pose. We publish every tick (gated on subscription count so
  // it is free while no one listens). Uses BestEffort QoS with a small
  // history -- consumers like rqt_plot only need the latest sample, and
  // we never want to back-pressure the RT update().
  rclcpp::QoS state_qos(rclcpp::KeepLast(1));
  state_qos.best_effort();
  left_cartesian_state_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
    "~/left_cartesian_state", state_qos);
  right_cartesian_state_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
    "~/right_cartesian_state", state_qos);
  left_arm_angle_debug_pub_ = get_node()->create_publisher<std_msgs::msg::Float64MultiArray>(
    "~/left_arm_angle_debug", state_qos);
  right_arm_angle_debug_pub_ = get_node()->create_publisher<std_msgs::msg::Float64MultiArray>(
    "~/right_arm_angle_debug", state_qos);
  singularity_debug_pub_ = get_node()->create_publisher<std_msgs::msg::Float64MultiArray>(
    "~/singularity_debug", state_qos);
  singularity_status_pub_ = get_node()->create_publisher<std_msgs::msg::String>(
    "~/singularity_status", 10);

  // Initialize realtime buffers
  auto empty_msg = std::make_shared<geometry_msgs::msg::PoseStamped>();
  rt_left_target_.writeFromNonRT(empty_msg);
  rt_right_target_.writeFromNonRT(empty_msg);
  auto empty_traj_msg = std::make_shared<trajectory_msgs::msg::MultiDOFJointTrajectory>();
  rt_left_target_trajectory_.writeFromNonRT(empty_traj_msg);
  rt_right_target_trajectory_.writeFromNonRT(empty_traj_msg);
  rt_left_delta_trajectory_.writeFromNonRT(empty_traj_msg);
  rt_right_delta_trajectory_.writeFromNonRT(empty_traj_msg);
  auto empty_point_msg = std::make_shared<geometry_msgs::msg::PointStamped>();
  rt_left_hand_point_.writeFromNonRT(empty_point_msg);
  rt_right_hand_point_.writeFromNonRT(empty_point_msg);
  rt_left_tracker_point_.writeFromNonRT(empty_point_msg);
  rt_right_tracker_point_.writeFromNonRT(empty_point_msg);
  RCLCPP_INFO(get_node()->get_logger(), "CartesianPositionController configured successfully");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianPositionControllerPlugin::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const size_t n = joint_names_.size();
  const size_t state_n = state_joint_names_.size();
  if (state_interfaces_.size() != state_n * kStateStride) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Expected %zu state interfaces, got %zu",
                 state_n * kStateStride, state_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  if (command_interfaces_.size() != n * kCmdStride) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Expected %zu command interfaces, got %zu",
                 n * kCmdStride, command_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (command_state_indices_.size() != n) {
    RCLCPP_ERROR(get_node()->get_logger(), "Command/state index map is not configured");
    return controller_interface::CallbackReturn::ERROR;
  }

  // Reset flags
  left_target_received_ = false;
  right_target_received_ = false;
  left_hand_point_received_ = false;
  right_hand_point_received_ = false;
  left_tracker_point_received_ = false;
  right_tracker_point_received_ = false;
  initial_pose_captured_ = false;
  homing_requested_.store(false);
  homing_left_ = false;
  homing_right_ = false;
  left_target_pending_ = false;
  right_target_pending_ = false;
  left_target_trajectory_pending_ = false;
  right_target_trajectory_pending_ = false;
  left_delta_trajectory_pending_ = false;
  right_delta_trajectory_pending_ = false;
  left_arm_angle_pending_ = false;
  right_arm_angle_pending_ = false;
  left_cartesian_interpolation_.active = false;
  right_cartesian_interpolation_.active = false;
  left_has_last_rd_ = false;
  right_has_last_rd_ = false;
  left_has_arm_angle_baseline_ = false;
  right_has_arm_angle_baseline_ = false;
  left_filtered_e_phi_ = 0.0;
  right_filtered_e_phi_ = 0.0;
  left_target_seq_consumed_ = left_target_seq_.load(std::memory_order_relaxed);
  right_target_seq_consumed_ = right_target_seq_.load(std::memory_order_relaxed);
  left_target_trajectory_seq_consumed_ =
    left_target_trajectory_seq_.load(std::memory_order_relaxed);
  right_target_trajectory_seq_consumed_ =
    right_target_trajectory_seq_.load(std::memory_order_relaxed);
  left_delta_trajectory_seq_consumed_ =
    left_delta_trajectory_seq_.load(std::memory_order_relaxed);
  right_delta_trajectory_seq_consumed_ =
    right_delta_trajectory_seq_.load(std::memory_order_relaxed);
  left_arm_angle_seq_consumed_ = left_arm_angle_seq_.load(std::memory_order_relaxed);
  right_arm_angle_seq_consumed_ = right_arm_angle_seq_.load(std::memory_order_relaxed);

  // Bumpless start: pre-write a "hold here" command tuple before update()
  // runs. We seed cmd_pos with the measured joint position, kp/kd at the
  // yaml values, and cmd_vel = 0. The motor's MIT-mode loop then reads
  //   tau = kp*(q_meas - q_meas) + kd*(0 - v_meas) + tau_ff_gravity
  //       = -kd*v_meas (small) + tau_ff_gravity
  // i.e. zero correction torque on top of whatever the gravity controller
  // is already applying, so there is no kp-step-induced jolt at handoff.
  for (size_t i = 0; i < n; ++i) {
    const size_t state_i = command_state_indices_[i];
    const double q = state_interfaces_[state_i * kStateStride + 0].get_value();
    command_interfaces_[i * kCmdStride + 0].set_value(q);              // position
    command_interfaces_[i * kCmdStride + 1].set_value(0.0);            // velocity
    command_interfaces_[i * kCmdStride + 2].set_value(kp_gains_[i]);   // stiffness (kp)
    command_interfaces_[i * kCmdStride + 3].set_value(kd_gains_[i]);   // damping   (kd)
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "CartesianPositionController activated; holding current pose. "
              "Waiting for ~/left_target_pose / ~/right_target_pose.");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianPositionControllerPlugin::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Graceful handoff: zero kp/kd and cmd_vel, set cmd_pos to current measured
  // position. With kp == kd == 0 the dm_hardware_interface's bumpless mirror
  // takes over and tracks live motor position, so even if no other controller
  // immediately claims these interfaces the motor cannot snap to a stale
  // setpoint. Same pattern as JointPositionController::on_deactivate.
  const size_t n = joint_names_.size();
  for (size_t i = 0; i < n; ++i) {
    const size_t state_i = command_state_indices_[i];
    const double q = state_interfaces_[state_i * kStateStride + 0].get_value();
    command_interfaces_[i * kCmdStride + 0].set_value(q);     // position
    command_interfaces_[i * kCmdStride + 1].set_value(0.0);   // velocity
    command_interfaces_[i * kCmdStride + 2].set_value(0.0);   // stiffness (kp)
    command_interfaces_[i * kCmdStride + 3].set_value(0.0);   // damping   (kd)
  }
  RCLCPP_INFO(get_node()->get_logger(), "CartesianPositionController deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

void CartesianPositionControllerPlugin::leftTargetCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  left_cartesian_interpolation_.active = false;
  left_target_trajectory_pending_ = false;
  left_target_trajectory_seq_consumed_ =
    left_target_trajectory_seq_.load(std::memory_order_relaxed);
  left_delta_trajectory_pending_ = false;
  left_delta_trajectory_seq_consumed_ =
    left_delta_trajectory_seq_.load(std::memory_order_relaxed);
  rt_left_target_.writeFromNonRT(msg);
  left_target_received_ = true;
  left_target_pending_ = true;
  left_target_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::rightTargetCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  right_cartesian_interpolation_.active = false;
  right_target_trajectory_pending_ = false;
  right_target_trajectory_seq_consumed_ =
    right_target_trajectory_seq_.load(std::memory_order_relaxed);
  right_delta_trajectory_pending_ = false;
  right_delta_trajectory_seq_consumed_ =
    right_delta_trajectory_seq_.load(std::memory_order_relaxed);
  rt_right_target_.writeFromNonRT(msg);
  right_target_received_ = true;
  right_target_pending_ = true;
  right_target_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::leftTargetTrajectoryCallback(
  const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg)
{
  rt_left_target_trajectory_.writeFromNonRT(msg);
  left_delta_trajectory_pending_ = false;
  left_delta_trajectory_seq_consumed_ =
    left_delta_trajectory_seq_.load(std::memory_order_relaxed);
  left_target_trajectory_pending_ = true;
  left_target_trajectory_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::rightTargetTrajectoryCallback(
  const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg)
{
  rt_right_target_trajectory_.writeFromNonRT(msg);
  right_delta_trajectory_pending_ = false;
  right_delta_trajectory_seq_consumed_ =
    right_delta_trajectory_seq_.load(std::memory_order_relaxed);
  right_target_trajectory_pending_ = true;
  right_target_trajectory_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::leftDeltaTrajectoryCallback(
  const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg)
{
  rt_left_delta_trajectory_.writeFromNonRT(msg);
  left_target_trajectory_pending_ = false;
  left_target_trajectory_seq_consumed_ =
    left_target_trajectory_seq_.load(std::memory_order_relaxed);
  left_delta_trajectory_pending_ = true;
  left_delta_trajectory_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::rightDeltaTrajectoryCallback(
  const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg)
{
  rt_right_delta_trajectory_.writeFromNonRT(msg);
  right_target_trajectory_pending_ = false;
  right_target_trajectory_seq_consumed_ =
    right_target_trajectory_seq_.load(std::memory_order_relaxed);
  right_delta_trajectory_pending_ = true;
  right_delta_trajectory_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::leftHandPointCallback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  rt_left_hand_point_.writeFromNonRT(msg);
  left_hand_point_received_ = true;
  left_arm_angle_pending_ = true;
  left_arm_angle_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::rightHandPointCallback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  rt_right_hand_point_.writeFromNonRT(msg);
  right_hand_point_received_ = true;
  right_arm_angle_pending_ = true;
  right_arm_angle_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::leftTrackerPointCallback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  rt_left_tracker_point_.writeFromNonRT(msg);
  left_tracker_point_received_ = true;
  left_arm_angle_pending_ = true;
  left_arm_angle_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::rightTrackerPointCallback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  rt_right_tracker_point_.writeFromNonRT(msg);
  right_tracker_point_received_ = true;
  right_arm_angle_pending_ = true;
  right_arm_angle_seq_.fetch_add(1, std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::leftArmAngleResetCallback(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg || !msg->data) {
    return;
  }
  left_has_last_rd_ = false;
  left_has_arm_angle_baseline_ = false;
  left_filtered_e_phi_ = 0.0;
  left_arm_angle_pending_ = false;
  left_arm_angle_seq_consumed_ = left_arm_angle_seq_.load(std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::rightArmAngleResetCallback(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg || !msg->data) {
    return;
  }
  right_has_last_rd_ = false;
  right_has_arm_angle_baseline_ = false;
  right_filtered_e_phi_ = 0.0;
  right_arm_angle_pending_ = false;
  right_arm_angle_seq_consumed_ = right_arm_angle_seq_.load(std::memory_order_relaxed);
}

void CartesianPositionControllerPlugin::homingCallback(
  const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg->data.empty()) {
    homing_request_arm_ = msg->data;  // "left", "right", or "both"
    homing_requested_.store(true);
  }
}

std::string CartesianPositionControllerPlugin::normalizeFrameId(const std::string& frame_id) const
{
  std::string frame = frame_id;
  while (!frame.empty() && frame.front() == '/') {
    frame.erase(frame.begin());
  }
  return frame;
}

bool CartesianPositionControllerPlugin::isRootFrameId(const std::string& frame_id) const
{
  const std::string frame = normalizeFrameId(frame_id);
  return frame.empty() || frame == "base_footprint" || frame == "base_link" || frame == "world";
}

bool CartesianPositionControllerPlugin::framePoseInRoot(
  const std::string& frame_id,
  pinocchio::SE3& root_T_frame)
{
  const std::string frame = normalizeFrameId(frame_id);
  if (isRootFrameId(frame)) {
    root_T_frame = pinocchio::SE3::Identity();
    return true;
  }

  int frame_index = -1;
  auto it = frame_id_cache_.find(frame);
  if (it == frame_id_cache_.end()) {
    frame_index = dynamics_->getFrameId(frame);
    frame_id_cache_[frame] = frame_index;
  } else {
    frame_index = it->second;
  }

  if (frame_index < 0) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "Target frame '%s' not found in robot_description; rejecting Cartesian target",
      frame.c_str());
    return false;
  }

  try {
    root_T_frame = dynamics_->computeFK(frame_index);
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "FK failed for target frame '%s': %s", frame.c_str(), e.what());
    return false;
  }
  return true;
}

bool CartesianPositionControllerPlugin::poseMsgToRootSE3(
  const geometry_msgs::msg::PoseStamped& msg,
  pinocchio::SE3& root_T_target)
{
  Eigen::Quaterniond quat(
    msg.pose.orientation.w,
    msg.pose.orientation.x,
    msg.pose.orientation.y,
    msg.pose.orientation.z);
  if (quat.norm() < 1e-6) {
    quat = Eigen::Quaterniond::Identity();
  } else {
    quat.normalize();
  }

  const pinocchio::SE3 frame_T_target(
    quat.toRotationMatrix(),
    Eigen::Vector3d(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z));

  pinocchio::SE3 root_T_frame;
  if (!framePoseInRoot(msg.header.frame_id, root_T_frame)) {
    return false;
  }
  root_T_target = root_T_frame.act(frame_T_target);
  return true;
}

bool CartesianPositionControllerPlugin::pointMsgToRootVector(
  const geometry_msgs::msg::PointStamped& msg,
  Eigen::Vector3d& root_point)
{
  pinocchio::SE3 root_T_frame;
  if (!framePoseInRoot(msg.header.frame_id, root_T_frame)) {
    return false;
  }
  root_point = root_T_frame.act(Eigen::Vector3d(msg.point.x, msg.point.y, msg.point.z));
  return true;
}

bool CartesianPositionControllerPlugin::trajectoryGoalToRootSE3(
  const trajectory_msgs::msg::MultiDOFJointTrajectory& msg,
  pinocchio::SE3& root_T_goal,
  double& duration_sec)
{
  if (msg.points.empty()) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Cartesian target trajectory is empty; ignoring");
    return false;
  }

  const auto& point = msg.points.front();
  if (point.transforms.empty()) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Cartesian target trajectory point has no transform; ignoring");
    return false;
  }

  const auto& tf = point.transforms.front();
  geometry_msgs::msg::PoseStamped pose;
  pose.header = msg.header;
  pose.pose.position.x = tf.translation.x;
  pose.pose.position.y = tf.translation.y;
  pose.pose.position.z = tf.translation.z;
  pose.pose.orientation = tf.rotation;

  duration_sec =
    static_cast<double>(point.time_from_start.sec) +
    static_cast<double>(point.time_from_start.nanosec) * 1.0e-9;
  if (duration_sec < 0.0) {
    duration_sec = 0.0;
  }
  return poseMsgToRootSE3(pose, root_T_goal);
}

bool CartesianPositionControllerPlugin::deltaTrajectoryGoalToRootSE3(
  const trajectory_msgs::msg::MultiDOFJointTrajectory& msg,
  int ee_frame_id,
  const std::string& ee_frame_name,
  pinocchio::SE3& root_T_goal,
  double& duration_sec)
{
  if (msg.points.empty()) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Cartesian delta trajectory is empty; ignoring");
    return false;
  }

  const auto& point = msg.points.front();
  if (point.transforms.empty()) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Cartesian delta trajectory point has no transform; ignoring");
    return false;
  }

  duration_sec =
    static_cast<double>(point.time_from_start.sec) +
    static_cast<double>(point.time_from_start.nanosec) * 1.0e-9;
  if (duration_sec < 0.0) {
    duration_sec = 0.0;
  }

  pinocchio::SE3 root_T_ee;
  try {
    root_T_ee = dynamics_->computeFK(ee_frame_id);
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "Cannot start Cartesian delta interpolation; FK failed: %s", e.what());
    return false;
  }

  const auto& tf = point.transforms.front();
  Eigen::Quaterniond q_delta(
    tf.rotation.w,
    tf.rotation.x,
    tf.rotation.y,
    tf.rotation.z);
  if (q_delta.norm() < 1.0e-6) {
    q_delta = Eigen::Quaterniond::Identity();
  } else {
    q_delta.normalize();
  }

  const Eigen::Vector3d frame_delta_p(
    tf.translation.x,
    tf.translation.y,
    tf.translation.z);

  pinocchio::SE3 root_T_delta_frame;
  const std::string delta_frame = normalizeFrameId(msg.header.frame_id);
  const std::string ee_frame = normalizeFrameId(ee_frame_name);
  if (delta_frame.empty() ||
      delta_frame == "ee" ||
      delta_frame == "tool" ||
      delta_frame == ee_frame) {
    root_T_delta_frame = root_T_ee;
  } else if (!framePoseInRoot(delta_frame, root_T_delta_frame)) {
    return false;
  }

  const Eigen::Matrix3d root_R_frame = root_T_delta_frame.rotation();
  const Eigen::Matrix3d root_R_delta =
    root_R_frame * q_delta.toRotationMatrix() * root_R_frame.transpose();

  root_T_goal = pinocchio::SE3(
    root_R_delta * root_T_ee.rotation(),
    root_T_ee.translation() + root_R_frame * frame_delta_p);
  return true;
}

bool CartesianPositionControllerPlugin::startCartesianInterpolation(
  CartesianInterpolation& interpolation,
  int ee_frame_id,
  const pinocchio::SE3& root_T_goal,
  double duration_sec,
  const rclcpp::Time& now)
{
  try {
    interpolation.root_T_start = dynamics_->computeFK(ee_frame_id);
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "Cannot start Cartesian interpolation; FK failed: %s", e.what());
    interpolation.active = false;
    return false;
  }

  interpolation.root_T_goal = root_T_goal;
  interpolation.duration_sec = std::max(0.0, duration_sec);
  interpolation.start_time_sec = now.seconds();
  interpolation.next_sample_time_sec = now.seconds();
  interpolation.active = true;
  return true;
}

geometry_msgs::msg::PoseStamped::SharedPtr
CartesianPositionControllerPlugin::sampleCartesianInterpolation(
  CartesianInterpolation& interpolation,
  const rclcpp::Time& now)
{
  if (!interpolation.active) {
    return nullptr;
  }

  const double now_sec = now.seconds();
  const double sample_period = 1.0 / std::max(1.0, cartesian_interpolation_rate_);
  if (now_sec + 1.0e-9 < interpolation.next_sample_time_sec) {
    return nullptr;
  }

  double alpha = 1.0;
  if (interpolation.duration_sec > 1.0e-9) {
    alpha = (now_sec - interpolation.start_time_sec) / interpolation.duration_sec;
    alpha = std::max(0.0, std::min(1.0, alpha));
  }

  const Eigen::Vector3d p =
    (1.0 - alpha) * interpolation.root_T_start.translation() +
    alpha * interpolation.root_T_goal.translation();

  Eigen::Quaterniond q0(interpolation.root_T_start.rotation());
  Eigen::Quaterniond q1(interpolation.root_T_goal.rotation());
  q0.normalize();
  q1.normalize();
  const Eigen::Quaterniond q = q0.slerp(alpha, q1).normalized();

  auto msg = std::make_shared<geometry_msgs::msg::PoseStamped>();
  msg->header.stamp = now;
  msg->header.frame_id = "base_footprint";
  msg->pose.position.x = p.x();
  msg->pose.position.y = p.y();
  msg->pose.position.z = p.z();
  msg->pose.orientation.x = q.x();
  msg->pose.orientation.y = q.y();
  msg->pose.orientation.z = q.z();
  msg->pose.orientation.w = q.w();

  if (alpha >= 1.0 - 1.0e-9) {
    interpolation.active = false;
  } else {
    interpolation.next_sample_time_sec = now_sec + sample_period;
  }
  return msg;
}

CartesianPositionControllerPlugin::ArmAngleReference
CartesianPositionControllerPlugin::computeArmAngleReference(
  const pinocchio::SE3& target_pose,
  int ee_frame_id,
  int wrist_frame_id,
  int shoulder_frame_id,
  int elbow_frame_id,
  const geometry_msgs::msg::PointStamped::SharedPtr& hand_msg,
  const geometry_msgs::msg::PointStamped::SharedPtr& tracker_msg,
  Eigen::Vector3d& filtered_rd,
  bool& has_filtered_rd,
  Eigen::Vector3d& human_baseline_rd,
  Eigen::Vector3d& robot_baseline_rd,
  bool& has_arm_angle_baseline,
  double& filtered_e_phi)
{
  ArmAngleReference ref;
  if (!hand_msg || !tracker_msg ||
      ee_frame_id < 0 || wrist_frame_id < 0 || shoulder_frame_id < 0 || elbow_frame_id < 0) {
    return ref;
  }

  auto normalize_vec = [this](const Eigen::Vector3d& v, Eigen::Vector3d& out) {
    const double n = v.norm();
    if (n < arm_angle_min_axis_norm_ || !std::isfinite(n)) {
      out.setZero();
      return false;
    }
    out = v / n;
    return true;
  };
  auto project_perp = [](const Eigen::Vector3d& v, const Eigen::Vector3d& axis) {
    return v - v.dot(axis) * axis;
  };
  auto signed_angle = [](const Eigen::Vector3d& from,
                         const Eigen::Vector3d& to,
                         const Eigen::Vector3d& axis) {
    return std::atan2(axis.dot(from.cross(to)), from.dot(to));
  };
  try {
    const pinocchio::SE3 ee_now = dynamics_->computeFK(ee_frame_id);
    const pinocchio::SE3 wrist_now = dynamics_->computeFK(wrist_frame_id);
    const pinocchio::SE3 ee_M_wrist = ee_now.actInv(wrist_now);
    ref.wrist_target = target_pose.act(ee_M_wrist).translation();

    const pinocchio::SE3 shoulder_pose = dynamics_->computeFK(shoulder_frame_id);
    const pinocchio::SE3 elbow_pose = dynamics_->computeFK(elbow_frame_id);
    const Eigen::Vector3d shoulder = shoulder_pose.translation();
    const Eigen::Vector3d elbow = elbow_pose.translation();

    Eigen::Vector3d axis;
    if (!normalize_vec(ref.wrist_target - shoulder, axis)) {
      return ref;
    }

    Eigen::Vector3d hand;
    Eigen::Vector3d tracker;
    if (!pointMsgToRootVector(*hand_msg, hand) ||
        !pointMsgToRootVector(*tracker_msg, tracker)) {
      return ref;
    }
    ref.d_ht_robot = tracker - hand;
    const Eigen::Vector3d virtual_tracker =
      ref.wrist_target + tracker_scale_ * ref.d_ht_robot;

    const Eigen::Vector3d rd_raw = project_perp(virtual_tracker - shoulder, axis);
    ref.rd_raw_norm = rd_raw.norm();

    const Eigen::Vector3d r_now_raw = project_perp(elbow - shoulder, axis);
    ref.r_now_raw_norm = r_now_raw.norm();
    Eigen::Vector3d r_now;
    if (!normalize_vec(r_now_raw, r_now)) {
      return ref;
    }

    Eigen::Vector3d human_rd_now;
    if (!normalize_vec(rd_raw, human_rd_now)) {
      if (has_filtered_rd) {
        ref.rd_frozen = true;
        ref.rd = filtered_rd;
        ref.raw_e_phi = signed_angle(r_now, ref.rd, axis);
        ref.filtered_e_phi = filtered_e_phi;
        ref.valid = true;
      }
      return ref;
    }

    if (!has_arm_angle_baseline) {
      human_baseline_rd = human_rd_now;
      robot_baseline_rd = r_now;
      filtered_rd = r_now;
      has_filtered_rd = true;
      has_arm_angle_baseline = true;
      filtered_e_phi = 0.0;
      ref.rd = r_now;
      ref.robot_reference_rd = r_now;
      ref.desired_phi = 0.0;
      ref.raw_e_phi = 0.0;
      ref.filtered_e_phi = 0.0;
      ref.baseline_reset = true;
      ref.valid = true;
      return ref;
    }

    Eigen::Vector3d human_base_projected;
    Eigen::Vector3d robot_base_projected;
    if (!normalize_vec(project_perp(human_baseline_rd, axis), human_base_projected) ||
        !normalize_vec(project_perp(robot_baseline_rd, axis), robot_base_projected)) {
      human_baseline_rd = human_rd_now;
      robot_baseline_rd = r_now;
      filtered_rd = r_now;
      has_filtered_rd = true;
      filtered_e_phi = 0.0;
      ref.rd = r_now;
      ref.robot_reference_rd = r_now;
      ref.desired_phi = 0.0;
      ref.baseline_reset = true;
      ref.valid = true;
      return ref;
    }

    ref.human_delta_phi = signed_angle(human_base_projected, human_rd_now, axis);
    const double alpha = std::max(0.0, std::min(1.0, phi_filter_alpha_));
    filtered_e_phi = (1.0 - alpha) * filtered_e_phi + alpha * ref.human_delta_phi;
    ref.desired_phi = filtered_e_phi;
    ref.robot_reference_rd = robot_base_projected;
    ref.rd = r_now;
    filtered_rd = r_now;
    has_filtered_rd = true;
    ref.raw_e_phi = ref.human_delta_phi;
    ref.filtered_e_phi = ref.desired_phi;
    ref.valid = true;
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
      2000, "Arm-angle reference computation failed: %s", e.what());
  }

  return ref;
}

void CartesianPositionControllerPlugin::publishArmAngleDebug(
  const rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr& pub,
  const ArmAngleReference& ref,
  const eiriarm_dynamics::ArmAngleNullspaceDebug& ik_debug)
{
  if (!pub || pub->get_subscription_count() == 0) {
    return;
  }
  std_msgs::msg::Float64MultiArray msg;
  msg.data = {
    ik_debug.e_phi,
    ref.desired_phi,
    ref.rd_raw_norm,
    ref.r_now_raw_norm,
    ik_debug.qdot_ee_norm,
    ik_debug.qdot_phi_norm,
    ik_debug.qdot_cmd_norm,
    ref.rd_frozen ? 1.0 : 0.0,
    ref.d_ht_robot.x(),
    ref.d_ht_robot.y(),
    ref.d_ht_robot.z(),
    ref.human_delta_phi,
    ref.baseline_reset ? 1.0 : 0.0,
    ik_debug.phi_now
  };
  for (const double value : ik_debug.qdot_null_active) {
    msg.data.push_back(value);
  }
  pub->publish(msg);
}

double CartesianPositionControllerPlugin::computeArmBendAngle(
  int shoulder_frame_id,
  int elbow_frame_id,
  int wrist_frame_id)
{
  const Eigen::Vector3d shoulder = dynamics_->computeFK(shoulder_frame_id).translation();
  const Eigen::Vector3d elbow = dynamics_->computeFK(elbow_frame_id).translation();
  const Eigen::Vector3d wrist = dynamics_->computeFK(wrist_frame_id).translation();
  const Eigen::Vector3d upper = shoulder - elbow;
  const Eigen::Vector3d lower = wrist - elbow;
  const double denom = upper.norm() * lower.norm();
  if (denom < 1e-9 || !std::isfinite(denom)) {
    return 0.0;
  }
  const double c = std::max(-1.0, std::min(1.0, upper.dot(lower) / denom));
  return std::max(0.0, M_PI - std::acos(c));
}

double CartesianPositionControllerPlugin::computeMinActiveSingularValue(
  int frame_id,
  const std::vector<int>& active_joint_idx)
{
  const Eigen::MatrixXd jacobian = dynamics_->computeFrameJacobian(frame_id);
  Eigen::MatrixXd active_jacobian(6, static_cast<int>(active_joint_idx.size()));
  for (size_t i = 0; i < active_joint_idx.size(); ++i) {
    const int idx_v = active_joint_idx[i];
    if (idx_v < 0 || idx_v >= jacobian.cols()) {
      return 0.0;
    }
    active_jacobian.col(static_cast<int>(i)) = jacobian.col(idx_v);
  }
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(active_jacobian);
  const auto singular_values = svd.singularValues();
  return singular_values.size() == 0 ? 0.0 : singular_values[singular_values.size() - 1];
}

bool CartesianPositionControllerPlugin::publishSingularityDiagnostics(
  const std::string& side,
  int side_code,
  int ee_frame_id,
  int shoulder_frame_id,
  int elbow_frame_id,
  int wrist_frame_id,
  const std::vector<int>& active_joint_idx,
  const Eigen::VectorXd& q_candidate)
{
  if (!singularity_detection_enabled_) {
    return false;
  }

  double candidate_bend = std::numeric_limits<double>::quiet_NaN();
  double candidate_sigma = std::numeric_limits<double>::quiet_NaN();
  double current_bend = std::numeric_limits<double>::quiet_NaN();
  double current_sigma = std::numeric_limits<double>::quiet_NaN();
  bool too_straight = false;
  bool jacobian_singular = false;
  bool worsening_straight = false;
  bool worsening_singular = false;

  try {
    dynamics_->updateState(q_, v_);
    current_bend = computeArmBendAngle(shoulder_frame_id, elbow_frame_id, wrist_frame_id);
    current_sigma = computeMinActiveSingularValue(ee_frame_id, active_joint_idx);

    dynamics_->updateState(q_candidate, Eigen::VectorXd::Zero(dynamics_->getNv()));
    candidate_bend = computeArmBendAngle(shoulder_frame_id, elbow_frame_id, wrist_frame_id);
    candidate_sigma = computeMinActiveSingularValue(ee_frame_id, active_joint_idx);
    too_straight =
      arm_straight_min_bend_angle_ > 0.0 && candidate_bend < arm_straight_min_bend_angle_;
    jacobian_singular =
      ik_min_singular_value_ > 0.0 &&
      (!std::isfinite(candidate_sigma) || candidate_sigma < ik_min_singular_value_);
    worsening_straight =
      too_straight && std::isfinite(current_bend) && candidate_bend < current_bend - 1e-4;
    worsening_singular =
      jacobian_singular && std::isfinite(current_sigma) && candidate_sigma < current_sigma - 1e-5;
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
      2000, "%s singularity diagnostics failed: %s", side.c_str(), e.what());
  }
  dynamics_->updateState(q_, v_);

  if (singularity_debug_pub_ && singularity_debug_pub_->get_subscription_count() > 0) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {
      static_cast<double>(side_code),
      candidate_bend,
      arm_straight_min_bend_angle_,
      candidate_sigma,
      ik_min_singular_value_,
      too_straight ? 1.0 : 0.0,
      jacobian_singular ? 1.0 : 0.0,
      current_bend,
      current_sigma,
      (worsening_straight || worsening_singular) ? 1.0 : 0.0
    };
    singularity_debug_pub_->publish(msg);
  }

  const bool block_motion =
    singularity_protection_enabled_ && (worsening_straight || worsening_singular);
  if (too_straight || jacobian_singular || block_motion) {
    std_msgs::msg::String msg;
    std::ostringstream oss;
    oss << side << (block_motion ? " block: " : " warn: ")
        << "candidate_bend=" << candidate_bend
        << " current_bend=" << current_bend
        << " bend_threshold=" << arm_straight_min_bend_angle_
        << " candidate_sigma=" << candidate_sigma
        << " current_sigma=" << current_sigma
        << " sigma_threshold=" << ik_min_singular_value_;
    msg.data = oss.str();
    if (singularity_status_pub_) {
      singularity_status_pub_->publish(msg);
    }
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
      1000, "%s", msg.data.c_str());
  }

  return block_motion;
}

controller_interface::return_type CartesianPositionControllerPlugin::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  double dt = period.seconds();
  if (dt <= 0.0) dt = 0.002;  // fallback

  // Read joint states from state_interfaces and map to full state vector.
  // Layout MUST match kStateStride in the header.
  for (size_t i = 0; i < state_joint_names_.size(); ++i) {
    const double q_current = state_interfaces_[i * kStateStride + 0].get_value();
    const double v_current = state_interfaces_[i * kStateStride + 1].get_value();

    const int idx_v = state_joint_idx_v_[i];
    if (idx_v >= 0 && idx_v < q_.size()) {
      q_[idx_v] = q_current;
      v_[idx_v] = v_current;
    }
  }
  for (const int idx_v : state_only_joint_idx_v_) {
    if (idx_v >= 0 && idx_v < q_desired_.size()) {
      q_desired_[idx_v] = q_[idx_v];
      q_command_[idx_v] = q_[idx_v];
    }
  }

  // Capture initial pose on first update
  if (!initial_pose_captured_) {
    q_desired_ = q_;
    q_command_ = q_;
    q_home_ = q_;  // Save home configuration for joint-level homing
    left_target_seq_consumed_ = left_target_seq_.load(std::memory_order_relaxed);
    right_target_seq_consumed_ = right_target_seq_.load(std::memory_order_relaxed);
    left_arm_angle_seq_consumed_ = left_arm_angle_seq_.load(std::memory_order_relaxed);
    right_arm_angle_seq_consumed_ = right_arm_angle_seq_.load(std::memory_order_relaxed);
    left_target_pending_ = false;
    right_target_pending_ = false;
    left_arm_angle_pending_ = false;
    right_arm_angle_pending_ = false;
    initial_pose_captured_ = true;
    
    // Log initial EE poses
    dynamics_->updateState(q_, v_);
    try {
      pinocchio::SE3 left_pose = dynamics_->computeFK(left_frame_id_);
      pinocchio::SE3 right_pose = dynamics_->computeFK(right_frame_id_);
      RCLCPP_INFO(get_node()->get_logger(), 
                  "Initial left EE pos: [%.4f, %.4f, %.4f]",
                  left_pose.translation()[0], left_pose.translation()[1], left_pose.translation()[2]);
      RCLCPP_INFO(get_node()->get_logger(), 
                  "Initial right EE pos: [%.4f, %.4f, %.4f]",
                  right_pose.translation()[0], right_pose.translation()[1], right_pose.translation()[2]);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_node()->get_logger(), "FK failed at init: %s", e.what());
    }
    
    RCLCPP_INFO(get_node()->get_logger(), "Initial pose captured for Cartesian position control");
  }

  // Handle homing request
  if (homing_requested_.exchange(false)) {
    std::string arm = homing_request_arm_;
    bool do_left = (arm == "left" || arm == "both");
    bool do_right = (arm == "right" || arm == "both");
    if (do_left) {
      homing_left_ = true;
      for (size_t i = 0; i < joint_names_.size(); ++i) {
        if (joint_names_[i].find("left_") == 0) {
          int idx_v = joint_idx_v_[i];
          if (idx_v >= 0 && idx_v < q_desired_.size()) {
            q_desired_[idx_v] = q_home_[idx_v];
          }
        }
      }
    }
    if (do_right) {
      homing_right_ = true;
      for (size_t i = 0; i < joint_names_.size(); ++i) {
        if (joint_names_[i].find("right_") == 0) {
          int idx_v = joint_idx_v_[i];
          if (idx_v >= 0 && idx_v < q_desired_.size()) {
            q_desired_[idx_v] = q_home_[idx_v];
          }
        }
      }
    }
    RCLCPP_INFO(get_node()->get_logger(), "Joint homing started for arm: %s", arm.c_str());
    auto status_msg = std::make_unique<std_msgs::msg::String>();
    status_msg->data = arm;  // echo which arm is homing
    homing_status_pub_->publish(std::move(status_msg));
  }

  // Check homing completion per arm
  if (homing_left_) {
    bool at_home = true;
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      if (joint_names_[i].find("left_") == 0) {
        int idx_v = joint_idx_v_[i];
        if (idx_v >= 0 && std::abs(q_command_[idx_v] - q_home_[idx_v]) > 0.01) {
          at_home = false;
          break;
        }
      }
    }
    if (at_home) {
      homing_left_ = false;
      // Compute FK at home config and publish exact EE pose
      dynamics_->updateState(q_desired_, v_ * 0.0);
      try {
        pinocchio::SE3 fk_pose = dynamics_->computeFK(left_frame_id_);
        auto fk_msg = std::make_unique<geometry_msgs::msg::PoseStamped>();
        fk_msg->header.stamp = get_node()->now();
        fk_msg->header.frame_id = "base_footprint";
        fk_msg->pose.position.x = fk_pose.translation()[0];
        fk_msg->pose.position.y = fk_pose.translation()[1];
        fk_msg->pose.position.z = fk_pose.translation()[2];
        Eigen::Quaterniond fk_quat(fk_pose.rotation());
        fk_msg->pose.orientation.x = fk_quat.x();
        fk_msg->pose.orientation.y = fk_quat.y();
        fk_msg->pose.orientation.z = fk_quat.z();
        fk_msg->pose.orientation.w = fk_quat.w();
        left_homing_fk_pub_->publish(std::move(fk_msg));
        RCLCPP_INFO(get_node()->get_logger(), "Left arm homing complete. FK: [%.4f, %.4f, %.4f]",
                    fk_pose.translation()[0], fk_pose.translation()[1], fk_pose.translation()[2]);
      } catch (const std::exception& e) {
        RCLCPP_WARN(get_node()->get_logger(), "FK failed after left homing: %s", e.what());
      }
      if (!homing_right_) {
        auto status_msg = std::make_unique<std_msgs::msg::String>();
        status_msg->data = "done";
        homing_status_pub_->publish(std::move(status_msg));
      }
    }
  }
  if (homing_right_) {
    bool at_home = true;
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      if (joint_names_[i].find("right_") == 0) {
        int idx_v = joint_idx_v_[i];
        if (idx_v >= 0 && std::abs(q_command_[idx_v] - q_home_[idx_v]) > 0.01) {
          at_home = false;
          break;
        }
      }
    }
    if (at_home) {
      homing_right_ = false;
      // Compute FK at home config and publish exact EE pose
      dynamics_->updateState(q_desired_, v_ * 0.0);
      try {
        pinocchio::SE3 fk_pose = dynamics_->computeFK(right_frame_id_);
        auto fk_msg = std::make_unique<geometry_msgs::msg::PoseStamped>();
        fk_msg->header.stamp = get_node()->now();
        fk_msg->header.frame_id = "base_footprint";
        fk_msg->pose.position.x = fk_pose.translation()[0];
        fk_msg->pose.position.y = fk_pose.translation()[1];
        fk_msg->pose.position.z = fk_pose.translation()[2];
        Eigen::Quaterniond fk_quat(fk_pose.rotation());
        fk_msg->pose.orientation.x = fk_quat.x();
        fk_msg->pose.orientation.y = fk_quat.y();
        fk_msg->pose.orientation.z = fk_quat.z();
        fk_msg->pose.orientation.w = fk_quat.w();
        right_homing_fk_pub_->publish(std::move(fk_msg));
        RCLCPP_INFO(get_node()->get_logger(), "Right arm homing complete. FK: [%.4f, %.4f, %.4f]",
                    fk_pose.translation()[0], fk_pose.translation()[1], fk_pose.translation()[2]);
      } catch (const std::exception& e) {
        RCLCPP_WARN(get_node()->get_logger(), "FK failed after right homing: %s", e.what());
      }
      if (!homing_left_) {
        auto status_msg = std::make_unique<std_msgs::msg::String>();
        status_msg->data = "done";
        homing_status_pub_->publish(std::move(status_msg));
      }
    }
  }

  // Update dynamics state for IK computations
  dynamics_->updateState(q_, v_);

  const uint64_t left_traj_seq =
    left_target_trajectory_seq_.load(std::memory_order_relaxed);
  auto left_traj_msg = rt_left_target_trajectory_.readFromRT();
  if (!homing_left_ && left_target_trajectory_pending_ &&
      left_traj_seq != left_target_trajectory_seq_consumed_ &&
      left_traj_msg && (*left_traj_msg)) {
    pinocchio::SE3 root_T_goal = pinocchio::SE3::Identity();
    double duration_sec = 0.0;
    if (trajectoryGoalToRootSE3(**left_traj_msg, root_T_goal, duration_sec) &&
        startCartesianInterpolation(
          left_cartesian_interpolation_, left_frame_id_, root_T_goal, duration_sec, time)) {
      left_target_received_ = true;
      left_target_pending_ = false;
      left_target_seq_consumed_ = left_target_seq_.load(std::memory_order_relaxed);
      RCLCPP_INFO(get_node()->get_logger(),
                  "Started left Cartesian interpolation: duration %.3fs @ %.1f Hz",
                  duration_sec, cartesian_interpolation_rate_);
    }
    left_target_trajectory_seq_consumed_ = left_traj_seq;
    left_target_trajectory_pending_ = false;
  }

  const uint64_t left_delta_seq =
    left_delta_trajectory_seq_.load(std::memory_order_relaxed);
  auto left_delta_msg = rt_left_delta_trajectory_.readFromRT();
  if (!homing_left_ && left_delta_trajectory_pending_ &&
      left_delta_seq != left_delta_trajectory_seq_consumed_ &&
      left_delta_msg && (*left_delta_msg)) {
    pinocchio::SE3 root_T_goal = pinocchio::SE3::Identity();
    double duration_sec = 0.0;
    if (deltaTrajectoryGoalToRootSE3(
          **left_delta_msg, left_frame_id_, left_ee_frame_, root_T_goal, duration_sec) &&
        startCartesianInterpolation(
          left_cartesian_interpolation_, left_frame_id_, root_T_goal, duration_sec, time)) {
      left_target_received_ = true;
      left_target_pending_ = false;
      left_target_seq_consumed_ = left_target_seq_.load(std::memory_order_relaxed);
      RCLCPP_INFO(get_node()->get_logger(),
                  "Started left Cartesian delta interpolation: duration %.3fs @ %.1f Hz",
                  duration_sec, cartesian_interpolation_rate_);
    }
    left_delta_trajectory_seq_consumed_ = left_delta_seq;
    left_delta_trajectory_pending_ = false;
  }

  const uint64_t right_traj_seq =
    right_target_trajectory_seq_.load(std::memory_order_relaxed);
  auto right_traj_msg = rt_right_target_trajectory_.readFromRT();
  if (!homing_right_ && right_target_trajectory_pending_ &&
      right_traj_seq != right_target_trajectory_seq_consumed_ &&
      right_traj_msg && (*right_traj_msg)) {
    pinocchio::SE3 root_T_goal = pinocchio::SE3::Identity();
    double duration_sec = 0.0;
    if (trajectoryGoalToRootSE3(**right_traj_msg, root_T_goal, duration_sec) &&
        startCartesianInterpolation(
          right_cartesian_interpolation_, right_frame_id_, root_T_goal, duration_sec, time)) {
      right_target_received_ = true;
      right_target_pending_ = false;
      right_target_seq_consumed_ = right_target_seq_.load(std::memory_order_relaxed);
      RCLCPP_INFO(get_node()->get_logger(),
                  "Started right Cartesian interpolation: duration %.3fs @ %.1f Hz",
                  duration_sec, cartesian_interpolation_rate_);
    }
    right_target_trajectory_seq_consumed_ = right_traj_seq;
    right_target_trajectory_pending_ = false;
  }

  const uint64_t right_delta_seq =
    right_delta_trajectory_seq_.load(std::memory_order_relaxed);
  auto right_delta_msg = rt_right_delta_trajectory_.readFromRT();
  if (!homing_right_ && right_delta_trajectory_pending_ &&
      right_delta_seq != right_delta_trajectory_seq_consumed_ &&
      right_delta_msg && (*right_delta_msg)) {
    pinocchio::SE3 root_T_goal = pinocchio::SE3::Identity();
    double duration_sec = 0.0;
    if (deltaTrajectoryGoalToRootSE3(
          **right_delta_msg, right_frame_id_, right_ee_frame_, root_T_goal, duration_sec) &&
        startCartesianInterpolation(
          right_cartesian_interpolation_, right_frame_id_, root_T_goal, duration_sec, time)) {
      right_target_received_ = true;
      right_target_pending_ = false;
      right_target_seq_consumed_ = right_target_seq_.load(std::memory_order_relaxed);
      RCLCPP_INFO(get_node()->get_logger(),
                  "Started right Cartesian delta interpolation: duration %.3fs @ %.1f Hz",
                  duration_sec, cartesian_interpolation_rate_);
    }
    right_delta_trajectory_seq_consumed_ = right_delta_seq;
    right_delta_trajectory_pending_ = false;
  }

  // Process left arm target
  const uint64_t left_seq = left_target_seq_.load(std::memory_order_relaxed);
  const uint64_t left_arm_seq = left_arm_angle_seq_.load(std::memory_order_relaxed);
  auto left_msg = rt_left_target_.readFromRT();
  auto left_interpolated_msg =
    sampleCartesianInterpolation(left_cartesian_interpolation_, time);
  geometry_msgs::msg::PoseStamped::SharedPtr left_selected_msg;
  if (left_interpolated_msg) {
    left_selected_msg = left_interpolated_msg;
  } else if (left_msg && (*left_msg)) {
    left_selected_msg = *left_msg;
  }
  auto left_hand_msg = rt_left_hand_point_.readFromRT();
  auto left_tracker_msg = rt_left_tracker_point_.readFromRT();
  const bool new_left_direct_target =
    left_selected_msg && !left_interpolated_msg && left_target_received_ &&
    left_target_pending_ && left_seq != left_target_seq_consumed_;
  const bool new_left_interpolated_target = static_cast<bool>(left_interpolated_msg);
  const bool new_left_target = new_left_direct_target || new_left_interpolated_target;
  const bool new_left_arm_angle =
    enable_arm_angle_control_ && left_arm_angle_pending_ &&
    left_arm_seq != left_arm_angle_seq_consumed_;
  if (!homing_left_ &&
      left_selected_msg && left_target_received_ &&
      (new_left_target || new_left_arm_angle)) {
    pinocchio::SE3 target_pose = pinocchio::SE3::Identity();
    const bool target_pose_valid = poseMsgToRootSE3(*left_selected_msg, target_pose);
    if (!target_pose_valid) {
      if (new_left_direct_target) {
        left_target_seq_consumed_ = left_seq;
        left_target_pending_ = false;
      }
      if (new_left_arm_angle) {
        left_arm_angle_seq_consumed_ = left_arm_seq;
        left_arm_angle_pending_ = false;
      }
    }
    const Eigen::Vector3d trans = target_pose.translation();

    Eigen::VectorXd q_ik_result;
    bool ik_success = false;
    ArmAngleReference arm_ref;
    eiriarm_dynamics::ArmAngleNullspaceDebug arm_debug;
    const bool have_left_arm_points =
      left_hand_point_received_ && left_tracker_point_received_ &&
      left_hand_msg && (*left_hand_msg) && left_tracker_msg && (*left_tracker_msg);
    if (target_pose_valid && enable_arm_angle_control_ && have_left_arm_points) {
      arm_ref = computeArmAngleReference(
        target_pose, left_frame_id_, left_wrist_frame_id_,
        left_shoulder_frame_id_, left_elbow_frame_id_,
        *left_hand_msg, *left_tracker_msg,
        left_last_rd_, left_has_last_rd_,
        left_human_baseline_rd_, left_robot_baseline_rd_,
        left_has_arm_angle_baseline_, left_filtered_e_phi_);
    }

    if (target_pose_valid && enable_arm_angle_control_ && arm_ref.valid) {
      ik_success = dynamics_->solveIKWithArmAngleNullspace(
        left_frame_id_, target_pose,
        left_shoulder_frame_id_, left_elbow_frame_id_,
        arm_ref.wrist_target, arm_ref.robot_reference_rd, arm_ref.desired_phi,
        left_joint_idx_v_, q_desired_, q_ik_result,
        ik_max_iter_, ik_eps_, damping_ee_, ik_dt_,
        k_phi_, damping_phi_, max_qdot_phi_, max_qdot_total_, &arm_debug);
      publishArmAngleDebug(left_arm_angle_debug_pub_, arm_ref, arm_debug);
    } else if (target_pose_valid && new_left_target) {
      ik_success = dynamics_->solveIKActiveJoints(
        left_frame_id_, target_pose, left_joint_idx_v_, q_desired_,
        q_ik_result, ik_max_iter_, ik_eps_, ik_damping_, ik_dt_);
    } else {
      left_arm_angle_seq_consumed_ = left_arm_seq;
      left_arm_angle_pending_ = false;
    }

    if (target_pose_valid && ik_success) {
      const bool singularity_blocked = publishSingularityDiagnostics(
        "left", 0, left_frame_id_, left_shoulder_frame_id_,
        left_elbow_frame_id_, left_wrist_frame_id_, left_joint_idx_v_, q_ik_result);
      if (!singularity_blocked) {
        for (size_t i = 0; i < joint_names_.size(); ++i) {
          if (joint_names_[i].find("left_") == 0) {
            int idx_v = joint_idx_v_[i];
            if (idx_v >= 0 && idx_v < q_ik_result.size()) {
              q_desired_[idx_v] = q_ik_result[idx_v];
            }
          }
        }
      }
      if (new_left_direct_target) {
        left_target_seq_consumed_ = left_seq;
        left_target_pending_ = false;
      }
      if (new_left_arm_angle) {
        left_arm_angle_seq_consumed_ = left_arm_seq;
        left_arm_angle_pending_ = false;
      }
    } else if (target_pose_valid) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                           "Left arm IK did not converge. Target: [%.3f, %.3f, %.3f]",
                           trans[0], trans[1], trans[2]);
    }
  }

  const uint64_t right_seq = right_target_seq_.load(std::memory_order_relaxed);
  const uint64_t right_arm_seq = right_arm_angle_seq_.load(std::memory_order_relaxed);
  auto right_msg = rt_right_target_.readFromRT();
  auto right_interpolated_msg =
    sampleCartesianInterpolation(right_cartesian_interpolation_, time);
  geometry_msgs::msg::PoseStamped::SharedPtr right_selected_msg;
  if (right_interpolated_msg) {
    right_selected_msg = right_interpolated_msg;
  } else if (right_msg && (*right_msg)) {
    right_selected_msg = *right_msg;
  }
  auto right_hand_msg = rt_right_hand_point_.readFromRT();
  auto right_tracker_msg = rt_right_tracker_point_.readFromRT();
  const bool new_right_direct_target =
    right_selected_msg && !right_interpolated_msg && right_target_received_ &&
    right_target_pending_ && right_seq != right_target_seq_consumed_;
  const bool new_right_interpolated_target = static_cast<bool>(right_interpolated_msg);
  const bool new_right_target = new_right_direct_target || new_right_interpolated_target;
  const bool new_right_arm_angle =
    enable_arm_angle_control_ && right_arm_angle_pending_ &&
    right_arm_seq != right_arm_angle_seq_consumed_;
  if (!homing_right_ &&
      right_selected_msg && right_target_received_ &&
      (new_right_target || new_right_arm_angle)) {
    pinocchio::SE3 target_pose = pinocchio::SE3::Identity();
    const bool target_pose_valid = poseMsgToRootSE3(*right_selected_msg, target_pose);
    if (!target_pose_valid) {
      if (new_right_direct_target) {
        right_target_seq_consumed_ = right_seq;
        right_target_pending_ = false;
      }
      if (new_right_arm_angle) {
        right_arm_angle_seq_consumed_ = right_arm_seq;
        right_arm_angle_pending_ = false;
      }
    }
    const Eigen::Vector3d trans = target_pose.translation();

    Eigen::VectorXd q_ik_result;
    bool ik_success = false;
    ArmAngleReference arm_ref;
    eiriarm_dynamics::ArmAngleNullspaceDebug arm_debug;
    const bool have_right_arm_points =
      right_hand_point_received_ && right_tracker_point_received_ &&
      right_hand_msg && (*right_hand_msg) && right_tracker_msg && (*right_tracker_msg);
    if (target_pose_valid && enable_arm_angle_control_ && have_right_arm_points) {
      arm_ref = computeArmAngleReference(
        target_pose, right_frame_id_, right_wrist_frame_id_,
        right_shoulder_frame_id_, right_elbow_frame_id_,
        *right_hand_msg, *right_tracker_msg,
        right_last_rd_, right_has_last_rd_,
        right_human_baseline_rd_, right_robot_baseline_rd_,
        right_has_arm_angle_baseline_, right_filtered_e_phi_);
    }

    if (target_pose_valid && enable_arm_angle_control_ && arm_ref.valid) {
      ik_success = dynamics_->solveIKWithArmAngleNullspace(
        right_frame_id_, target_pose,
        right_shoulder_frame_id_, right_elbow_frame_id_,
        arm_ref.wrist_target, arm_ref.robot_reference_rd, arm_ref.desired_phi,
        right_joint_idx_v_, q_desired_, q_ik_result,
        ik_max_iter_, ik_eps_, damping_ee_, ik_dt_,
        k_phi_, damping_phi_, max_qdot_phi_, max_qdot_total_, &arm_debug);
      publishArmAngleDebug(right_arm_angle_debug_pub_, arm_ref, arm_debug);
    } else if (target_pose_valid && new_right_target) {
      ik_success = dynamics_->solveIKActiveJoints(
        right_frame_id_, target_pose, right_joint_idx_v_, q_desired_,
        q_ik_result, ik_max_iter_, ik_eps_, ik_damping_, ik_dt_);
    } else {
      right_arm_angle_seq_consumed_ = right_arm_seq;
      right_arm_angle_pending_ = false;
    }

    if (target_pose_valid && ik_success) {
      const bool singularity_blocked = publishSingularityDiagnostics(
        "right", 1, right_frame_id_, right_shoulder_frame_id_,
        right_elbow_frame_id_, right_wrist_frame_id_, right_joint_idx_v_, q_ik_result);
      if (!singularity_blocked) {
        for (size_t i = 0; i < joint_names_.size(); ++i) {
          if (joint_names_[i].find("right_") == 0) {
            int idx_v = joint_idx_v_[i];
            if (idx_v >= 0 && idx_v < q_ik_result.size()) {
              q_desired_[idx_v] = q_ik_result[idx_v];
            }
          }
        }
      }
      if (new_right_direct_target) {
        right_target_seq_consumed_ = right_seq;
        right_target_pending_ = false;
      }
      if (new_right_arm_angle) {
        right_arm_angle_seq_consumed_ = right_arm_seq;
        right_arm_angle_pending_ = false;
      }
    } else if (target_pose_valid) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                           "Right arm IK did not converge. Target: [%.3f, %.3f, %.3f]",
                           trans[0], trans[1], trans[2]);
    }
  }

  // Smooth interpolation: move q_command_ towards q_desired_ at limited
  // speed, then forward (pos, v_ff, kp, kd) to the MIT-mode interfaces.
  // v_ff is the per-tick step / dt -- it equals the saturated speed cap
  // while the joint is far from target and decays linearly to zero as
  // q_command_ approaches q_desired_, so the motor's kd term does not
  // brake against the legitimate motion.
  const double max_step = position_interpolation_speed_ * dt;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const int idx_v = joint_idx_v_[i];

    double pos_cmd = 0.0;
    double vel_ff  = 0.0;
    if (idx_v >= 0 && idx_v < q_command_.size()) {
      const double error = q_desired_[idx_v] - q_command_[idx_v];
      const double step  = std::max(-max_step, std::min(error, max_step));
      q_command_[idx_v] += step;
      pos_cmd = q_command_[idx_v];
      vel_ff  = step / dt;
    } else {
      // Joint not in pinocchio model: hold at measurement, no PD.
      pos_cmd = state_interfaces_[command_state_indices_[i] * kStateStride + 0].get_value();
      vel_ff  = 0.0;
    }

    command_interfaces_[i * kCmdStride + 0].set_value(pos_cmd);          // position
    command_interfaces_[i * kCmdStride + 1].set_value(vel_ff);           // velocity (FF)
    command_interfaces_[i * kCmdStride + 2].set_value(kp_gains_[i]);     // stiffness (kp)
    command_interfaces_[i * kCmdStride + 3].set_value(kd_gains_[i]);     // damping   (kd)
  }

  // ---- Live EE pose publishers (one PoseStamped per arm, every tick).
  // solveIK above leaves dynamics_->q_current_ at the last IK iterate;
  // we need FK at the actual measurement here, so restore the state to
  // (q_, v_) before calling computeFK. Subscription-count gate keeps the
  // RT cost at a single int compare while no one is listening.
  const bool want_left_state =
    left_cartesian_state_pub_ && left_cartesian_state_pub_->get_subscription_count() > 0;
  const bool want_right_state =
    right_cartesian_state_pub_ && right_cartesian_state_pub_->get_subscription_count() > 0;
  if (want_left_state || want_right_state) {
    dynamics_->updateState(q_, v_);
    const auto stamp = get_node()->now();
    auto fill_pose = [&stamp](geometry_msgs::msg::PoseStamped & m,
                              const pinocchio::SE3 & X)
    {
      m.header.stamp = stamp;
      m.header.frame_id = "base_footprint";  // URDF root frame for dual-arm and waist models.
      m.pose.position.x = X.translation()[0];
      m.pose.position.y = X.translation()[1];
      m.pose.position.z = X.translation()[2];
      const Eigen::Quaterniond qX(X.rotation());
      m.pose.orientation.w = qX.w();
      m.pose.orientation.x = qX.x();
      m.pose.orientation.y = qX.y();
      m.pose.orientation.z = qX.z();
    };
    try {
      if (want_left_state) {
        geometry_msgs::msg::PoseStamped m;
        fill_pose(m, dynamics_->computeFK(left_frame_id_));
        left_cartesian_state_pub_->publish(m);
      }
      if (want_right_state) {
        geometry_msgs::msg::PoseStamped m;
        fill_pose(m, dynamics_->computeFK(right_frame_id_));
        right_cartesian_state_pub_->publish(m);
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
        2000, "FK for cartesian_state publish failed: %s", e.what());
    }
  }

  // Publish feedback
  if (feedback_pub_ && feedback_pub_->get_subscription_count() > 0) {
    auto feedback_msg = std::make_shared<sensor_msgs::msg::JointState>();
    feedback_msg->header.stamp = get_node()->now();
    feedback_msg->name = joint_names_;
    feedback_msg->position.resize(joint_names_.size());
    feedback_msg->velocity.resize(joint_names_.size());
    feedback_msg->effort.resize(joint_names_.size(), 0.0);
    
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      int idx_v = joint_idx_v_[i];
      if (idx_v >= 0) {
        feedback_msg->position[i] = q_[idx_v];
        feedback_msg->velocity[i] = v_[idx_v];
      }
    }
    
    feedback_pub_->publish(*feedback_msg);
  }

  return controller_interface::return_type::OK;
}

}  // namespace eiriarm_controllers

// Export the plugin
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  eiriarm_controllers::CartesianPositionControllerPlugin,
  controller_interface::ControllerInterface)
