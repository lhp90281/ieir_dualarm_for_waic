#ifndef EIRIARM_CONTROLLERS__CARTESIAN_POSITION_CONTROLLER_PLUGIN_HPP_
#define EIRIARM_CONTROLLERS__CARTESIAN_POSITION_CONTROLLER_PLUGIN_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>
#include <map>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"
#include "eiriarm_controllers/eiriarm_dynamics.hpp"

namespace eiriarm_controllers
{

/**
 * @brief Cartesian Position Controller for DM motors in MIT mode.
 *
 * Receives target end-effector poses, solves Pinocchio damped-LS IK to
 * obtain joint angles, smooths them under a max joint-speed limit, and
 * forwards the (pos, vel_ff, kp, kd) tuple to the per-joint MIT-mode
 * command interfaces. The DM motor itself runs the PD inner loop:
 *     tau_motor = kp*(q_des - q) + kd*(qdot_des - qdot)
 *               + tau_gravity (from gravity_compensation_controller)
 * so this controller never writes torque directly -- exactly matching
 * the joint_position_controller interface contract, just with the
 * setpoint coming from Cartesian-space IK instead of a JointTrajectory.
 *
 * Designed to coexist with gravity_compensation_controller (which owns
 * the effort interface). Mutually exclusive with joint_position_controller
 * (also writes the position / stiffness / damping interfaces).
 *
 * Command topics:
 *   ~/left_target_pose   (geometry_msgs/PoseStamped)
 *   ~/right_target_pose  (geometry_msgs/PoseStamped)
 *   ~/left_target_trajectory   (trajectory_msgs/MultiDOFJointTrajectory)
 *   ~/right_target_trajectory  (trajectory_msgs/MultiDOFJointTrajectory)
 *   ~/left_delta_trajectory    (trajectory_msgs/MultiDOFJointTrajectory)
 *   ~/right_delta_trajectory   (trajectory_msgs/MultiDOFJointTrajectory)
 *   ~/joint_homing       (std_msgs/String) -- "left" / "right" / "both"
 *
 * Feedback topics:
 *   ~/joint_position_feedback   (sensor_msgs/JointState)
 *   ~/left_cartesian_state      (geometry_msgs/PoseStamped) -- live EE FK
 *   ~/right_cartesian_state     (geometry_msgs/PoseStamped) -- live EE FK
 *   ~/homing_status             (std_msgs/String)
 *   ~/{left,right}_homing_fk    (geometry_msgs/PoseStamped) -- one-shot
 */
class CartesianPositionControllerPlugin : public controller_interface::ControllerInterface
{
public:
  CartesianPositionControllerPlugin();

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void leftTargetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void rightTargetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void leftTargetTrajectoryCallback(
    const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg);
  void rightTargetTrajectoryCallback(
    const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg);
  void leftDeltaTrajectoryCallback(
    const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg);
  void rightDeltaTrajectoryCallback(
    const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg);
  void leftHandPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void rightHandPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void leftTrackerPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void rightTrackerPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void leftArmAngleResetCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void rightArmAngleResetCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void homingCallback(const std_msgs::msg::String::SharedPtr msg);

  std::string normalizeFrameId(const std::string& frame_id) const;
  bool isRootFrameId(const std::string& frame_id) const;
  bool framePoseInRoot(const std::string& frame_id, pinocchio::SE3& root_T_frame);
  bool poseMsgToRootSE3(
    const geometry_msgs::msg::PoseStamped& msg,
    pinocchio::SE3& root_T_target);
  bool pointMsgToRootVector(
    const geometry_msgs::msg::PointStamped& msg,
    Eigen::Vector3d& root_point);
  bool trajectoryGoalToRootSE3(
    const trajectory_msgs::msg::MultiDOFJointTrajectory& msg,
    pinocchio::SE3& root_T_goal,
    double& duration_sec);
  bool deltaTrajectoryGoalToRootSE3(
    const trajectory_msgs::msg::MultiDOFJointTrajectory& msg,
    int ee_frame_id,
    const std::string& ee_frame_name,
    pinocchio::SE3& root_T_goal,
    double& duration_sec);

  struct CartesianInterpolation
  {
    bool active = false;
    double start_time_sec = 0.0;
    double duration_sec = 0.0;
    double next_sample_time_sec = 0.0;
    pinocchio::SE3 root_T_start = pinocchio::SE3::Identity();
    pinocchio::SE3 root_T_goal = pinocchio::SE3::Identity();
  };

  bool startCartesianInterpolation(
    CartesianInterpolation& interpolation,
    int ee_frame_id,
    const pinocchio::SE3& root_T_goal,
    double duration_sec,
    const rclcpp::Time& now);
  geometry_msgs::msg::PoseStamped::SharedPtr sampleCartesianInterpolation(
    CartesianInterpolation& interpolation,
    const rclcpp::Time& now);

  struct ArmAngleReference
  {
    bool valid = false;
    bool rd_frozen = false;
    bool baseline_reset = false;
    double raw_e_phi = 0.0;
    double filtered_e_phi = 0.0;
    double human_delta_phi = 0.0;
    double desired_phi = 0.0;
    double rd_raw_norm = 0.0;
    double r_now_raw_norm = 0.0;
    Eigen::Vector3d wrist_target = Eigen::Vector3d::Zero();
    Eigen::Vector3d rd = Eigen::Vector3d::Zero();
    Eigen::Vector3d robot_reference_rd = Eigen::Vector3d::Zero();
    Eigen::Vector3d d_ht_robot = Eigen::Vector3d::Zero();
  };

  ArmAngleReference computeArmAngleReference(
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
    double& filtered_e_phi);

  void publishArmAngleDebug(
    const rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr& pub,
    const ArmAngleReference& ref,
    const eiriarm_dynamics::ArmAngleNullspaceDebug& ik_debug);

  bool publishSingularityDiagnostics(
    const std::string& side,
    int side_code,
    int ee_frame_id,
    int shoulder_frame_id,
    int elbow_frame_id,
    int wrist_frame_id,
    const std::vector<int>& active_joint_idx,
    const Eigen::VectorXd& q_candidate);
  double computeArmBendAngle(
    int shoulder_frame_id,
    int elbow_frame_id,
    int wrist_frame_id);
  double computeMinActiveSingularValue(
    int frame_id,
    const std::vector<int>& active_joint_idx);

  // Algorithm library
  std::unique_ptr<eiriarm_dynamics::EiriarmDynamics> dynamics_;

  // Parameters
  std::vector<std::string> joint_names_;
  std::vector<double> kp_gains_;        // motor stiffness, one per joint, joints[] order
  std::vector<double> kd_gains_;        // motor damping,   one per joint, joints[] order
  std::string left_ee_frame_;
  std::string right_ee_frame_;
  int ik_max_iter_ = 100;
  double ik_eps_ = 1e-4;
  double ik_damping_ = 1e-3;
  double ik_dt_ = 1.0;
  double position_interpolation_speed_ = 1.0;  // rad/s max joint speed for smooth motion
  double cartesian_interpolation_rate_ = 50.0;
  bool singularity_detection_enabled_ = true;
  bool singularity_protection_enabled_ = true;
  double arm_straight_min_bend_angle_ = 0.20;
  double ik_min_singular_value_ = 1.0e-3;
  bool enable_arm_angle_control_ = false;
  double k_phi_ = 1.0;
  double phi_filter_alpha_ = 0.1;
  double tracker_scale_ = 1.0;
  double damping_ee_ = 1e-3;
  double damping_phi_ = 1e-2;
  double max_qdot_phi_ = 0.5;
  double max_qdot_total_ = 0.0;
  double arm_angle_min_axis_norm_ = 1e-4;
  std::string left_shoulder_frame_ = "left_link_1";
  std::string right_shoulder_frame_ = "right_link_1";
  std::string left_elbow_frame_ = "left_link_4";
  std::string right_elbow_frame_ = "right_link_4";
  std::string left_wrist_frame_ = "left_link_6";
  std::string right_wrist_frame_ = "right_link_6";

  // Frame IDs
  int left_frame_id_ = -1;
  int right_frame_id_ = -1;
  int left_shoulder_frame_id_ = -1;
  int right_shoulder_frame_id_ = -1;
  int left_elbow_frame_id_ = -1;
  int right_elbow_frame_id_ = -1;
  int left_wrist_frame_id_ = -1;
  int right_wrist_frame_id_ = -1;
  std::map<std::string, int> frame_id_cache_;

  // Command interface stride: (position, velocity, stiffness, damping) per joint.
  // State interface stride: (position, velocity) per joint.
  // Layout MUST stay in sync with command_interface_configuration() /
  // state_interface_configuration() below.
  static constexpr size_t kCmdStride = 4;
  static constexpr size_t kStateStride = 2;

  // State storage
  Eigen::VectorXd q_;           // current joint positions (full model)
  Eigen::VectorXd v_;           // current joint velocities (full model)
  Eigen::VectorXd q_desired_;   // desired joint positions from IK
  Eigen::VectorXd q_command_;   // smoothed command being sent
  Eigen::VectorXd q_home_;      // home joint configuration (captured at startup)

  // Cached mapping: joint_names_[i] -> velocity index in full Pinocchio model
  // state_joint_names_ contains state-only joints first (for example waist joints
  // in the waist+dual_arm model), followed by commanded joints.
  std::vector<std::string> state_joint_names_;
  std::vector<int> joint_idx_v_;
  std::vector<int> state_joint_idx_v_;
  std::vector<int> state_only_joint_idx_v_;
  std::vector<size_t> command_state_indices_;
  std::vector<int> left_joint_idx_v_;
  std::vector<int> right_joint_idx_v_;

  // Realtime buffers for target poses
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::PoseStamped::SharedPtr> rt_left_target_;
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::PoseStamped::SharedPtr> rt_right_target_;
  realtime_tools::RealtimeBuffer<
    trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr> rt_left_target_trajectory_;
  realtime_tools::RealtimeBuffer<
    trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr> rt_right_target_trajectory_;
  realtime_tools::RealtimeBuffer<
    trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr> rt_left_delta_trajectory_;
  realtime_tools::RealtimeBuffer<
    trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr> rt_right_delta_trajectory_;
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::PointStamped::SharedPtr> rt_left_hand_point_;
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::PointStamped::SharedPtr> rt_right_hand_point_;
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::PointStamped::SharedPtr> rt_left_tracker_point_;
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::PointStamped::SharedPtr> rt_right_tracker_point_;
  std::atomic<uint64_t> left_target_seq_{0};
  std::atomic<uint64_t> right_target_seq_{0};
  std::atomic<uint64_t> left_target_trajectory_seq_{0};
  std::atomic<uint64_t> right_target_trajectory_seq_{0};
  std::atomic<uint64_t> left_delta_trajectory_seq_{0};
  std::atomic<uint64_t> right_delta_trajectory_seq_{0};
  std::atomic<uint64_t> left_arm_angle_seq_{0};
  std::atomic<uint64_t> right_arm_angle_seq_{0};
  uint64_t left_target_seq_consumed_{0};
  uint64_t right_target_seq_consumed_{0};
  uint64_t left_target_trajectory_seq_consumed_{0};
  uint64_t right_target_trajectory_seq_consumed_{0};
  uint64_t left_delta_trajectory_seq_consumed_{0};
  uint64_t right_delta_trajectory_seq_consumed_{0};
  uint64_t left_arm_angle_seq_consumed_{0};
  uint64_t right_arm_angle_seq_consumed_{0};
  bool left_target_pending_ = false;
  bool right_target_pending_ = false;
  bool left_target_trajectory_pending_ = false;
  bool right_target_trajectory_pending_ = false;
  bool left_delta_trajectory_pending_ = false;
  bool right_delta_trajectory_pending_ = false;
  bool left_hand_point_received_ = false;
  bool right_hand_point_received_ = false;
  bool left_tracker_point_received_ = false;
  bool right_tracker_point_received_ = false;
  bool left_arm_angle_pending_ = false;
  bool right_arm_angle_pending_ = false;
  Eigen::Vector3d left_last_rd_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d right_last_rd_ = Eigen::Vector3d::Zero();
  bool left_has_last_rd_ = false;
  bool right_has_last_rd_ = false;
  Eigen::Vector3d left_human_baseline_rd_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d right_human_baseline_rd_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d left_robot_baseline_rd_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d right_robot_baseline_rd_ = Eigen::Vector3d::Zero();
  bool left_has_arm_angle_baseline_ = false;
  bool right_has_arm_angle_baseline_ = false;
  double left_filtered_e_phi_ = 0.0;
  double right_filtered_e_phi_ = 0.0;
  CartesianInterpolation left_cartesian_interpolation_;
  CartesianInterpolation right_cartesian_interpolation_;

  // Subscribers
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr left_target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr right_target_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr
    left_target_trajectory_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr
    right_target_trajectory_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr
    left_delta_trajectory_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr
    right_delta_trajectory_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr left_hand_point_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr right_hand_point_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr left_tracker_point_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr right_tracker_point_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr left_arm_angle_reset_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr right_arm_angle_reset_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr homing_sub_;

  // Publishers
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr feedback_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr homing_status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_homing_fk_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_homing_fk_pub_;
  // Continuous live EE pose publishers (FK at q_meas, every tick if a
  // subscriber is present so it costs nothing while no one is listening).
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_cartesian_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_cartesian_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_arm_angle_debug_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_arm_angle_debug_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr singularity_debug_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr singularity_status_pub_;

  // Flags
  bool left_target_received_ = false;
  bool right_target_received_ = false;
  bool initial_pose_captured_ = false;
  std::string homing_request_arm_;     // set by callback: "left"/"right"/"both"
  std::atomic<bool> homing_requested_{false};
  bool homing_left_ = false;            // left arm currently homing
  bool homing_right_ = false;           // right arm currently homing

};

}  // namespace eiriarm_controllers

#endif  // EIRIARM_CONTROLLERS__CARTESIAN_POSITION_CONTROLLER_PLUGIN_HPP_
