#ifndef EIRIARM_CONTROLLERS__WAIST_POSITION_CONTROLLER_HPP_
#define EIRIARM_CONTROLLERS__WAIST_POSITION_CONTROLLER_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace eiriarm_controllers
{

class WaistPositionController : public controller_interface::ControllerInterface
{
public:
  WaistPositionController();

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
  static constexpr size_t kJointCount = 4;
  static constexpr size_t kCmdStride = 4;
  static constexpr size_t kStateStride = 2;
  static constexpr size_t kJoint1 = 0;
  static constexpr size_t kJoint2 = 1;
  static constexpr size_t kPitch = 2;
  static constexpr size_t kYaw = 3;

  struct TrackerCommand
  {
    bool active = false;
    bool valid_pose = false;
    double yaw = 0.0;
    double pitch = 0.0;
  };

  struct JointCommand
  {
    uint64_t sequence = 0;
    trajectory_msgs::msg::JointTrajectory trajectory;
  };

  struct PlanarCommand
  {
    uint64_t sequence = 0;
    geometry_msgs::msg::PointStamped point;
  };

  void solve_planar_target(double x, double z);
  std::array<double, 2> compute_planar_position(double q1, double q2) const;
  void process_tracker_command();
  void process_joystick_command(double dt);
  void process_joint_command();
  void apply_limits_and_rate(double dt);
  void publish_planar_state();
  double torso_pitch_from_joints(double q1, double q2, double q_pitch) const;
  void hold_torso_pitch_for_planar_target();
  static double wrap_angle(double angle);
  static double clamp(double value, double lo, double hi);
  static double shortest_angle_delta(double from, double to);
  static void pose_to_yaw_pitch(
    const geometry_msgs::msg::PoseStamped & msg, double & yaw, double & pitch);

  std::vector<std::string> joint_names_;
  std::vector<double> kp_gains_;
  std::vector<double> kd_gains_;
  std::vector<double> min_positions_;
  std::vector<double> max_positions_;
  std::vector<double> max_velocities_;
  std::vector<double> startup_positions_;
  std::vector<double> command_pos_;
  std::vector<double> target_pos_;
  std::vector<double> last_pos_;

  std::array<double, 2> joint1_origin_xz_{0.0084709, 0.057};
  std::array<double, 2> link1_vector_xz_{-0.41, 0.06};
  std::array<double, 2> link2_vector_xz_{0.4085, 0.19};

  double planar_filter_alpha_ = 0.35;
  double tracker_filter_alpha_ = 0.35;
  double yaw_scale_ = 1.0;
  double pitch_scale_ = 1.0;
  double joystick_pitch_rate_ = 0.7;
  double joystick_yaw_rate_ = 0.7;
  double joystick_deadzone_ = 0.08;
  bool compensate_pitch_on_planar_ = true;
  bool use_startup_positions_on_activate_ = true;

  bool planar_target_received_ = false;
  bool tracker_grip_last_ = false;
  bool tracker_baseline_valid_ = false;
  double tracker_ref_yaw_ = 0.0;
  double tracker_ref_pitch_ = 0.0;
  double waist_ref_yaw_ = 0.0;
  double waist_ref_pitch_ = 0.0;
  bool torso_pitch_target_initialized_ = false;
  double torso_pitch_target_ = 0.0;

  std::string planar_target_topic_;
  std::string planar_state_topic_;
  std::string tracker_pose_topic_;
  std::string grip_topic_;
  std::string joint_command_topic_;
  std::string pitch_axis_topic_;
  std::string yaw_axis_topic_;
  uint64_t planar_target_sequence_nonrt_ = 0;
  uint64_t planar_target_sequence_rt_ = 0;
  uint64_t joint_command_sequence_nonrt_ = 0;
  uint64_t joint_command_sequence_rt_ = 0;

  realtime_tools::RealtimeBuffer<std::shared_ptr<PlanarCommand>> planar_target_buffer_;
  realtime_tools::RealtimeBuffer<
    std::shared_ptr<geometry_msgs::msg::PoseStamped>> tracker_pose_buffer_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<std_msgs::msg::Bool>> grip_buffer_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<std_msgs::msg::Float64>> pitch_axis_buffer_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<std_msgs::msg::Float64>> yaw_axis_buffer_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<JointCommand>> joint_command_buffer_;

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr planar_target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tracker_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr grip_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_axis_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr yaw_axis_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_command_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr planar_state_pub_;
};

}  // namespace eiriarm_controllers

#endif  // EIRIARM_CONTROLLERS__WAIST_POSITION_CONTROLLER_HPP_
