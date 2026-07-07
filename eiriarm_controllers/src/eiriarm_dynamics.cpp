#include "eiriarm_controllers/eiriarm_dynamics.hpp"
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace eiriarm_dynamics
{

namespace
{

constexpr double kArmAngleEps = 1e-8;

double clampNorm(Eigen::VectorXd& v, double max_norm)
{
  const double norm = v.norm();
  if (max_norm > 0.0 && norm > max_norm && norm > 1e-12) {
    v *= max_norm / norm;
    return max_norm;
  }
  return norm;
}

double wrapAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

bool normalized(const Eigen::Vector3d& v, Eigen::Vector3d& out, double eps = kArmAngleEps)
{
  const double n = v.norm();
  if (n < eps || !std::isfinite(n)) {
    out.setZero();
    return false;
  }
  out = v / n;
  return true;
}

Eigen::Vector3d projectPerp(const Eigen::Vector3d& v, const Eigen::Vector3d& axis)
{
  return v - v.dot(axis) * axis;
}

double signedAngle(const Eigen::Vector3d& from,
                   const Eigen::Vector3d& to,
                   const Eigen::Vector3d& axis)
{
  return std::atan2(axis.dot(from.cross(to)), from.dot(to));
}

bool computeArmAngleForQ(
  const pinocchio::Model& model,
  pinocchio::Data& data,
  const Eigen::VectorXd& q,
  pinocchio::FrameIndex shoulder_fid,
  pinocchio::FrameIndex elbow_fid,
  const Eigen::Vector3d& wrist_target,
  const Eigen::Vector3d& reference_elbow_direction,
  double& phi,
  double* r_now_raw_norm)
{
  Eigen::Vector3d reference;
  if (!normalized(reference_elbow_direction, reference)) {
    phi = 0.0;
    if (r_now_raw_norm) {
      *r_now_raw_norm = 0.0;
    }
    return false;
  }

  pinocchio::forwardKinematics(model, data, q);
  pinocchio::updateFramePlacement(model, data, shoulder_fid);
  pinocchio::updateFramePlacement(model, data, elbow_fid);

  const Eigen::Vector3d shoulder = data.oMf[shoulder_fid].translation();
  const Eigen::Vector3d elbow = data.oMf[elbow_fid].translation();

  Eigen::Vector3d axis;
  if (!normalized(wrist_target - shoulder, axis)) {
    phi = 0.0;
    if (r_now_raw_norm) {
      *r_now_raw_norm = 0.0;
    }
    return false;
  }

  const Eigen::Vector3d r_now_raw = projectPerp(elbow - shoulder, axis);
  if (r_now_raw_norm) {
    *r_now_raw_norm = r_now_raw.norm();
  }

  Eigen::Vector3d r_now;
  if (!normalized(r_now_raw, r_now)) {
    phi = 0.0;
    return false;
  }

  Eigen::Vector3d reference_projected;
  if (!normalized(projectPerp(reference, axis), reference_projected)) {
    phi = 0.0;
    return false;
  }

  phi = signedAngle(reference_projected, r_now, axis);
  return std::isfinite(phi);
}

}  // namespace

bool EiriarmDynamics::initFromURDF(const std::string& urdf_string)
{
  if (urdf_string.empty()) {
    return false;
  }

  try {
    // Build model from URDF XML string
    pinocchio::urdf::buildModelFromXML(urdf_string, model_);
    
    // Create data structure
    data_ = std::make_unique<pinocchio::Data>(model_);
    
    // Set gravity vector (standard: [0, 0, -9.81] in world frame)
    model_.gravity.linear(Eigen::Vector3d(0.0, 0.0, -9.81));
    
    // Initialize state vectors
    q_current_ = pinocchio::neutral(model_);
    v_current_ = Eigen::VectorXd::Zero(model_.nv);
    
    initialized_ = true;
    return true;
    
  } catch (const std::exception& e) {
    initialized_ = false;
    return false;
  }
}

void EiriarmDynamics::updateState(const Eigen::VectorXd& q, const Eigen::VectorXd& v)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  
  if (q.size() != model_.nq || v.size() != model_.nv) {
    throw std::runtime_error("State vector size mismatch");
  }
  
  q_current_ = q;
  v_current_ = v;
}

Eigen::VectorXd EiriarmDynamics::computeGravity()
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  
  // Compute generalized gravity g(q)
  pinocchio::computeGeneralizedGravity(model_, *data_, q_current_);
  
  return data_->g;
}

Eigen::VectorXd EiriarmDynamics::computeImpedance(
  const Eigen::VectorXd& q_desired,
  const Eigen::VectorXd& v_desired,
  const Eigen::VectorXd& stiffness,
  const Eigen::VectorXd& damping)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  
  if (q_desired.size() != model_.nq || v_desired.size() != model_.nv ||
      stiffness.size() != model_.nv || damping.size() != model_.nv) {
    throw std::runtime_error("Input vector size mismatch");
  }
  
  // Compute impedance torque: tau = Kp*(qd-q) + Kd*(vd-v)
  Eigen::VectorXd tau_impedance = Eigen::VectorXd::Zero(model_.nv);
  
  // Position error (for revolute joints, this is simple subtraction)
  Eigen::VectorXd q_error = q_desired - q_current_;
  
  // Velocity error
  Eigen::VectorXd v_error = v_desired - v_current_;
  
  // Compute torque with diagonal gains
  tau_impedance = stiffness.cwiseProduct(q_error) + damping.cwiseProduct(v_error);
  
  return tau_impedance;
}

std::string EiriarmDynamics::getJointName(int joint_id) const
{
  if (!initialized_ || joint_id < 1 || joint_id >= model_.njoints) {
    return "";
  }
  return model_.names[joint_id];
}

int EiriarmDynamics::getJointIdxQ(int joint_id) const
{
  if (!initialized_ || joint_id < 1 || joint_id >= model_.njoints) {
    return -1;
  }
  return model_.joints[joint_id].idx_q();
}

int EiriarmDynamics::getJointIdxV(int joint_id) const
{
  if (!initialized_ || joint_id < 1 || joint_id >= model_.njoints) {
    return -1;
  }
  return model_.joints[joint_id].idx_v();
}

double EiriarmDynamics::getEffortLimit(int joint_id) const
{
  if (!initialized_ || joint_id < 1 || joint_id >= model_.njoints) {
    return 0.0;
  }
  
  int idx_v = model_.joints[joint_id].idx_v();
  if (idx_v >= 0 && idx_v < model_.effortLimit.size()) {
    return model_.effortLimit[idx_v];
  }
  
  return 0.0;
}

bool EiriarmDynamics::isActuated(int joint_id) const
{
  if (!initialized_ || joint_id < 1 || joint_id >= model_.njoints) {
    return false;
  }
  return model_.joints[joint_id].nv() > 0;
}

Eigen::VectorXd EiriarmDynamics::getNeutralConfiguration() const
{
  if (!initialized_) {
    return Eigen::VectorXd();
  }
  return pinocchio::neutral(model_);
}

int EiriarmDynamics::getFrameId(const std::string& frame_name) const
{
  if (!initialized_) {
    return -1;
  }
  
  if (!model_.existFrame(frame_name)) {
    return -1;
  }
  
  return static_cast<int>(model_.getFrameId(frame_name));
}

pinocchio::SE3 EiriarmDynamics::computeFK(int frame_id)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  
  if (frame_id < 0 || frame_id >= static_cast<int>(model_.nframes)) {
    throw std::runtime_error("Invalid frame_id for FK");
  }
  
  // Compute forward kinematics
  pinocchio::forwardKinematics(model_, *data_, q_current_);
  pinocchio::updateFramePlacement(model_, *data_, static_cast<pinocchio::FrameIndex>(frame_id));
  
  return data_->oMf[frame_id];
}

Eigen::MatrixXd EiriarmDynamics::computeFrameJacobian(int frame_id)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  
  if (frame_id < 0 || frame_id >= static_cast<int>(model_.nframes)) {
    throw std::runtime_error("Invalid frame_id for Jacobian");
  }
  
  // Compute joint Jacobian in LOCAL_WORLD_ALIGNED frame
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, model_.nv);
  pinocchio::computeFrameJacobian(
    model_, *data_, q_current_,
    static_cast<pinocchio::FrameIndex>(frame_id),
    pinocchio::LOCAL_WORLD_ALIGNED, J);
  
  return J;
}

bool EiriarmDynamics::solveIK(
  int frame_id,
  const pinocchio::SE3& target_pose,
  const Eigen::VectorXd& q_init,
  Eigen::VectorXd& q_result,
  int max_iter,
  double eps,
  double damping,
  double dt)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  
  if (frame_id < 0 || frame_id >= static_cast<int>(model_.nframes)) {
    throw std::runtime_error("Invalid frame_id for IK");
  }
  
  if (q_init.size() != model_.nq) {
    throw std::runtime_error("q_init size mismatch");
  }
  
  q_result = q_init;
  pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(frame_id);
  
  Eigen::MatrixXd J(6, model_.nv);
  
  for (int iter = 0; iter < max_iter; ++iter) {
    // Compute FK at current q
    pinocchio::forwardKinematics(model_, *data_, q_result);
    pinocchio::updateFramePlacement(model_, *data_, fid);
    
    // Compute pose error in body frame: current^{-1} * target
    pinocchio::SE3 iMd = data_->oMf[fid].actInv(target_pose);
    Eigen::Matrix<double, 6, 1> err = pinocchio::log6(iMd).toVector();
    
    if (err.norm() < eps) {
      return true;
    }
    
    // Compute Jacobian at current q (LOCAL frame to match log6 body-frame error)
    J.setZero();
    pinocchio::computeFrameJacobian(
      model_, *data_, q_result, fid,
      pinocchio::LOCAL, J);
    
    // Damped pseudoinverse: J_pinv = J^T * (J * J^T + lambda^2 * I)^{-1}
    Eigen::MatrixXd JJt = J * J.transpose();
    JJt.diagonal().array() += damping * damping;
    Eigen::MatrixXd J_pinv = J.transpose() * JJt.ldlt().solve(Eigen::MatrixXd::Identity(6, 6));
    
    Eigen::VectorXd dq = J_pinv * err;
    
    // Update q with step size
    q_result = pinocchio::integrate(model_, q_result, dt * dq);
    
    // Clamp to joint limits
    for (int i = 0; i < model_.nq; ++i) {
      if (model_.lowerPositionLimit[i] < model_.upperPositionLimit[i]) {
        q_result[i] = std::max(model_.lowerPositionLimit[i],
                               std::min(q_result[i], model_.upperPositionLimit[i]));
      }
    }
  }
  
  // Did not converge, but return best result
  return false;
}

bool EiriarmDynamics::solveIKActiveJoints(
  int frame_id,
  const pinocchio::SE3& target_pose,
  const std::vector<int>& active_idx_v,
  const Eigen::VectorXd& q_init,
  Eigen::VectorXd& q_result,
  int max_iter,
  double eps,
  double damping,
  double dt)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }

  if (frame_id < 0 || frame_id >= static_cast<int>(model_.nframes)) {
    throw std::runtime_error("Invalid frame_id for active-joint IK");
  }

  if (q_init.size() != model_.nq) {
    throw std::runtime_error("q_init size mismatch");
  }

  std::vector<bool> active_mask(static_cast<size_t>(model_.nv), false);
  for (const int idx : active_idx_v) {
    if (idx >= 0 && idx < model_.nv) {
      active_mask[static_cast<size_t>(idx)] = true;
    }
  }
  if (std::none_of(active_mask.begin(), active_mask.end(), [](bool active) { return active; })) {
    throw std::runtime_error("No active joints for active-joint IK");
  }

  q_result = q_init;
  const pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(frame_id);
  Eigen::MatrixXd J(6, model_.nv);
  Eigen::MatrixXd J_active(6, model_.nv);

  for (int iter = 0; iter < max_iter; ++iter) {
    pinocchio::forwardKinematics(model_, *data_, q_result);
    pinocchio::updateFramePlacement(model_, *data_, fid);

    const pinocchio::SE3 iMd = data_->oMf[fid].actInv(target_pose);
    const Eigen::Matrix<double, 6, 1> err = pinocchio::log6(iMd).toVector();
    if (err.norm() < eps) {
      return true;
    }

    J.setZero();
    pinocchio::computeFrameJacobian(
      model_, *data_, q_result, fid, pinocchio::LOCAL, J);

    J_active = J;
    for (int col = 0; col < model_.nv; ++col) {
      if (!active_mask[static_cast<size_t>(col)]) {
        J_active.col(col).setZero();
      }
    }

    Eigen::MatrixXd JJt = J_active * J_active.transpose();
    JJt.diagonal().array() += damping * damping;
    const Eigen::VectorXd dq =
      J_active.transpose() * JJt.ldlt().solve(err);

    q_result = pinocchio::integrate(model_, q_result, dt * dq);

    // The current fixed-base arm/waist models are all 1-DoF joints, so nq==nv.
    // Freeze non-active joints explicitly to avoid tiny numerical drift.
    if (model_.nq == model_.nv) {
      for (int i = 0; i < model_.nq; ++i) {
        if (!active_mask[static_cast<size_t>(i)]) {
          q_result[i] = q_init[i];
        }
      }
    }

    for (int i = 0; i < model_.nq; ++i) {
      if (model_.lowerPositionLimit[i] < model_.upperPositionLimit[i]) {
        q_result[i] = std::max(model_.lowerPositionLimit[i],
                               std::min(q_result[i], model_.upperPositionLimit[i]));
      }
    }
  }

  return false;
}

bool EiriarmDynamics::solveIKPosition(
  int frame_id,
  const Eigen::Vector3d& target_position,
  const Eigen::VectorXd& q_init,
  Eigen::VectorXd& q_result,
  int max_iter,
  double eps,
  double damping,
  double dt)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  
  if (frame_id < 0 || frame_id >= static_cast<int>(model_.nframes)) {
    throw std::runtime_error("Invalid frame_id for IK");
  }
  
  if (q_init.size() != model_.nq) {
    throw std::runtime_error("q_init size mismatch");
  }
  
  q_result = q_init;
  pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(frame_id);
  
  Eigen::MatrixXd J_full(6, model_.nv);
  
  for (int iter = 0; iter < max_iter; ++iter) {
    // Compute FK at current q
    pinocchio::forwardKinematics(model_, *data_, q_result);
    pinocchio::updateFramePlacement(model_, *data_, fid);
    
    // Position error only (3D, in world frame)
    Eigen::Vector3d err = target_position - data_->oMf[fid].translation();
    
    // Check convergence
    if (err.norm() < eps) {
      return true;
    }
    
    // Compute full Jacobian, then extract linear part (top 3 rows) in world frame
    J_full.setZero();
    pinocchio::computeFrameJacobian(
      model_, *data_, q_result, fid,
      pinocchio::LOCAL_WORLD_ALIGNED, J_full);
    
    // Use only the linear (translation) part: rows 0-2
    Eigen::MatrixXd Jv = J_full.topRows(3);  // 3 x nv
    
    // Damped least-squares: dq = Jv^T * (Jv * Jv^T + lambda^2 * I)^{-1} * err
    Eigen::Matrix3d JJt = Jv * Jv.transpose();
    JJt.diagonal().array() += damping * damping;
    
    Eigen::VectorXd dq = Jv.transpose() * JJt.ldlt().solve(err);
    
    // Update q with step size
    q_result = pinocchio::integrate(model_, q_result, dt * dq);
    
    // Clamp to joint limits
    for (int i = 0; i < model_.nq; ++i) {
      if (model_.lowerPositionLimit[i] < model_.upperPositionLimit[i]) {
        q_result[i] = std::max(model_.lowerPositionLimit[i],
                               std::min(q_result[i], model_.upperPositionLimit[i]));
      }
    }
  }
  
  // Did not converge, but return best result
  return false;
}

bool EiriarmDynamics::solveIKWithArmAngleNullspace(
  int ee_frame_id,
  const pinocchio::SE3& target_pose,
  int shoulder_frame_id,
  int elbow_frame_id,
  const Eigen::Vector3d& wrist_target,
  const Eigen::Vector3d& reference_elbow_direction,
  double desired_arm_angle,
  const std::vector<int>& active_idx_v,
  const Eigen::VectorXd& q_init,
  Eigen::VectorXd& q_result,
  int max_iter,
  double eps,
  double damping_ee,
  double dt,
  double k_phi,
  double damping_phi,
  double max_qdot_phi,
  double max_qdot_total,
  ArmAngleNullspaceDebug* debug)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  if (ee_frame_id < 0 || ee_frame_id >= static_cast<int>(model_.nframes) ||
      shoulder_frame_id < 0 || shoulder_frame_id >= static_cast<int>(model_.nframes) ||
      elbow_frame_id < 0 || elbow_frame_id >= static_cast<int>(model_.nframes)) {
    throw std::runtime_error("Invalid frame_id for arm-angle nullspace IK");
  }
  if (q_init.size() != model_.nq) {
    throw std::runtime_error("q_init size mismatch");
  }

  std::vector<int> active;
  active.reserve(active_idx_v.size());
  std::vector<bool> active_mask(static_cast<size_t>(model_.nv), false);
  for (const int idx : active_idx_v) {
    if (idx >= 0 && idx < model_.nv && !active_mask[static_cast<size_t>(idx)]) {
      active.push_back(idx);
      active_mask[static_cast<size_t>(idx)] = true;
    }
  }
  if (active.empty()) {
    throw std::runtime_error("No active joints for arm-angle nullspace IK");
  }

  q_result = q_init;
  const pinocchio::FrameIndex ee_fid = static_cast<pinocchio::FrameIndex>(ee_frame_id);
  const pinocchio::FrameIndex shoulder_fid =
    static_cast<pinocchio::FrameIndex>(shoulder_frame_id);
  const pinocchio::FrameIndex elbow_fid =
    static_cast<pinocchio::FrameIndex>(elbow_frame_id);

  Eigen::MatrixXd J(6, model_.nv);
  Eigen::MatrixXd J_active(6, model_.nv);
  bool ee_converged = false;

  for (int iter = 0; iter < max_iter; ++iter) {
    pinocchio::forwardKinematics(model_, *data_, q_result);
    pinocchio::updateFramePlacement(model_, *data_, ee_fid);

    const pinocchio::SE3 iMd = data_->oMf[ee_fid].actInv(target_pose);
    const Eigen::Matrix<double, 6, 1> err = pinocchio::log6(iMd).toVector();
    if (err.norm() < eps) {
      ee_converged = true;
    }

    J.setZero();
    pinocchio::computeFrameJacobian(
      model_, *data_, q_result, ee_fid, pinocchio::LOCAL, J);
    J_active = J;
    for (int col = 0; col < model_.nv; ++col) {
      if (!active_mask[static_cast<size_t>(col)]) {
        J_active.col(col).setZero();
      }
    }

    Eigen::MatrixXd JJt = J_active * J_active.transpose();
    JJt.diagonal().array() += damping_ee * damping_ee;
    Eigen::MatrixXd J_pinv =
      J_active.transpose() * JJt.ldlt().solve(Eigen::MatrixXd::Identity(6, 6));

    Eigen::VectorXd qdot_ee = J_pinv * err;
    Eigen::MatrixXd N =
      Eigen::MatrixXd::Identity(model_.nv, model_.nv) - J_pinv * J_active;

    double phi_now = 0.0;
    double e_phi = 0.0;
    double r_now_raw_norm = 0.0;
    const bool have_phi = computeArmAngleForQ(
      model_, *data_, q_result, shoulder_fid, elbow_fid, wrist_target,
      reference_elbow_direction, phi_now, &r_now_raw_norm);
    if (have_phi) {
      e_phi = wrapAngle(phi_now - desired_arm_angle);
    }

    Eigen::VectorXd qdot_phi = Eigen::VectorXd::Zero(model_.nv);
    if (have_phi && std::abs(k_phi) > 1e-12) {
      Eigen::MatrixXd J_phi = Eigen::MatrixXd::Zero(1, model_.nv);
      const double fd_eps = 1e-5;
      for (const int idx : active) {
        Eigen::VectorXd dv = Eigen::VectorXd::Zero(model_.nv);
        dv[idx] = fd_eps;
        const Eigen::VectorXd q_plus = pinocchio::integrate(model_, q_result, dv);
        const Eigen::VectorXd q_minus = pinocchio::integrate(model_, q_result, -dv);

        double phi_plus = 0.0;
        double phi_minus = 0.0;
        if (computeArmAngleForQ(
              model_, *data_, q_plus, shoulder_fid, elbow_fid, wrist_target,
              reference_elbow_direction, phi_plus, nullptr) &&
            computeArmAngleForQ(
              model_, *data_, q_minus, shoulder_fid, elbow_fid, wrist_target,
              reference_elbow_direction, phi_minus, nullptr))
        {
          const double e_plus = wrapAngle(phi_plus - desired_arm_angle);
          const double e_minus = wrapAngle(phi_minus - desired_arm_angle);
          J_phi(0, idx) = wrapAngle(e_plus - e_minus) / (2.0 * fd_eps);
        }
      }

      const double denom =
        (J_phi * J_phi.transpose())(0, 0) + damping_phi * damping_phi;
      if (denom > 1e-12 && std::isfinite(denom)) {
        // J_phi is the derivative of the scalar error. Use the negative
        // gradient direction so positive k_phi reduces the signed error.
        qdot_phi = -J_phi.transpose() * ((k_phi * e_phi) / denom);
        for (int col = 0; col < model_.nv; ++col) {
          if (!active_mask[static_cast<size_t>(col)]) {
            qdot_phi[col] = 0.0;
          }
        }
        clampNorm(qdot_phi, max_qdot_phi);
      }
    }

    Eigen::VectorXd qdot_null = N * qdot_phi;
    clampNorm(qdot_null, max_qdot_phi);
    Eigen::VectorXd qdot_cmd = qdot_ee + qdot_null;
    for (int col = 0; col < model_.nv; ++col) {
      if (!active_mask[static_cast<size_t>(col)]) {
        qdot_cmd[col] = 0.0;
      }
    }
    clampNorm(qdot_cmd, max_qdot_total);

    if (debug) {
      debug->e_phi = e_phi;
      debug->r_now_raw_norm = r_now_raw_norm;
      debug->qdot_ee_norm = qdot_ee.norm();
      debug->qdot_phi_norm = qdot_phi.norm();
      debug->qdot_cmd_norm = qdot_cmd.norm();
      debug->phi_now = phi_now;
      debug->desired_phi = desired_arm_angle;
      debug->qdot_null_active.clear();
      debug->qdot_null_active.reserve(active.size());
      for (const int idx : active) {
        debug->qdot_null_active.push_back(qdot_null[idx]);
      }
    }

    if (ee_converged && qdot_cmd.norm() < eps) {
      return true;
    }

    q_result = pinocchio::integrate(model_, q_result, dt * qdot_cmd);

    for (int i = 0; i < model_.nq; ++i) {
      if (model_.lowerPositionLimit[i] < model_.upperPositionLimit[i]) {
        q_result[i] = std::max(model_.lowerPositionLimit[i],
                               std::min(q_result[i], model_.upperPositionLimit[i]));
      }
    }
  }

  return ee_converged && q_result.allFinite();
}

Eigen::VectorXd EiriarmDynamics::applyNullSpaceMotion(
  int frame_id,
  const Eigen::VectorXd& q_in,
  const Eigen::VectorXd& null_bias,
  double alpha,
  double damping)
{
  if (!initialized_) {
    throw std::runtime_error("EiriarmDynamics not initialized");
  }
  if (frame_id < 0 || frame_id >= static_cast<int>(model_.nframes)) {
    throw std::runtime_error("Invalid frame_id for null-space motion");
  }
  if (q_in.size() != model_.nq || null_bias.size() != model_.nv) {
    throw std::runtime_error("Size mismatch in applyNullSpaceMotion");
  }

  pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(frame_id);

  // Compute FK and Jacobian at q_in
  pinocchio::forwardKinematics(model_, *data_, q_in);
  pinocchio::updateFramePlacement(model_, *data_, fid);

  Eigen::MatrixXd J(6, model_.nv);
  J.setZero();
  pinocchio::computeFrameJacobian(
    model_, *data_, q_in, fid,
    pinocchio::LOCAL, J);  // Must match solveIK's frame for consistent null-space

  // Damped pseudoinverse: J_pinv = J^T * (J * J^T + lambda^2 * I)^{-1}
  Eigen::MatrixXd JJt = J * J.transpose();  // 6x6
  JJt.diagonal().array() += damping * damping;
  Eigen::MatrixXd J_pinv = J.transpose() * JJt.ldlt().solve(
    Eigen::MatrixXd::Identity(6, 6));  // nv x 6

  // Null-space projector: N = I - J_pinv * J   (nv x nv)
  Eigen::MatrixXd N = Eigen::MatrixXd::Identity(model_.nv, model_.nv) - J_pinv * J;

  // Project bias into null space and apply
  Eigen::VectorXd dq_null = alpha * N * null_bias;

  // Integrate
  Eigen::VectorXd q_out = pinocchio::integrate(model_, q_in, dq_null);

  // Clamp to joint limits
  for (int i = 0; i < model_.nq; ++i) {
    if (model_.lowerPositionLimit[i] < model_.upperPositionLimit[i]) {
      q_out[i] = std::max(model_.lowerPositionLimit[i],
                           std::min(q_out[i], model_.upperPositionLimit[i]));
    }
  }

  return q_out;
}

}  // namespace eiriarm_dynamics
