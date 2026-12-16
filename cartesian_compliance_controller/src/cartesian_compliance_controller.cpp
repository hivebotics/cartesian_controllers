////////////////////////////////////////////////////////////////////////////////
// Copyright 2019 FZI Research Center for Information Technology
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
// this list of conditions and the following disclaimer in the documentation
// and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its
// contributors may be used to endorse or promote products derived from this
// software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
////////////////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
/*!\file    cartesian_compliance_controller.cpp
 *
 * \author  Stefan Scherzinger <scherzin@fzi.de>
 * \date    2017/07/27
 *
 */
//-----------------------------------------------------------------------------

#include <cartesian_compliance_controller/cartesian_compliance_controller.h>

#include "cartesian_controller_base/Utility.h"
#include <algorithm>
#include <cmath>
#include "controller_interface/controller_interface.hpp"

namespace cartesian_compliance_controller
{
CartesianComplianceController::CartesianComplianceController()
// Base constructor won't be called in diamond inheritance, so call that
// explicitly
: Base::CartesianControllerBase(),
  MotionBase::CartesianMotionController(),
  ForceBase::CartesianForceController()
{
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
CartesianComplianceController::on_init()
{
  using TYPE = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  if (MotionBase::on_init() != TYPE::SUCCESS || ForceBase::on_init() != TYPE::SUCCESS)
  {
    return TYPE::ERROR;
  }

  auto_declare<std::string>("compliance_ref_link", "");
  auto_declare<bool>("stiffness_in_base_frame", false);
  auto_declare<bool>("force_feedback_enabled", true);
  auto_declare<double>("airborne_handover_duration_s", 0.3);
  m_handover_pub = get_node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "~/airborne_handover", rclcpp::QoS(10).reliable());

  constexpr double default_lin_stiff = 500.0;
  constexpr double default_rot_stiff = 50.0;
  auto_declare<double>("stiffness.trans_x", default_lin_stiff);
  auto_declare<double>("stiffness.trans_y", default_lin_stiff);
  auto_declare<double>("stiffness.trans_z", default_lin_stiff);
  auto_declare<double>("stiffness.rot_x", default_rot_stiff);
  auto_declare<double>("stiffness.rot_y", default_rot_stiff);
  auto_declare<double>("stiffness.rot_z", default_rot_stiff);

  return TYPE::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
CartesianComplianceController::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  using TYPE = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  if (MotionBase::on_configure(previous_state) != TYPE::SUCCESS ||
      ForceBase::on_configure(previous_state) != TYPE::SUCCESS)
  {
    return TYPE::ERROR;
  }

  m_handover_duration = get_node()->get_parameter("airborne_handover_duration_s").as_double();
  if (!std::isfinite(m_handover_duration) || m_handover_duration < 0.05 || m_handover_duration > 2.0) {
    RCLCPP_ERROR(get_node()->get_logger(), "airborne_handover_duration_s must be in [0.05, 2.0]");
    return TYPE::ERROR;
  }
  // Make sure compliance link is part of the robot chain
  m_compliance_ref_link = get_node()->get_parameter("compliance_ref_link").as_string();
  if (!Base::robotChainContains(m_compliance_ref_link))
  {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), m_compliance_ref_link
                                                    << " is not part of the kinematic chain from "
                                                    << Base::m_robot_base_link << " to "
                                                    << Base::m_end_effector_link);
    return TYPE::ERROR;
  }

  // Make sure sensor wrenches are interpreted correctly
  ForceBase::setFtSensorReferenceFrame(m_compliance_ref_link);

  return TYPE::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
CartesianComplianceController::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  // Base::on_activation(..) will get called twice,
  // but that's fine.
  using TYPE = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  if (MotionBase::on_activate(previous_state) != TYPE::SUCCESS ||
      ForceBase::on_activate(previous_state) != TYPE::SUCCESS)
  {
    return TYPE::ERROR;
  }
  m_handover_pub->on_activate();
  m_handover_active.store(false);
  m_previous_feedback.store(get_node()->get_parameter("force_feedback_enabled").as_bool());
  m_target_barrier_ns.store(0);
  m_last_error.setZero();
  return TYPE::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
CartesianComplianceController::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  using TYPE = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  m_handover_active.store(false);
  m_handover_pub->on_deactivate();
  if (MotionBase::on_deactivate(previous_state) != TYPE::SUCCESS ||
      ForceBase::on_deactivate(previous_state) != TYPE::SUCCESS)
  {
    return TYPE::ERROR;
  }
  return TYPE::SUCCESS;
}

controller_interface::return_type CartesianComplianceController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // Synchronize the internal model and the real robot
  Base::m_ik_solver->synchronizeJointPositions(Base::m_joint_state_pos_handles);

  Base::m_ik_solver->updateKinematics();
  // Read one profile snapshot per hardware update. A mid-update parameter
  // change must not disable feedback before the handover edge is handled.
  const auto profile = get_node()->get_parameters({"force_feedback_enabled", "stiffness_in_base_frame",
    "stiffness.trans_x", "stiffness.trans_y", "stiffness.trans_z",
    "stiffness.rot_x", "stiffness.rot_y", "stiffness.rot_z"});
  m_update_feedback = profile[0].as_bool();
  m_update_base_axes = profile[1].as_bool();
  ctrl::Vector6D stiffness;
  for (int axis=0; axis<6; ++axis) stiffness[axis]=profile[axis+2].as_double();
  m_stiffness=stiffness.asDiagonal();
  const bool feedback = m_update_feedback;
  if (m_previous_feedback.load() && !feedback) {
    // Capture measured FK in this update thread, independent of topic/service
    // callback ordering. Begin with exactly the previous net control error.
    m_handover_pose = Base::m_ik_solver->getEndEffectorPose();
    MotionBase::m_target_frame = m_handover_pose;
    m_handover_start_error = m_last_error;
    m_handover_blend.reset(m_handover_duration);
    m_handover_weight = 0.0;
    ++m_handover_id;
    m_target_barrier_ns.store(time.nanoseconds());
    m_handover_active.store(true);
    publishHandover(time, "active");
    RCLCPP_INFO(get_node()->get_logger(), "Airborne handover started: id=%lu duration=%.3fs; measured pose captured", m_handover_id, m_handover_duration);
  } else if (feedback && m_handover_active.load()) {
    m_handover_active.store(false);
    publishHandover(time, "canceled");
  }
  m_previous_feedback.store(feedback);
  if (m_handover_active.load()) {
    m_handover_weight = m_handover_blend.weight();
    MotionBase::m_target_frame = m_handover_pose;
    ForceBase::clearTargetWrench();
  }

  // Control the robot motion in such a way that the resulting net force
  // vanishes. This internal control needs some simulation time steps.
  for (int i = 0; i < Base::m_iterations; ++i)
  {
    // The internal 'simulation time' is deliberately independent of the outer
    // control cycle.
    auto internal_period = rclcpp::Duration::from_seconds(0.02);

    // Compute the net force
    ctrl::Vector6D error = computeComplianceError();

    // Turn Cartesian error into joint motion
    Base::computeJointControlCmds(error, internal_period);
  }

  // Write final commands to the hardware interface
  Base::writeJointControlCmds();
  if (m_handover_active.load()) {
    if (m_handover_weight >= 1.0) {
      m_target_barrier_ns.store(time.nanoseconds());
      m_handover_active.store(false);
      publishHandover(time, "complete");
      RCLCPP_INFO(get_node()->get_logger(), "Airborne handover complete: id=%lu; waiting for a fresh pose target", m_handover_id);
    } else {
      m_handover_blend.advance(period.seconds());
    }
  }

  return controller_interface::return_type::OK;
}

ctrl::Vector6D CartesianComplianceController::computeComplianceError()
{
  // A base-normal force task needs stiffness axes fixed in the same frame as
  // its target wrench, independently of the tool's current orientation.
  const ctrl::Matrix6D stiffness_in_base =
    m_update_base_axes
      ? m_stiffness : Base::displayInBaseLink(m_stiffness, m_compliance_ref_link);

  ctrl::Vector6D force_error = ctrl::Vector6D::Zero();
  if (m_update_feedback)
    force_error = ForceBase::computeForceError();
  ctrl::Vector6D net_force =

    // Spring force in base orientation
    stiffness_in_base * MotionBase::computeMotionError()

    // Sensor and target force in base orientation
    + force_error;

  if (m_handover_active.load()) {
    net_force = (1.0-m_handover_weight)*m_handover_start_error
      + m_handover_weight*(stiffness_in_base*MotionBase::computeMotionError());
  }
  m_last_error = net_force;
  return net_force;
}

void CartesianComplianceController::targetFrameCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr target)
{
  // Reject pre-handover/queued targets and all targets while blending. A fresh
  // command after completion is required before normal tracking can resume.
  const int64_t stamp = int64_t(target->header.stamp.sec)*1000000000LL + target->header.stamp.nanosec;
  if (m_handover_active.load() || (m_target_barrier_ns.load()>0 && stamp <= m_target_barrier_ns.load()) ||
      (m_previous_feedback.load() && !get_node()->get_parameter("force_feedback_enabled").as_bool())) return;
  MotionBase::targetFrameCallback(target);
}

void CartesianComplianceController::targetWrenchCallback(
  const geometry_msgs::msg::WrenchStamped::SharedPtr wrench)
{
  const int64_t stamp = int64_t(wrench->header.stamp.sec)*1000000000LL + wrench->header.stamp.nanosec;
  if (m_handover_active.load() || (m_target_barrier_ns.load()>0 && stamp <= m_target_barrier_ns.load()) ||
      (m_previous_feedback.load() && !get_node()->get_parameter("force_feedback_enabled").as_bool())) return;
  ForceBase::targetWrenchCallback(wrench);
}

void CartesianComplianceController::publishHandover(const rclcpp::Time & time, const std::string & state)
{
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = time;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_node()->get_name() + std::string("/airborne_handover");
  status.level = state == "complete" ? 0 : state == "active" ? 1 : 2;
  status.message = state;
  diagnostic_msgs::msg::KeyValue id;
  id.key = "transition_id"; id.value = std::to_string(m_handover_id);
  status.values.push_back(id);
  message.status.push_back(status);
  m_handover_pub->publish(message);
}

}  // namespace cartesian_compliance_controller

// Pluginlib
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(cartesian_compliance_controller::CartesianComplianceController,
                       controller_interface::ControllerInterface)
