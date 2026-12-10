#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacdotsolver.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/jntarrayvel.hpp>
#include <kdl/jntspaceinertiamatrix.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "bio_lab_interfaces/action/move_cartesian.hpp"

namespace bio_lab_logistics
{

/**
 * 200 Hz KDL Operational-Space Inverse Dynamics / Cartesian Impedance Effort Controller
 * for the 4-DoF Armando manipulator (j0..j3).
 */
class ArmandoCartesianEffort : public rclcpp::Node
{
public:
  using MoveCartesian = bio_lab_interfaces::action::MoveCartesian;
  using GoalHandleMove = rclcpp_action::ServerGoalHandle<MoveCartesian>;

  ArmandoCartesianEffort()
  : Node("armando_cartesian_effort")
  {
    root_link_ = declare_parameter<std::string>("root_link", "world");
    tip_link_ = declare_parameter<std::string>("tip_link", "ee_tip");
    control_mode_ = declare_parameter<std::string>("control_mode", "operational_space_id");
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 200.0);

    kp_pos_ = declare_parameter<double>("kp_pos", 90.0);
    kd_pos_ = declare_parameter<double>("kd_pos", 19.0);
    ki_pos_ = declare_parameter<double>("ki_pos", 18.0);
    kp_imp_ = declare_parameter<double>("kp_imp", 140.0);
    kd_imp_ = declare_parameter<double>("kd_imp", 16.0);
    damping_lambda_ = declare_parameter<double>("damping_lambda", 0.02);
    nullspace_kp_ = declare_parameter<double>("nullspace_kp", 140.0);
    nullspace_kd_ = declare_parameter<double>("nullspace_kd", 18.0);
    nullspace_pitch_sum_des_ = declare_parameter<double>("nullspace_pitch_sum_des", 3.14159);
    integral_limit_ = declare_parameter<double>("integral_limit", 0.03);
    torque_limit_ = declare_parameter<double>("torque_limit", 12.0);
    pos_tolerance_ = declare_parameter<double>("pos_tolerance", 0.012);

    joint_names_ = {"j0", "j1", "j2", "j3"};
    q_.resize(4);
    dq_.resize(4);
    q_.data.setZero();
    dq_.data.setZero();

    // Ready pose in front (+X) matching initial joint config [0.0, 0.20, 1.00, 1.00]
    home_position_ = Eigen::Vector3d(0.145, 0.0, 0.36);

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    urdf_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", latched_qos,
      std::bind(&ArmandoCartesianEffort::urdfCallback, this, std::placeholders::_1));

    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      std::bind(&ArmandoCartesianEffort::jointStateCallback, this, std::placeholders::_1));

    live_target_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/armando/live_target", 10,
      std::bind(&ArmandoCartesianEffort::liveTargetCallback, this, std::placeholders::_1));

    effort_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/effort_controller/commands", 10);
    ee_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
      "/armando/ee_position", 10);
    err_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      "/armando/cartesian_error", 10);

    action_server_ = rclcpp_action::create_server<MoveCartesian>(
      this,
      "/armando/move_cartesian",
      std::bind(&ArmandoCartesianEffort::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ArmandoCartesianEffort::handleCancel, this, std::placeholders::_1),
      std::bind(&ArmandoCartesianEffort::handleAccepted, this, std::placeholders::_1));

    const auto period_us = static_cast<int64_t>(1e6 / std::max(control_rate_hz_, 50.0));
    control_timer_ = create_wall_timer(
      std::chrono::microseconds(period_us),
      std::bind(&ArmandoCartesianEffort::controlLoop, this));

    RCLCPP_INFO(
      get_logger(),
      "ArmandoCartesianEffort started (mode=%s, rate=%.0f Hz, chain=%s->%s)",
      control_mode_.c_str(), control_rate_hz_, root_link_.c_str(), tip_link_.c_str());
  }

private:
  void urdfCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (kdl_ready_ || msg->data.empty()) {
      return;
    }

    KDL::Tree tree;
    if (!kdl_parser::treeFromString(msg->data, tree)) {
      RCLCPP_ERROR(get_logger(), "Failed to parse KDL tree from /robot_description.");
      return;
    }
    if (!tree.getChain(root_link_, tip_link_, chain_)) {
      RCLCPP_ERROR(
        get_logger(), "Failed to extract KDL chain '%s' -> '%s'.",
        root_link_.c_str(), tip_link_.c_str());
      return;
    }
    if (chain_.getNrOfJoints() != 4) {
      RCLCPP_ERROR(
        get_logger(), "Expected 4 joints in KDL chain, got %u.", chain_.getNrOfJoints());
      return;
    }

    fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    jac_dot_solver_ = std::make_unique<KDL::ChainJntToJacDotSolver>(chain_);
    dyn_solver_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0.0, 0.0, -9.81));
    kdl_ready_ = true;

    RCLCPP_INFO(get_logger(), "KDL 4-DoF chain & dynamics initialized.");
  }

  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    size_t matched = 0;
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      for (size_t j = 0; j < msg->name.size(); ++j) {
        if (msg->name[j] == joint_names_[i]) {
          if (j < msg->position.size()) {
            q_(i) = msg->position[j];
          }
          if (j < msg->velocity.size()) {
            dq_(i) = msg->velocity[j];
          }
          ++matched;
          break;
        }
      }
    }
    if (matched == joint_names_.size()) {
      joints_ready_ = true;
    }
  }

  void liveTargetCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!track_live_) {
      return;
    }
    const Eigen::Vector3d p_new(msg->point.x, msg->point.y, msg->point.z);
    // Gentle low-pass smoothing for live collaborative target updates
    hold_pos_ = 0.85 * hold_pos_ + 0.15 * p_new;
  }

  static double segmentOriginDistanceXY(const Eigen::Vector3d & p0, const Eigen::Vector3d & p1)
  {
    const Eigen::Vector2d a(p0.x(), p0.y());
    const Eigen::Vector2d b(p1.x(), p1.y());
    const Eigen::Vector2d ab = b - a;
    const double len2 = ab.squaredNorm();
    if (len2 < 1e-8) {
      return a.norm();
    }
    const double t = std::clamp(-a.dot(ab) / len2, 0.0, 1.0);
    return (a + t * ab).norm();
  }

  void configureTrajectory(const Eigen::Vector3d & start, const Eigen::Vector3d & goal, double duration)
  {
    traj_start_pos_ = start;
    traj_goal_pos_ = goal;
    const double d_min = segmentOriginDistanceXY(start, goal);
    const double r0 = std::hypot(start.x(), start.y());
    const double r1 = std::hypot(goal.x(), goal.y());
    const double th0 = std::atan2(start.y(), start.x());
    const double th1 = std::atan2(goal.y(), goal.x());
    const double d_theta = std::abs(th1 - th0);

    // Use a collision-free cylindrical arc around +X when a straight line would pass near the central column
    traj_use_arc_ = (d_min < 0.115) && (r0 > 0.06) && (r1 > 0.06) && (d_theta > 0.6);
    traj_duration_ = traj_use_arc_ ? std::max(duration, 2.6) : std::max(duration, 0.2);

    if (traj_use_arc_) {
      RCLCPP_INFO(
        get_logger(),
        "Trajectory crosses central column (d_min=%.3fm): using safe +X Cartesian arc.",
        d_min);
    }
    traj_start_time_ = now();
    traj_active_ = true;
  }

  void evalQuintic(
    double t_elapsed,
    Eigen::Vector3d & p_d,
    Eigen::Vector3d & v_d,
    Eigen::Vector3d & a_d) const
  {
    const double T = std::max(traj_duration_, 0.15);
    const double s_t = std::clamp(t_elapsed / T, 0.0, 1.0);
    const double s2 = s_t * s_t;
    const double s3 = s2 * s_t;
    const double s4 = s3 * s_t;
    const double s5 = s4 * s_t;

    const double sigma = 10.0 * s3 - 15.0 * s4 + 6.0 * s5;
    const double sigma_d = (30.0 * s2 - 60.0 * s3 + 30.0 * s4) / T;
    const double sigma_dd = (60.0 * s_t - 180.0 * s2 + 120.0 * s3) / (T * T);

    if (!traj_use_arc_) {
      const Eigen::Vector3d dp = traj_goal_pos_ - traj_start_pos_;
      p_d = traj_start_pos_ + sigma * dp;
      v_d = sigma_d * dp;
      a_d = sigma_dd * dp;
      return;
    }

    // C2-smooth cylindrical arc through +X (theta = 0) with mid-swing lift
    const double r0 = std::hypot(traj_start_pos_.x(), traj_start_pos_.y());
    const double r1 = std::hypot(traj_goal_pos_.x(), traj_goal_pos_.y());
    const double th0 = std::atan2(traj_start_pos_.y(), traj_start_pos_.x());
    const double th1 = std::atan2(traj_goal_pos_.y(), traj_goal_pos_.x());
    const double z0 = traj_start_pos_.z();
    const double z1 = traj_goal_pos_.z();

    const double r_mid_target = 0.165;
    const double dr_bump = std::max(0.0, r_mid_target - 0.5 * (r0 + r1));
    const double z_mid_target = 0.35;
    const double dz_bump = std::max(0.0, z_mid_target - 0.5 * (z0 + z1));

    const double r = (1.0 - sigma) * r0 + sigma * r1 + 4.0 * sigma * (1.0 - sigma) * dr_bump;
    const double rp = (r1 - r0) + 4.0 * (1.0 - 2.0 * sigma) * dr_bump;
    const double rpp = -8.0 * dr_bump;

    const double th = (1.0 - sigma) * th0 + sigma * th1;
    const double thp = th1 - th0;

    const double z = (1.0 - sigma) * z0 + sigma * z1 + 4.0 * sigma * (1.0 - sigma) * dz_bump;
    const double zp = (z1 - z0) + 4.0 * (1.0 - 2.0 * sigma) * dz_bump;
    const double zpp = -8.0 * dz_bump;

    const double c = std::cos(th);
    const double s = std::sin(th);

    p_d = Eigen::Vector3d(r * c, r * s, z);

    const Eigen::Vector3d p_prime(
      rp * c - r * thp * s,
      rp * s + r * thp * c,
      zp);
    const Eigen::Vector3d p_dprime(
      (rpp - r * thp * thp) * c - 2.0 * rp * thp * s,
      (rpp - r * thp * thp) * s + 2.0 * rp * thp * c,
      zpp);

    v_d = sigma_d * p_prime;
    a_d = sigma_dd * p_prime + (sigma_d * sigma_d) * p_dprime;
  }

  void controlLoop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!kdl_ready_ || !joints_ready_) {
      return;
    }

    KDL::Frame ee_frame;
    fk_solver_->JntToCart(q_, ee_frame);
    cur_pos_ = Eigen::Vector3d(ee_frame.p.x(), ee_frame.p.y(), ee_frame.p.z());

    if (!hold_initialized_) {
      // Smoothly move to ready pose on first valid joint reading instead of sagging
      configureTrajectory(cur_pos_, home_position_, 1.5);
      hold_pos_ = home_position_;
      hold_initialized_ = true;
      RCLCPP_INFO(
        get_logger(),
        "Armando ready: moving smoothly from [%.3f, %.3f, %.3f] to home [%.3f, %.3f, %.3f].",
        cur_pos_.x(), cur_pos_.y(), cur_pos_.z(),
        home_position_.x(), home_position_.y(), home_position_.z());
    }

    Eigen::Vector3d p_des = hold_pos_;
    Eigen::Vector3d v_des = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_des = Eigen::Vector3d::Zero();

    if (traj_active_) {
      const double elapsed = (now() - traj_start_time_).seconds();
      evalQuintic(elapsed, p_des, v_des, a_des);
      if (elapsed >= traj_duration_) {
        hold_pos_ = traj_goal_pos_;
      }
    }

    // 3x4 translational Jacobian & Jdot * dq
    KDL::Jacobian jac_kdl(4);
    jac_solver_->JntToJac(q_, jac_kdl);
    const Eigen::Matrix<double, 3, 4> Jv = jac_kdl.data.topRows<3>();

    KDL::JntArrayVel qv(q_, dq_);
    KDL::Twist jdot_dq_twist;
    jac_dot_solver_->JntToJacDot(qv, jdot_dq_twist);
    const Eigen::Vector3d Jv_dot_dq(
      jdot_dq_twist.vel.x(), jdot_dq_twist.vel.y(), jdot_dq_twist.vel.z());

    // Joint-space dynamics M(q), C(q, dq), G(q)
    KDL::JntSpaceInertiaMatrix M_kdl(4);
    KDL::JntArray C_kdl(4);
    KDL::JntArray G_kdl(4);
    dyn_solver_->JntToMass(q_, M_kdl);
    dyn_solver_->JntToCoriolis(q_, dq_, C_kdl);
    dyn_solver_->JntToGravity(q_, G_kdl);

    const Eigen::Matrix4d M = M_kdl.data;
    const Eigen::Vector4d C = C_kdl.data;
    const Eigen::Vector4d G = G_kdl.data;
    const Eigen::Vector4d dq_eig = dq_.data;

    // Cartesian errors
    const Eigen::Vector3d e_p = p_des - cur_pos_;
    const Eigen::Vector3d v_cur = Jv * dq_eig;
    const Eigen::Vector3d e_v = v_des - v_cur;

    const double dt = 1.0 / std::max(control_rate_hz_, 50.0);
    pos_integral_ += e_p * dt;
    for (int i = 0; i < 3; ++i) {
      pos_integral_(i) = std::clamp(pos_integral_(i), -integral_limit_, integral_limit_);
    }

    // Damped Least-Squares pseudoinverse Jv# = Jv^T (Jv Jv^T + lambda^2 I)^-1
    const Eigen::Matrix3d JJt =
      Jv * Jv.transpose() + (damping_lambda_ * damping_lambda_) * Eigen::Matrix3d::Identity();
    const Eigen::Matrix<double, 4, 3> Jv_pinv = Jv.transpose() * JJt.inverse();
    const Eigen::Matrix4d N = Eigen::Matrix4d::Identity() - Jv_pinv * Jv;

    // Redundancy resolution in null-space: keep wrist vertical (pitch_sum=pi) + keep elbow forward (j2 >= 0.25)
    const double pitch_sum = q_(1) + q_(2) + q_(3);
    const double pitch_err = nullspace_pitch_sum_des_ - pitch_sum;
    Eigen::Vector4d ddq_null = -nullspace_kd_ * dq_eig;
    ddq_null(1) += nullspace_kp_ * pitch_err;
    ddq_null(2) += nullspace_kp_ * pitch_err;
    ddq_null(3) += nullspace_kp_ * pitch_err;
    if (q_(2) < 0.25) {
      ddq_null(2) += 60.0 * (0.25 - q_(2));
    }

    // Payload gravity compensation at end-effector
    const Eigen::Vector3d f_payload(0.0, 0.0, payload_mass_ * 9.81);

    Eigen::Vector4d tau;
    if (control_mode_ == "cartesian_impedance") {
      const Eigen::Vector3d f_cmd =
        kp_imp_ * e_p + kd_imp_ * e_v + (kp_imp_ * 0.25) * pos_integral_ + f_payload;
      tau = Jv.transpose() * f_cmd + C + G + N * (0.04 * ddq_null);
    } else {
      // Operational-Space Inverse Dynamics (Computed Torque)
      const Eigen::Vector3d a_cmd = a_des + kp_pos_ * e_p + kd_pos_ * e_v + ki_pos_ * pos_integral_;
      const Eigen::Vector4d ddq_cmd = Jv_pinv * (a_cmd - Jv_dot_dq) + N * ddq_null;
      tau = M * ddq_cmd + C + G + Jv.transpose() * f_payload;
    }

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.resize(4);
    for (size_t i = 0; i < 4; ++i) {
      tau(i) = std::clamp(tau(i), -torque_limit_, torque_limit_);
      cmd.data[i] = tau(i);
    }
    effort_pub_->publish(cmd);

    last_err_ = e_p.norm();
    last_tau_norm_ = tau.norm();

    // Publish telemetry at ~50 Hz
    if (++loop_count_ % 4 == 0) {
      const auto stamp = now();
      geometry_msgs::msg::PointStamped ps;
      ps.header.stamp = stamp;
      ps.header.frame_id = root_link_;
      ps.point.x = cur_pos_.x();
      ps.point.y = cur_pos_.y();
      ps.point.z = cur_pos_.z();
      ee_pub_->publish(ps);

      geometry_msgs::msg::Vector3Stamped es;
      es.header.stamp = stamp;
      es.header.frame_id = root_link_;
      es.vector.x = last_err_;
      es.vector.y = e_v.norm();
      es.vector.z = last_tau_norm_;
      err_pub_->publish(es);
    }
  }

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const MoveCartesian::Goal> goal)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!kdl_ready_ || !joints_ready_) {
      RCLCPP_WARN(get_logger(), "Rejecting MoveCartesian goal: KDL or joint_states not ready.");
      return rclcpp_action::GoalResponse::REJECT;
    }
    RCLCPP_INFO(
      get_logger(), "Accepted MoveCartesian goal: mode='%s', target=(%.3f, %.3f, %.3f), T=%.2fs",
      goal->mode.c_str(), goal->target_position.x, goal->target_position.y,
      goal->target_position.z, goal->duration);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleMove>)
  {
    RCLCPP_WARN(get_logger(), "MoveCartesian cancel REJECTED: arm motion cannot be interrupted mid-task.");
    return rclcpp_action::CancelResponse::REJECT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleMove> goal_handle)
  {
    std::thread{std::bind(&ArmandoCartesianEffort::executeGoal, this, std::placeholders::_1),
      goal_handle}.detach();
  }

  void executeGoal(const std::shared_ptr<GoalHandleMove> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<MoveCartesian::Feedback>();
    auto result = std::make_shared<MoveCartesian::Result>();

    double effective_duration = (goal->duration > 0.2) ? goal->duration : 2.0;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      payload_mass_ = std::max(0.0, goal->payload_mass);
      pos_integral_.setZero();

      if (goal->mode == "track") {
        traj_active_ = false;
        track_live_ = true;
        // Start tracking smoothly from current EE position to avoid step spikes
        hold_pos_ = cur_pos_;
      } else {
        track_live_ = false;
        const Eigen::Vector3d goal_pos = (goal->mode == "home")
          ? home_position_
          : Eigen::Vector3d(
              goal->target_position.x, goal->target_position.y, goal->target_position.z);
        configureTrajectory(cur_pos_, goal_pos, effective_duration);
        effective_duration = traj_duration_;
      }
    }

    rclcpp::Rate rate(20.0);
    const rclcpp::Time t0 = now();
    const double settle_extra = 1.2;
    double sq_sum = 0.0;
    size_t samples = 0;
    double max_tau = 0.0;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          traj_active_ = false;
          track_live_ = false;
          hold_pos_ = cur_pos_;
        }
        result->success = false;
        result->message = "Canceled";
        goal_handle->canceled(result);
        return;
      }

      const double elapsed = (now() - t0).seconds();
      double err = 0.0;
      double tau_norm = 0.0;
      Eigen::Vector3d p_now;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        err = last_err_;
        tau_norm = last_tau_norm_;
        p_now = cur_pos_;
      }

      sq_sum += err * err;
      ++samples;
      max_tau = std::max(max_tau, tau_norm);

      feedback->progress = std::clamp(elapsed / effective_duration, 0.0, 1.0);
      feedback->position_error = err;
      feedback->current_position.x = p_now.x();
      feedback->current_position.y = p_now.y();
      feedback->current_position.z = p_now.z();
      goal_handle->publish_feedback(feedback);

      const bool settled = (elapsed >= effective_duration) && (err <= pos_tolerance_);
      const bool timed_out = (elapsed >= effective_duration + settle_extra);

      if (settled || timed_out) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!track_live_) {
            hold_pos_ = traj_goal_pos_;
          }
          traj_active_ = false;
          track_live_ = false;
        }
        result->final_error = err;
        result->rmse = (samples > 0) ? std::sqrt(sq_sum / samples) : 0.0;
        result->max_torque_norm = max_tau;
        result->success = (err <= pos_tolerance_ * 2.5);
        result->message = result->success ? "Cartesian target reached under effort control"
                                          : "Settled outside tight tolerance";
        goal_handle->succeed(result);
        RCLCPP_INFO(
          get_logger(), "MoveCartesian done: success=%d, err=%.1fmm, rmse=%.1fmm, max_tau=%.2fNm",
          result->success, result->final_error * 1000.0, result->rmse * 1000.0,
          result->max_torque_norm);
        return;
      }

      rate.sleep();
    }
  }

  // Config
  std::string root_link_;
  std::string tip_link_;
  std::string control_mode_;
  double control_rate_hz_;
  double kp_pos_, kd_pos_, ki_pos_;
  double kp_imp_, kd_imp_;
  double damping_lambda_;
  double nullspace_kp_, nullspace_kd_, nullspace_pitch_sum_des_;
  double integral_limit_;
  double torque_limit_;
  double pos_tolerance_;
  std::vector<std::string> joint_names_;
  Eigen::Vector3d home_position_;

  // KDL
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
  std::unique_ptr<KDL::ChainJntToJacDotSolver> jac_dot_solver_;
  std::unique_ptr<KDL::ChainDynParam> dyn_solver_;

  // State
  std::mutex mutex_;
  bool kdl_ready_{false};
  bool joints_ready_{false};
  bool hold_initialized_{false};
  bool traj_active_{false};
  bool traj_use_arc_{false};
  bool track_live_{false};
  KDL::JntArray q_, dq_;
  Eigen::Vector3d cur_pos_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d hold_pos_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d traj_start_pos_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d traj_goal_pos_{Eigen::Vector3d::Zero()};
  rclcpp::Time traj_start_time_;
  double traj_duration_{1.5};
  double payload_mass_{0.0};
  Eigen::Vector3d pos_integral_{Eigen::Vector3d::Zero()};
  double last_err_{0.0};
  double last_tau_norm_{0.0};
  uint64_t loop_count_{0};

  // ROS
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr urdf_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr live_target_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr effort_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr ee_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr err_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp_action::Server<MoveCartesian>::SharedPtr action_server_;
};

}  // namespace bio_lab_logistics

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<bio_lab_logistics::ArmandoCartesianEffort>();
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
