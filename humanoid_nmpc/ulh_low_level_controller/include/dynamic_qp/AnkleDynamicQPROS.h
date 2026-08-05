#pragma once

#include "dynamic_qp/AnkleDynamicQP.h"

#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>

namespace ulh_low_level_controller
{

class AnkleDynamicsQPROS : public rclcpp::Node, public AnkleDynamicsQP
{
public:
  AnkleDynamicsQPROS(
    const std::string & g1_urdf_path,
    const std::string & ulh01_urdf_path);
  AnkleDynamicsQPROS(
    const std::string & g1_urdf_path,
    const std::string & ulh01_urdf_path,
    const AnkleDynamicsQP::Config & config);

private:
  struct JointIndex
  {
    int idx_q{};
    int nq{};
    int idx_v{};
    int nv{};
  };

  using JointIndexMap = std::unordered_map<std::string, JointIndex>;
  using JointState = sensor_msgs::msg::JointState;
  using Odometry = nav_msgs::msg::Odometry;
  using TwistStamped = geometry_msgs::msg::TwistStamped;
  using CentroidalState = std_msgs::msg::Float64MultiArray;
  using LabeledDynamicsSolution = diagnostic_msgs::msg::DiagnosticArray;
  using CentroidalMarkerArray = visualization_msgs::msg::MarkerArray;

  struct CentroidalInfo
  {
    Eigen::Vector3d radii{Eigen::Vector3d::Zero()};
    Eigen::Vector3d com{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  };

  static JointIndexMap makeJointIndexMap(const pinocchio::Model & model);
  static bool applyJointState(
    const pinocchio::Model & model,
    const JointIndexMap & joint_index,
    const JointState & message,
    Eigen::VectorXd & q,
    Eigen::VectorXd & v);
  static bool applyBaseOdometry(
    const Odometry & message,
    Eigen::VectorXd & q,
    Eigen::VectorXd & v);
  static CentroidalInfo centroidalInfo(
    const pinocchio::Model & model,
    const pinocchio::Data & data);
  static CentroidalState centroidalStateMessage(const CentroidalInfo & info);
  static CentroidalState dynamicsSolutionMessage(const AnkleDynamicsQP::Result & result);
  static LabeledDynamicsSolution labeledDynamicsSolutionMessage(
    const AnkleDynamicsQP::Result & result,
    const builtin_interfaces::msg::Time & stamp);
  CentroidalMarkerArray centroidalMarkerMessage(
    const CentroidalInfo & info,
    const std::string & marker_namespace,
    const builtin_interfaces::msg::Time & stamp);

  void handleG1JointState(const JointState::SharedPtr message);
  void handleLeftUlh01JointState(const JointState::SharedPtr message);
  void handleRightUlh01JointState(const JointState::SharedPtr message);
  void handleG1BaseOdometry(const Odometry::SharedPtr message);
  void handleLeftUlh01BaseOdometry(const Odometry::SharedPtr message);
  void handleRightUlh01BaseOdometry(const Odometry::SharedPtr message);
  void handleDesiredBaseVelocity(const TwistStamped::SharedPtr message);
  void updateG1StateFromBuffers();
  void updateLeftUlh01StateFromBuffers();
  void updateRightUlh01StateFromBuffers();
  void solveAndPublishAnkleRollTorque();
  void publishCentroidalStates();

  JointIndexMap g1_joint_index_;
  JointIndexMap left_ulh01_joint_index_;
  JointIndexMap right_ulh01_joint_index_;
  Eigen::VectorXd g1_q_;
  Eigen::VectorXd g1_v_;
  Eigen::VectorXd left_ulh01_q_;
  Eigen::VectorXd left_ulh01_v_;
  Eigen::VectorXd right_ulh01_q_;
  Eigen::VectorXd right_ulh01_v_;
  std::string centroidal_frame_id_;
  builtin_interfaces::msg::Time latest_g1_stamp_;
  builtin_interfaces::msg::Time latest_left_ulh01_stamp_;
  builtin_interfaces::msg::Time latest_right_ulh01_stamp_;
  bool latest_g1_stamp_valid_{false};
  bool latest_left_ulh01_stamp_valid_{false};
  bool latest_right_ulh01_stamp_valid_{false};
  std::atomic_bool has_g1_state_{false};
  std::atomic_bool has_left_ulh01_state_{false};
  std::atomic_bool has_right_ulh01_state_{false};
  Eigen::Vector3d desired_base_velocity_world_aligned_{Eigen::Vector3d::Zero()};

  std::mutex state_mutex_;
  std::mutex command_mutex_;
  rclcpp::Subscription<JointState>::SharedPtr g1_state_sub_;
  rclcpp::Subscription<JointState>::SharedPtr left_ulh01_state_sub_;
  rclcpp::Subscription<JointState>::SharedPtr right_ulh01_state_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr g1_base_odom_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr left_ulh01_base_odom_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr right_ulh01_base_odom_sub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr desired_base_velocity_sub_;
  rclcpp::Publisher<JointState>::SharedPtr ankle_roll_torque_pub_;
  rclcpp::Publisher<CentroidalState>::SharedPtr dynamics_solution_pub_;
  rclcpp::Publisher<LabeledDynamicsSolution>::SharedPtr labeled_dynamics_solution_pub_;
  rclcpp::Publisher<CentroidalState>::SharedPtr g1_centroidal_pub_;
  rclcpp::Publisher<CentroidalState>::SharedPtr left_ulh01_centroidal_pub_;
  rclcpp::Publisher<CentroidalState>::SharedPtr right_ulh01_centroidal_pub_;
  rclcpp::Publisher<CentroidalMarkerArray>::SharedPtr g1_centroidal_marker_pub_;
  rclcpp::Publisher<CentroidalMarkerArray>::SharedPtr left_ulh01_centroidal_marker_pub_;
  rclcpp::Publisher<CentroidalMarkerArray>::SharedPtr right_ulh01_centroidal_marker_pub_;
  rclcpp::TimerBase::SharedPtr dynamics_qp_timer_;
  rclcpp::TimerBase::SharedPtr centroidal_publish_timer_;
};

}  // namespace ulh_low_level_controller
