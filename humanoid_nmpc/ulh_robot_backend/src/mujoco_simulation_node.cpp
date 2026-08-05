#include <mujoco/mujoco.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#ifdef ULH_ENABLE_MUJOCO_GLFW_VIEWER
#include <GLFW/glfw3.h>
#endif

namespace
{

using JointState = sensor_msgs::msg::JointState;

struct MjModelDeleter
{
  void operator()(mjModel * model) const
  {
    mj_deleteModel(model);
  }
};

struct MjDataDeleter
{
  void operator()(mjData * data) const
  {
    mj_deleteData(data);
  }
};

using MjModelPtr = std::unique_ptr<mjModel, MjModelDeleter>;
using MjDataPtr = std::unique_ptr<mjData, MjDataDeleter>;
using SteadyClock = std::chrono::steady_clock;

struct JointHandle
{
  std::string name;
  int qpos_address{};
  int dof_address{};
};

struct FreeBaseHandle
{
  int body_id{-1};
  int joint_id{-1};
  int qpos_address{-1};
  int dof_address{-1};
};

struct BodyOdometryPublisher
{
  int body_id{-1};
  std::string child_frame_id;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher;
};

std::chrono::nanoseconds periodFromRate(const double rate_hz)
{
  if (rate_hz <= 0.0) {
    throw std::invalid_argument("rate must be positive");
  }

  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / rate_hz));
}

#ifdef ULH_ENABLE_MUJOCO_GLFW_VIEWER
struct MjSceneDeleter
{
  void operator()(mjvScene * scene) const
  {
    if (scene != nullptr) {
      mjv_freeScene(scene);
      delete scene;
    }
  }
};

struct MjrContextDeleter
{
  void operator()(mjrContext * context) const
  {
    if (context != nullptr) {
      mjr_freeContext(context);
      delete context;
    }
  }
};

using MjScenePtr = std::unique_ptr<mjvScene, MjSceneDeleter>;
using MjrContextPtr = std::unique_ptr<mjrContext, MjrContextDeleter>;
#endif

}  // namespace

class MujocoSimulationNode : public rclcpp::Node
{
public:
  MujocoSimulationNode()
  : Node("mujoco_simulation_node")
  {
    const auto model_path = resolveModelPath();
    loadModel(model_path);
    discoverFreeBase();
    if (declare_parameter<bool>("spawn_wheels_on_ground", true)) {
      spawnWheelsOnGround(declare_parameter<double>("wheel_ground_clearance", 0.001));
    }
    discoverJoints();

    command_effort_by_dof_.assign(static_cast<std::size_t>(model_->nv), 0.0);
    commanded_by_dof_.assign(static_cast<std::size_t>(model_->nv), false);
    last_command_wall_time_by_dof_.assign(
      static_cast<std::size_t>(model_->nv), SteadyClock::now());

    joint_state_pub_ = create_publisher<JointState>(
      declare_parameter<std::string>("joint_states_topic", "joint_states"), 10);
    left_ulh01_joint_state_pub_ = create_publisher<JointState>(
      declare_parameter<std::string>("left_ulh01_joint_states_topic", "left_ulh01_joint_states"), 10);
    right_ulh01_joint_state_pub_ = create_publisher<JointState>(
      declare_parameter<std::string>("right_ulh01_joint_states_topic", "right_ulh01_joint_states"), 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      declare_parameter<std::string>("odom_topic", "odom"), 10);
    clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    torque_sub_ = create_subscription<JointState>(
      declare_parameter<std::string>("joint_torque_topic", "joint_torques"), 10,
      [this](JointState::SharedPtr msg) { handleTorqueCommand(*msg); });

    const auto simulation_rate_hz = declare_parameter<double>("simulation_rate_hz", 1000.0);
    const auto publish_rate_hz = declare_parameter<double>("publish_rate_hz", 500.0);
    command_timeout_ = declare_parameter<double>("command_timeout_s", 0.25);
    max_substeps_per_update_ = declare_parameter<int>("max_substeps_per_update", 5);
    wait_for_first_torque_command_ =
      declare_parameter<bool>("wait_for_first_torque_command", true);
    const auto enable_viewer = declare_parameter<bool>("enable_viewer", false);
    const auto viewer_rate_hz = declare_parameter<double>("viewer_rate_hz", 60.0);
    publish_clock_ = declare_parameter<bool>("publish_clock", false);
    world_frame_id_ = declare_parameter<std::string>("world_frame_id", "world");
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "pelvis");
    addBodyOdometryPublisher(
      declare_parameter<std::string>("left_ulh01_odom_topic", "left_ulh01_odom"),
      declare_parameter<std::string>("left_ulh01_body_name", "left_ulh_attach_link"),
      declare_parameter<std::string>("left_ulh01_frame_id", "left_ulh_attach_link"));
    addBodyOdometryPublisher(
      declare_parameter<std::string>("right_ulh01_odom_topic", "right_ulh01_odom"),
      declare_parameter<std::string>("right_ulh01_body_name", "right_ulh_attach_link"),
      declare_parameter<std::string>("right_ulh01_frame_id", "right_ulh_attach_link"));

    if (simulation_rate_hz <= 0.0 || publish_rate_hz <= 0.0) {
      throw std::runtime_error("simulation_rate_hz and publish_rate_hz must be positive");
    }
    if (max_substeps_per_update_ <= 0) {
      throw std::runtime_error("max_substeps_per_update must be positive");
    }

    model_->opt.timestep = 1.0 / simulation_rate_hz;
    last_simulation_wall_time_ = SteadyClock::now();

    simulation_timer_ = create_wall_timer(
      periodFromRate(simulation_rate_hz), [this]() { stepSimulation(); });
    publish_timer_ = create_wall_timer(
      periodFromRate(publish_rate_hz), [this]() { publishJointStates(); });
    publishJointStates();

    if (enable_viewer) {
      startViewer(viewer_rate_hz);
    }

    RCLCPP_INFO(
      get_logger(), "Loaded MuJoCo model with %zu controlled joints from %s",
      joints_.size(), model_path.c_str());
  }

  ~MujocoSimulationNode() override
  {
    stopViewer();
  }

private:
  std::string resolveModelPath()
  {
    const auto explicit_path = declare_parameter<std::string>("model_path", "");
    if (!explicit_path.empty()) {
      return explicit_path;
    }

    const auto package_name =
      declare_parameter<std::string>("model_package", "wheel_g1_description");
    const auto relative_path =
      declare_parameter<std::string>("model_relative_path", "mujoco/wheel_g1.xml");

    return (std::filesystem::path(
      ament_index_cpp::get_package_share_directory(package_name)) / relative_path).string();
  }

  void loadModel(const std::string & model_path)
  {
    char error[1024] = {};
    model_.reset(mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error)));
    if (!model_) {
      throw std::runtime_error("Failed to load MuJoCo XML '" + model_path + "': " + error);
    }

    data_.reset(mj_makeData(model_.get()));
    if (!data_) {
      throw std::runtime_error("Failed to allocate MuJoCo data");
    }

    mj_resetData(model_.get(), data_.get());
    mj_forward(model_.get(), data_.get());
  }

  void discoverFreeBase()
  {
    const auto base_body_name = declare_parameter<std::string>("base_body_name", "pelvis");
    const auto floating_joint_name =
      declare_parameter<std::string>("floating_joint_name", "floating_base_joint");
    const int body_id = mj_name2id(model_.get(), mjOBJ_BODY, base_body_name.c_str());
    const int joint_id = mj_name2id(model_.get(), mjOBJ_JOINT, floating_joint_name.c_str());
    if (body_id < 0 || joint_id < 0 || model_->jnt_type[joint_id] != mjJNT_FREE) {
      RCLCPP_WARN(
        get_logger(), "MuJoCo model has no free base %s/%s; odometry publishing disabled",
        base_body_name.c_str(), floating_joint_name.c_str());
      return;
    }
    free_base_ = {
      body_id, joint_id, model_->jnt_qposadr[joint_id], model_->jnt_dofadr[joint_id]};
  }

  void discoverJoints()
  {
    joints_.clear();
    joint_index_by_name_.clear();

    for (int joint_id = 0; joint_id < model_->njnt; ++joint_id) {
      const auto joint_type = model_->jnt_type[joint_id];
      if (joint_type != mjJNT_HINGE && joint_type != mjJNT_SLIDE) {
        continue;
      }

      const char * name = mj_id2name(model_.get(), mjOBJ_JOINT, joint_id);
      if (name == nullptr || std::string(name).empty()) {
        continue;
      }

      const auto joint_index = joints_.size();
      joints_.push_back(
        JointHandle{name, model_->jnt_qposadr[joint_id], model_->jnt_dofadr[joint_id]});
      joint_index_by_name_.emplace(joints_.back().name, joint_index);
    }

    if (joints_.empty()) {
      throw std::runtime_error("MuJoCo model has no named hinge or slide joints");
    }
  }

  void handleTorqueCommand(const JointState & msg)
  {
    if (msg.effort.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring joint torque command without effort values");
      return;
    }

    std::lock_guard<std::mutex> lock(command_mutex_);
    const auto wall_now = SteadyClock::now();

    if (msg.name.empty()) {
      if (msg.effort.size() != joints_.size()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Unnamed torque command has %zu efforts, expected %zu",
          msg.effort.size(), joints_.size());
      }

      const auto count = std::min(msg.effort.size(), joints_.size());
      for (std::size_t i = 0; i < count; ++i) {
        const auto dof = static_cast<std::size_t>(joints_[i].dof_address);
        command_effort_by_dof_[dof] = msg.effort[i];
        commanded_by_dof_[dof] = true;
        last_command_wall_time_by_dof_[dof] = wall_now;
      }
    } else {
      const auto count = std::min(msg.name.size(), msg.effort.size());
      for (std::size_t i = 0; i < count; ++i) {
        const auto joint = joint_index_by_name_.find(msg.name[i]);
        if (joint == joint_index_by_name_.end()) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring torque for unknown joint '%s'", msg.name[i].c_str());
          continue;
        }

        const auto dof = static_cast<std::size_t>(joints_[joint->second].dof_address);
        command_effort_by_dof_[dof] = msg.effort[i];
        commanded_by_dof_[dof] = true;
        last_command_wall_time_by_dof_[dof] = wall_now;
      }

      if (msg.effort.size() < msg.name.size()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Joint torque command has fewer effort values than names");
      }
    }

    have_received_torque_command_ = true;
  }

  void stepSimulation()
  {
    const auto wall_now = SteadyClock::now();
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (wait_for_first_torque_command_ && !have_received_torque_command_) {
        last_simulation_wall_time_ = wall_now;
        wall_time_remainder_s_ = 0.0;
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Waiting for first torque command before stepping MuJoCo; publishing default state");
        return;
      }
    }

    const std::chrono::duration<double> elapsed = wall_now - last_simulation_wall_time_;
    last_simulation_wall_time_ = wall_now;
    wall_time_remainder_s_ += elapsed.count();
    const double timestep_s = model_->opt.timestep;
    const double max_catchup_s = timestep_s * static_cast<double>(max_substeps_per_update_);
    wall_time_remainder_s_ = std::min(wall_time_remainder_s_, max_catchup_s);

    const int substeps = std::min(
      static_cast<int>(wall_time_remainder_s_ / timestep_s), max_substeps_per_update_);
    if (substeps <= 0) {
      return;
    }
    wall_time_remainder_s_ -= static_cast<double>(substeps) * timestep_s;

    std::vector<double> effort_by_dof;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      effort_by_dof = command_effort_by_dof_;

      if (command_timeout_ > 0.0) {
        for (std::size_t dof = 0; dof < command_effort_by_dof_.size(); ++dof) {
          if (!commanded_by_dof_[dof]) {
            continue;
          }

          const std::chrono::duration<double> command_age =
            wall_now - last_command_wall_time_by_dof_[dof];
          if (command_age.count() > command_timeout_) {
            command_effort_by_dof_[dof] = 0.0;
            effort_by_dof[dof] = 0.0;
            commanded_by_dof_[dof] = false;
          }
        }
      }
    }

    std::lock_guard<std::mutex> data_lock(data_mutex_);
    for (int step = 0; step < substeps; ++step) {
      std::fill(data_->qfrc_applied, data_->qfrc_applied + model_->nv, 0.0);
      std::copy(effort_by_dof.begin(), effort_by_dof.end(), data_->qfrc_applied);
      mj_step(model_.get(), data_.get());
    }
  }

  void publishJointStates()
  {
    JointState msg;
    msg.name.reserve(joints_.size());
    msg.position.reserve(joints_.size());
    msg.velocity.reserve(joints_.size());
    msg.effort.reserve(joints_.size());

    nav_msgs::msg::Odometry odom;
    bool publish_odom = false;
    std::vector<nav_msgs::msg::Odometry> body_odoms;
    JointState left_ulh01_joint_state;
    JointState right_ulh01_joint_state;
    rclcpp::Time stamp;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      stamp = wallStamp();
      msg.header.stamp = stamp;
      left_ulh01_joint_state.header.stamp = stamp;
      right_ulh01_joint_state.header.stamp = stamp;
      for (const auto & joint : joints_) {
        msg.name.push_back(joint.name);
        msg.position.push_back(data_->qpos[joint.qpos_address]);
        msg.velocity.push_back(data_->qvel[joint.dof_address]);
        msg.effort.push_back(data_->qfrc_applied[joint.dof_address]);
      }
      fillUlh01JointStateLocked("left_", left_ulh01_joint_state);
      fillUlh01JointStateLocked("right_", right_ulh01_joint_state);
      publish_odom = fillOdometryLocked(stamp, odom);
      body_odoms.reserve(body_odom_publishers_.size());
      for (const auto & body_odom : body_odom_publishers_) {
        nav_msgs::msg::Odometry body_odom_msg;
        if (fillBodyOdometryLocked(
            body_odom.body_id, body_odom.child_frame_id, stamp, body_odom_msg))
        {
          body_odoms.push_back(std::move(body_odom_msg));
        }
      }
    }

    publishClock(stamp);
    joint_state_pub_->publish(std::move(msg));
    left_ulh01_joint_state_pub_->publish(std::move(left_ulh01_joint_state));
    right_ulh01_joint_state_pub_->publish(std::move(right_ulh01_joint_state));
    if (publish_odom) {
      odom_pub_->publish(std::move(odom));
      publishBaseTransform(odom);
    }
    for (std::size_t i = 0; i < body_odoms.size() && i < body_odom_publishers_.size(); ++i) {
      body_odom_publishers_[i].publisher->publish(std::move(body_odoms[i]));
    }
  }

  rclcpp::Time wallStamp()
  {
    return now();
  }

  void publishClock(const rclcpp::Time & stamp)
  {
    if (!publish_clock_) {
      return;
    }
    rosgraph_msgs::msg::Clock clock;
    clock.clock = stamp;
    clock_pub_->publish(clock);
  }

  bool fillOdometryLocked(const rclcpp::Time & stamp, nav_msgs::msg::Odometry & odom)
  {
    if (free_base_.body_id < 0) {
      return false;
    }

    odom.header.stamp = stamp;
    odom.header.frame_id = world_frame_id_;
    odom.child_frame_id = base_frame_id_;
    return fillBodyOdometryLocked(free_base_.body_id, base_frame_id_, stamp, odom);
  }

  void fillUlh01JointStateLocked(const std::string & prefix, JointState & message)
  {
    static const std::array<std::string, 4> joint_suffixes{
      "F_turn_joint", "F_wheel_joint", "R_turn_joint", "R_wheel_joint"};

    message.name.reserve(joint_suffixes.size());
    message.position.reserve(joint_suffixes.size());
    message.velocity.reserve(joint_suffixes.size());
    message.effort.reserve(joint_suffixes.size());
    for (const auto & suffix : joint_suffixes) {
      const auto joint = joint_index_by_name_.find(prefix + suffix);
      if (joint == joint_index_by_name_.end()) {
        continue;
      }
      const auto & handle = joints_[joint->second];
      message.name.push_back(suffix);
      message.position.push_back(data_->qpos[handle.qpos_address]);
      message.velocity.push_back(data_->qvel[handle.dof_address]);
      message.effort.push_back(data_->qfrc_applied[handle.dof_address]);
    }
  }

  bool fillBodyOdometryLocked(
    const int body_id,
    const std::string & child_frame_id,
    const rclcpp::Time & stamp,
    nav_msgs::msg::Odometry & odom)
  {
    if (body_id < 0) {
      return false;
    }

    odom.header.stamp = stamp;
    odom.header.frame_id = world_frame_id_;
    odom.child_frame_id = child_frame_id;

    const mjtNum * position = data_->xpos + 3 * body_id;
    const mjtNum * quaternion = data_->xquat + 4 * body_id;
    odom.pose.pose.position.x = position[0];
    odom.pose.pose.position.y = position[1];
    odom.pose.pose.position.z = position[2];
    odom.pose.pose.orientation.w = quaternion[0];
    odom.pose.pose.orientation.x = quaternion[1];
    odom.pose.pose.orientation.y = quaternion[2];
    odom.pose.pose.orientation.z = quaternion[3];

    std::array<mjtNum, 6> world_aligned_velocity{};
    mj_objectVelocity(model_.get(), data_.get(), mjOBJ_BODY, body_id, world_aligned_velocity.data(), 0);
    odom.twist.twist.angular.x = world_aligned_velocity[0];
    odom.twist.twist.angular.y = world_aligned_velocity[1];
    odom.twist.twist.angular.z = world_aligned_velocity[2];
    odom.twist.twist.linear.x = world_aligned_velocity[3];
    odom.twist.twist.linear.y = world_aligned_velocity[4];
    odom.twist.twist.linear.z = world_aligned_velocity[5];
    return true;
  }

  void addBodyOdometryPublisher(
    const std::string & topic,
    const std::string & body_name,
    const std::string & child_frame_id)
  {
    const int body_id = mj_name2id(model_.get(), mjOBJ_BODY, body_name.c_str());
    if (body_id < 0) {
      RCLCPP_WARN(
        get_logger(), "Cannot publish %s: MuJoCo body '%s' was not found",
        topic.c_str(), body_name.c_str());
      return;
    }
    body_odom_publishers_.push_back(
      BodyOdometryPublisher{
        body_id,
        child_frame_id,
        create_publisher<nav_msgs::msg::Odometry>(topic, 10)});
  }

  void publishBaseTransform(const nav_msgs::msg::Odometry & odom)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = odom.child_frame_id;
    transform.transform.translation.x = odom.pose.pose.position.x;
    transform.transform.translation.y = odom.pose.pose.position.y;
    transform.transform.translation.z = odom.pose.pose.position.z;
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }

  bool wheelsTouchGround(
    const double height,
    const int ground_id,
    const std::vector<int> & wheel_body_ids)
  {
    std::copy(model_->qpos0, model_->qpos0 + model_->nq, data_->qpos);
    std::fill(data_->qvel, data_->qvel + model_->nv, 0.0);
    data_->qpos[free_base_.qpos_address + 2] = height;
    mj_forward(model_.get(), data_.get());
    for (int contact_id = 0; contact_id < data_->ncon; ++contact_id) {
      const mjContact & contact = data_->contact[contact_id];
      int other_geom = -1;
      if (contact.geom1 == ground_id) {
        other_geom = contact.geom2;
      } else if (contact.geom2 == ground_id) {
        other_geom = contact.geom1;
      } else {
        continue;
      }
      const int body_id = model_->geom_bodyid[other_geom];
      if (std::find(wheel_body_ids.begin(), wheel_body_ids.end(), body_id) !=
        wheel_body_ids.end())
      {
        return true;
      }
    }
    return false;
  }

  void spawnWheelsOnGround(const double clearance)
  {
    if (free_base_.qpos_address < 0 || clearance < 0.0) {
      return;
    }

    const int ground_id = mj_name2id(model_.get(), mjOBJ_GEOM, "ground");
    const std::vector<std::string> wheel_body_names{
      "left_F_wheel_link", "left_R_wheel_link", "right_F_wheel_link", "right_R_wheel_link"};
    std::vector<int> wheel_body_ids;
    for (const auto & name : wheel_body_names) {
      const int body_id = mj_name2id(model_.get(), mjOBJ_BODY, name.c_str());
      if (body_id >= 0) {
        wheel_body_ids.push_back(body_id);
      }
    }
    if (ground_id < 0 || wheel_body_ids.size() != wheel_body_names.size()) {
      RCLCPP_WARN(get_logger(), "Cannot ground spawn: missing ground geom or wheel bodies");
      return;
    }

    double no_contact_height = 2.0;
    if (wheelsTouchGround(no_contact_height, ground_id, wheel_body_ids)) {
      RCLCPP_WARN(get_logger(), "Cannot ground spawn: wheels touch at search upper bound");
      mj_resetData(model_.get(), data_.get());
      mj_forward(model_.get(), data_.get());
      return;
    }

    double contact_height = no_contact_height;
    while (contact_height > -2.0 &&
      !wheelsTouchGround(contact_height, ground_id, wheel_body_ids))
    {
      no_contact_height = contact_height;
      contact_height -= 0.01;
    }
    if (contact_height <= -2.0 &&
      !wheelsTouchGround(contact_height, ground_id, wheel_body_ids))
    {
      RCLCPP_WARN(get_logger(), "Cannot ground spawn: no wheel-ground contact height found");
      mj_resetData(model_.get(), data_.get());
      mj_forward(model_.get(), data_.get());
      return;
    }

    for (int iteration = 0; iteration < 30; ++iteration) {
      const double midpoint = 0.5 * (no_contact_height + contact_height);
      if (wheelsTouchGround(midpoint, ground_id, wheel_body_ids)) {
        contact_height = midpoint;
      } else {
        no_contact_height = midpoint;
      }
    }

    std::copy(model_->qpos0, model_->qpos0 + model_->nq, data_->qpos);
    std::fill(data_->qvel, data_->qvel + model_->nv, 0.0);
    data_->qpos[free_base_.qpos_address + 2] = no_contact_height + clearance;
    mj_forward(model_.get(), data_.get());
    RCLCPP_INFO(
      get_logger(), "Grounded wheeled G1 spawn: z=%.6f m, clearance=%.4f m",
      data_->qpos[free_base_.qpos_address + 2], clearance);
  }

  void startViewer(const double viewer_rate_hz)
  {
#ifdef ULH_ENABLE_MUJOCO_GLFW_VIEWER
    if (viewer_rate_hz <= 0.0) {
      throw std::runtime_error("viewer_rate_hz must be positive");
    }

    if (!glfwInit()) {
      RCLCPP_WARN(get_logger(), "Could not initialize GLFW; MuJoCo viewer is disabled");
      return;
    }

    window_ = glfwCreateWindow(1280, 900, "ULH MuJoCo Simulation", nullptr, nullptr);
    if (window_ == nullptr) {
      glfwTerminate();
      RCLCPP_WARN(get_logger(), "Could not create GLFW window; MuJoCo viewer is disabled");
      return;
    }

    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);
    glfwSetWindowUserPointer(window_, this);

    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&visual_options_);

    scene_.reset(new mjvScene());
    context_.reset(new mjrContext());
    mjv_defaultScene(scene_.get());
    mjr_defaultContext(context_.get());
    mjv_makeScene(model_.get(), scene_.get(), 2000);
    mjr_makeContext(model_.get(), context_.get(), mjFONTSCALE_150);

    glfwSetKeyCallback(window_, &MujocoSimulationNode::handleKey);
    glfwSetCursorPosCallback(window_, &MujocoSimulationNode::handleMouseMove);
    glfwSetMouseButtonCallback(window_, &MujocoSimulationNode::handleMouseButton);
    glfwSetScrollCallback(window_, &MujocoSimulationNode::handleScroll);

    viewer_timer_ = create_wall_timer(
      periodFromRate(viewer_rate_hz), [this]() { renderViewerFrame(); });

    RCLCPP_INFO(get_logger(), "MuJoCo viewer enabled");
#else
    (void)viewer_rate_hz;
    RCLCPP_WARN(
      get_logger(),
      "enable_viewer is true, but this package was built without GLFW; install GLFW development "
      "files and rebuild to enable the MuJoCo viewer");
#endif
  }

  void stopViewer()
  {
#ifdef ULH_ENABLE_MUJOCO_GLFW_VIEWER
    viewer_timer_.reset();
    context_.reset();
    scene_.reset();

    if (window_ != nullptr) {
      glfwDestroyWindow(window_);
      window_ = nullptr;
      glfwTerminate();
    }
#endif
  }

#ifdef ULH_ENABLE_MUJOCO_GLFW_VIEWER
  void resetSimulation()
  {
    if (publish_clock_) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring viewer reset while /clock publishing is enabled; restart the simulation node to "
        "reset ROS simulation time");
      return;
    }

    {
      std::lock_guard<std::mutex> command_lock(command_mutex_);
      std::fill(command_effort_by_dof_.begin(), command_effort_by_dof_.end(), 0.0);
      std::fill(commanded_by_dof_.begin(), commanded_by_dof_.end(), false);
    }

    std::lock_guard<std::mutex> data_lock(data_mutex_);
    mj_resetData(model_.get(), data_.get());
    mj_forward(model_.get(), data_.get());
    last_simulation_wall_time_ = SteadyClock::now();
    wall_time_remainder_s_ = 0.0;
  }

  void renderViewerFrame()
  {
    if (window_ == nullptr) {
      return;
    }

    if (glfwWindowShouldClose(window_)) {
      RCLCPP_INFO(get_logger(), "MuJoCo viewer window closed");
      stopViewer();
      return;
    }

    glfwMakeContextCurrent(window_);

    mjrRect viewport{0, 0, 0, 0};
    glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);

    {
      std::lock_guard<std::mutex> data_lock(data_mutex_);
      mjv_updateScene(
        model_.get(), data_.get(), &visual_options_, nullptr, &camera_, mjCAT_ALL, scene_.get());
      mjr_render(viewport, scene_.get(), context_.get());
    }

    glfwSwapBuffers(window_);
    glfwPollEvents();
  }

  static MujocoSimulationNode * getNode(GLFWwindow * window)
  {
    return static_cast<MujocoSimulationNode *>(glfwGetWindowUserPointer(window));
  }

  static void handleKey(GLFWwindow * window, int key, int, int action, int)
  {
    if (action == GLFW_PRESS && key == GLFW_KEY_BACKSPACE) {
      if (auto * node = getNode(window)) {
        node->resetSimulation();
      }
    }
  }

  static void handleMouseButton(GLFWwindow * window, int, int, int)
  {
    if (auto * node = getNode(window)) {
      node->mouse_buttons_[0] = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
      node->mouse_buttons_[1] = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
      node->mouse_buttons_[2] = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
      glfwGetCursorPos(window, &node->last_mouse_x_, &node->last_mouse_y_);
    }
  }

  static void handleMouseMove(GLFWwindow * window, double xpos, double ypos)
  {
    auto * node = getNode(window);
    if (node == nullptr) {
      return;
    }

    if (!node->mouse_buttons_[0] && !node->mouse_buttons_[1] && !node->mouse_buttons_[2]) {
      return;
    }

    const double dx = xpos - node->last_mouse_x_;
    const double dy = ypos - node->last_mouse_y_;
    node->last_mouse_x_ = xpos;
    node->last_mouse_y_ = ypos;

    int width = 0;
    int height = 0;
    glfwGetWindowSize(window, &width, &height);
    if (height <= 0) {
      return;
    }

    const bool shift_pressed =
      glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
      glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;

    mjtMouse action = mjMOUSE_ZOOM;
    if (node->mouse_buttons_[2]) {
      action = shift_pressed ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    } else if (node->mouse_buttons_[0]) {
      action = shift_pressed ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    }

    mjv_moveCamera(
      node->model_.get(), action, dx / static_cast<double>(height),
      dy / static_cast<double>(height), node->scene_.get(), &node->camera_);
  }

  static void handleScroll(GLFWwindow * window, double, double yoffset)
  {
    if (auto * node = getNode(window)) {
      mjv_moveCamera(
        node->model_.get(), mjMOUSE_ZOOM, 0.0, -0.05 * yoffset, node->scene_.get(),
        &node->camera_);
    }
  }
#endif

  MjModelPtr model_;
  MjDataPtr data_;
  FreeBaseHandle free_base_;

  std::vector<JointHandle> joints_;
  std::unordered_map<std::string, std::size_t> joint_index_by_name_;

  std::mutex command_mutex_;
  std::vector<double> command_effort_by_dof_;
  std::vector<bool> commanded_by_dof_;
  std::vector<SteadyClock::time_point> last_command_wall_time_by_dof_;
  bool have_received_torque_command_{false};
  bool wait_for_first_torque_command_{true};
  double command_timeout_{0.25};
  int max_substeps_per_update_{5};
  SteadyClock::time_point last_simulation_wall_time_;
  double wall_time_remainder_s_{0.0};
  std::mutex data_mutex_;

  rclcpp::Subscription<JointState>::SharedPtr torque_sub_;
  rclcpp::Publisher<JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<JointState>::SharedPtr left_ulh01_joint_state_pub_;
  rclcpp::Publisher<JointState>::SharedPtr right_ulh01_joint_state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::vector<BodyOdometryPublisher> body_odom_publishers_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr simulation_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr viewer_timer_;
  bool publish_clock_{false};
  std::string world_frame_id_{"world"};
  std::string base_frame_id_{"pelvis"};

#ifdef ULH_ENABLE_MUJOCO_GLFW_VIEWER
  GLFWwindow * window_{nullptr};
  mjvCamera camera_{};
  mjvOption visual_options_{};
  MjScenePtr scene_;
  MjrContextPtr context_;
  std::array<bool, 3> mouse_buttons_{false, false, false};
  double last_mouse_x_{0.0};
  double last_mouse_y_{0.0};
#endif
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<MujocoSimulationNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("mujoco_simulation_node"), "%s", error.what());
  }

  rclcpp::shutdown();
  return 0;
}
