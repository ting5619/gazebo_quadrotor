#include "quad_hardware/gazebo_quad_hardware.hpp"
#include <pluginlib/class_list_macros.hpp>

namespace quad_hardware
{

hardware_interface::CallbackReturn GazeboQuadHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  node_ = std::make_shared<rclcpp::Node>(
    "gazebo_quad_hardware",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));

  wrench_pub_ = node_->create_publisher<geometry_msgs::msg::Wrench>("/model/quadrotor/wrench", 10);

  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    "/quad/imu", 10, std::bind(&GazeboQuadHardware::imuCallback, this, std::placeholders::_1));

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/quad/odom", 10, std::bind(&GazeboQuadHardware::odomCallback, this, std::placeholders::_1));

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> GazeboQuadHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> si;
  const std::string j = info_.joints[0].name;

  si.emplace_back(j, "position.x", &pos_[0]);
  si.emplace_back(j, "position.y", &pos_[1]);
  si.emplace_back(j, "position.z", &pos_[2]);

  si.emplace_back(j, "orientation.x", &ori_[0]);
  si.emplace_back(j, "orientation.y", &ori_[1]);
  si.emplace_back(j, "orientation.z", &ori_[2]);
  si.emplace_back(j, "orientation.w", &ori_[3]);

  si.emplace_back(j, "velocity.linear.x", &vlin_[0]);
  si.emplace_back(j, "velocity.linear.y", &vlin_[1]);
  si.emplace_back(j, "velocity.linear.z", &vlin_[2]);

  si.emplace_back(j, "velocity.angular.x", &vang_[0]);
  si.emplace_back(j, "velocity.angular.y", &vang_[1]);
  si.emplace_back(j, "velocity.angular.z", &vang_[2]);

  return si;
}

std::vector<hardware_interface::CommandInterface> GazeboQuadHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> ci;
  const std::string j = info_.joints[0].name;

  ci.emplace_back(j, "force.x", &force_[0]);
  ci.emplace_back(j, "force.y", &force_[1]);
  ci.emplace_back(j, "force.z", &force_[2]);

  ci.emplace_back(j, "torque.x", &torque_[0]);
  ci.emplace_back(j, "torque.y", &torque_[1]);
  ci.emplace_back(j, "torque.z", &torque_[2]);

  return ci;
}

hardware_interface::CallbackReturn GazeboQuadHardware::on_activate(const rclcpp_lifecycle::State &)
{
  startSpin();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn GazeboQuadHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  stopSpin();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type GazeboQuadHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type GazeboQuadHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  geometry_msgs::msg::Wrench msg;
  msg.force.x = force_[0];
  msg.force.y = force_[1];
  msg.force.z = force_[2];
  msg.torque.x = torque_[0];
  msg.torque.y = torque_[1];
  msg.torque.z = torque_[2];
  wrench_pub_->publish(msg);
  return hardware_interface::return_type::OK;
}

void GazeboQuadHardware::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  ori_[0] = msg->orientation.x;
  ori_[1] = msg->orientation.y;
  ori_[2] = msg->orientation.z;
  ori_[3] = msg->orientation.w;

  vang_[0] = msg->angular_velocity.x;
  vang_[1] = msg->angular_velocity.y;
  vang_[2] = msg->angular_velocity.z;
}

void GazeboQuadHardware::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  pos_[0] = msg->pose.pose.position.x;
  pos_[1] = msg->pose.pose.position.y;
  pos_[2] = msg->pose.pose.position.z;

  vlin_[0] = msg->twist.twist.linear.x;
  vlin_[1] = msg->twist.twist.linear.y;
  vlin_[2] = msg->twist.twist.linear.z;
}

void GazeboQuadHardware::startSpin()
{
  if (running_.exchange(true)) return;
  exec_.add_node(node_);
  spin_thread_ = std::thread([this](){
    while (rclcpp::ok() && running_.load()) {
      exec_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
}

void GazeboQuadHardware::stopSpin()
{
  if (!running_.exchange(false)) return;
  if (spin_thread_.joinable()) spin_thread_.join();
  exec_.remove_node(node_);
}

} // namespace quad_hardware

PLUGINLIB_EXPORT_CLASS(quad_hardware::GazeboQuadHardware, hardware_interface::SystemInterface)