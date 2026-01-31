#include "quad_controller/adrc_controller.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <cmath>

namespace quad_controller
{

static xyz make_xyz(float x,float y,float z){ xyz v{x,y,z}; return v; }

// Function to rotate a vector by a quaternion
static xyz quat_rot_vec(Quaternion q, xyz v) {
    Quaternion v_quat = {0, v.x, v.y, v.z};
    Quaternion q_conj_val = quat_conj(q);
    Quaternion temp = quat_mul(q, v_quat);
    Quaternion res_quat = quat_mul(temp, q_conj_val);
    return make_xyz(res_quat.x, res_quat.y, res_quat.z);
}

float AdrcController::clampf(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

controller_interface::CallbackReturn AdrcController::on_init()
{
  auto & n = *get_node();

  n.declare_parameter("mass", mass_);
  n.declare_parameter("gravity", g_);

  n.declare_parameter("target.position", std::vector<double>({0.0,0.0,1.0}));
  n.declare_parameter("target.yaw", (double)target_yaw_);

  n.declare_parameter("loops.pos_dt", (double)pos_dt_);
  n.declare_parameter("loops.vel_dt", (double)vel_dt_);
  n.declare_parameter("loops.att_dt", (double)att_dt_);

  n.declare_parameter("thrust.t_min", (double)t_min_);
  n.declare_parameter("thrust.t_max", (double)t_max_);
  n.declare_parameter("thrust.tdot_max", (double)tdot_max_);

  // TD params
  n.declare_parameter("td.pos_r", std::vector<double>({5,5,8}));
  n.declare_parameter("td.pos_h", std::vector<double>({0.05,0.05,0.05}));
  n.declare_parameter("td.vel_r", std::vector<double>({10,10,12}));
  n.declare_parameter("td.vel_h", std::vector<double>({0.02,0.02,0.02}));
  n.declare_parameter("td.att_r", std::vector<double>({15,15,10}));
  n.declare_parameter("td.att_h", std::vector<double>({0.005,0.005,0.005}));

  // ESO params
  n.declare_parameter("eso.pos_beat1", std::vector<double>({30,30,50}));
  n.declare_parameter("eso.pos_beat2", std::vector<double>({300,300,500}));
  n.declare_parameter("eso.pos_beat3", std::vector<double>({1000,1000,2000}));

  n.declare_parameter("eso.vel_beat1", std::vector<double>({50,50,80}));
  n.declare_parameter("eso.vel_beat2", std::vector<double>({500,500,800}));
  n.declare_parameter("eso.vel_beat3", std::vector<double>({2000,2000,3000}));

  n.declare_parameter("eso.att_beat1", std::vector<double>({50,50,40}));
  n.declare_parameter("eso.att_beat2", std::vector<double>({500,500,400}));
  n.declare_parameter("eso.att_beat3", std::vector<double>({1000,1000,800}));

  n.declare_parameter("b0.pos", std::vector<double>({1,1,1}));
  n.declare_parameter("b0.vel", std::vector<double>({1,1,1}));
  n.declare_parameter("b0.att", std::vector<double>({1,1,1}));

  // ctrl gains
  n.declare_parameter("ctrl.pos_k1", std::vector<double>({2,2,3}));
  n.declare_parameter("ctrl.pos_k2", std::vector<double>({0.6,0.6,0.8}));
  n.declare_parameter("ctrl.pos_omin", -4.0);
  n.declare_parameter("ctrl.pos_omax", 4.0);

  n.declare_parameter("ctrl.vel_k1", std::vector<double>({3,3,4}));
  n.declare_parameter("ctrl.vel_k2", std::vector<double>({0.8,0.8,1.2}));
  n.declare_parameter("ctrl.vel_omin", -10.0);
  n.declare_parameter("ctrl.vel_omax", 10.0);

  n.declare_parameter("att_pd.kp", std::vector<double>({5,5,3}));
  n.declare_parameter("att_pd.kd", std::vector<double>({0.3,0.3,0.2}));
  n.declare_parameter("att_pd.torque_max", std::vector<double>({0.5,0.5,0.5}));

  // ROS output for wrench forwarding (quad_bringup/wrench_smoke_test)
  n.declare_parameter("wrench_out.enable", publish_wrench_);
  n.declare_parameter("wrench_out.topic", wrench_topic_);
  n.declare_parameter("wrench_out.frame_id", wrench_frame_id_);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AdrcController::on_configure(const rclcpp_lifecycle::State&)
{
  auto & n = *get_node();

  n.get_parameter("mass", mass_);
  n.get_parameter("gravity", g_);

  std::vector<double> tp;
  n.get_parameter("target.position", tp);
  target_pos_ = make_xyz(tp[0], tp[1], tp[2]);
  n.get_parameter("target.yaw", *(double*)&target_yaw_);

  double tmp;
  n.get_parameter("loops.pos_dt", tmp); pos_dt_ = (float)tmp;
  n.get_parameter("loops.vel_dt", tmp); vel_dt_ = (float)tmp;
  n.get_parameter("loops.att_dt", tmp); att_dt_ = (float)tmp;

  n.get_parameter("thrust.t_min", tmp); t_min_ = (float)tmp;
  n.get_parameter("thrust.t_max", tmp); t_max_ = (float)tmp;
  n.get_parameter("thrust.tdot_max", tmp); tdot_max_ = (float)tmp;

  auto load_xyz = [&](const std::string& key, xyz &out){
    std::vector<double> v; n.get_parameter(key, v);
    out.x = (float)v[0]; out.y = (float)v[1]; out.z = (float)v[2];
  };

  load_xyz("td.pos_r", pos_td_.r); load_xyz("td.pos_h", pos_td_.h);
  load_xyz("td.vel_r", vel_td_.r); load_xyz("td.vel_h", vel_td_.h);
  load_xyz("td.att_r", att_td_.r); load_xyz("td.att_h", att_td_.h);

  load_xyz("eso.pos_beat1", pos_eso_.beat1);
  load_xyz("eso.pos_beat2", pos_eso_.beat2);
  load_xyz("eso.pos_beat3", pos_eso_.beat3);

  load_xyz("eso.vel_beat1", vel_eso_.beat1);
  load_xyz("eso.vel_beat2", vel_eso_.beat2);
  load_xyz("eso.vel_beat3", vel_eso_.beat3);

  load_xyz("eso.att_beat1", att_eso_.beat1);
  load_xyz("eso.att_beat2", att_eso_.beat2);
  load_xyz("eso.att_beat3", att_eso_.beat3);

  load_xyz("b0.pos", pos_eso_.b0);
  load_xyz("b0.vel", vel_eso_.b0);
  load_xyz("b0.att", att_eso_.b0);

  load_xyz("ctrl.pos_k1", pos_ctrl_.k1);
  load_xyz("ctrl.pos_k2", pos_ctrl_.k2);
  n.get_parameter("ctrl.pos_omin", tmp); pos_ctrl_.omin = (float)tmp;
  n.get_parameter("ctrl.pos_omax", tmp); pos_ctrl_.omax = (float)tmp;

  load_xyz("ctrl.vel_k1", vel_ctrl_.k1);
  load_xyz("ctrl.vel_k2", vel_ctrl_.k2);
  n.get_parameter("ctrl.vel_omin", tmp); vel_ctrl_.omin = (float)tmp;
  n.get_parameter("ctrl.vel_omax", tmp); vel_ctrl_.omax = (float)tmp;

  load_xyz("att_pd.kp", att_kp_);
  load_xyz("att_pd.kd", att_kd_);
  load_xyz("att_pd.torque_max", torque_max_);

  n.get_parameter("wrench_out.enable", publish_wrench_);
  n.get_parameter("wrench_out.topic", wrench_topic_);
  n.get_parameter("wrench_out.frame_id", wrench_frame_id_);

  if (publish_wrench_) {
    // create_publisher is fine on a lifecycle node; publication only happens while active.
    wrench_pub_ = n.create_publisher<geometry_msgs::msg::WrenchStamped>(wrench_topic_, 10);
    RCLCPP_INFO(n.get_logger(), "Publishing controller wrench to %s", wrench_topic_.c_str());
  } else {
    wrench_pub_.reset();
  }

  // init dt
  pos_td_.dt = pos_dt_;
  vel_td_.dt = vel_dt_;
  att_td_.dt = att_dt_;

  pos_eso_.dt = pos_dt_;
  vel_eso_.dt = vel_dt_;
  att_eso_.dt = att_dt_;

  // init quats
  att_td_.q1 = (Quaternion){1,0,0,0};
  att_eso_.z1_q = (Quaternion){1,0,0,0};

  // thrust init hover
  T_ = mass_ * g_;
  Tdot_cmd_ = 0.f;
  prev_force_ = make_xyz(0,0,T_);
  prev_torque_ = make_xyz(0,0,0);

  acc_pos_=acc_vel_=acc_att_=0.f;
  v_ref_=make_xyz(0,0,0);
  a_ref_=make_xyz(0,0,0);
  q_ref_=(Quaternion){1,0,0,0};

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration AdrcController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  const std::string j = "floating_joint";
  cfg.names = {
    j + "/position.x", j + "/position.y", j + "/position.z",
    j + "/orientation.x", j + "/orientation.y", j + "/orientation.z", j + "/orientation.w",
    j + "/velocity.linear.x", j + "/velocity.linear.y", j + "/velocity.linear.z",
    j + "/velocity.angular.x", j + "/velocity.angular.y", j + "/velocity.angular.z",
  };
  return cfg;
}

controller_interface::InterfaceConfiguration AdrcController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  const std::string j = "floating_joint";
  cfg.names = {
    j + "/force.x", j + "/force.y", j + "/force.z",
    j + "/torque.x", j + "/torque.y", j + "/torque.z",
  };
  return cfg;
}

void AdrcController::read_state()
{
  // Read state from hardware
  int i = 0;
  pos_.x = (float)state_interfaces_[i++].get_optional().value();
  pos_.y = (float)state_interfaces_[i++].get_optional().value();
  pos_.z = (float)state_interfaces_[i++].get_optional().value();

  // Orientation (quaternion)
  float qx = (float)state_interfaces_[i++].get_optional().value();
  float qy = (float)state_interfaces_[i++].get_optional().value();
  float qz = (float)state_interfaces_[i++].get_optional().value();
  float qw = (float)state_interfaces_[i++].get_optional().value();
  
  if (qx*qx + qy*qy + qz*qz + qw*qw < 1e-6f) {
    // invalid quaternion (e.g. not initialized), default to identity
    q_meas_ = (Quaternion){1.0f, 0.0f, 0.0f, 0.0f};
  } else {
    q_meas_ = (Quaternion){qw,qx,qy,qz};
    q_meas_ = quat_norm(q_meas_);
  }

  // Linear velocity
  vlin_.x = (float)state_interfaces_[i++].get_optional().value();
  vlin_.y = (float)state_interfaces_[i++].get_optional().value();
  vlin_.z = (float)state_interfaces_[i++].get_optional().value();

  // Angular velocity
  vang_.x = (float)state_interfaces_[i++].get_optional().value();
  vang_.y = (float)state_interfaces_[i++].get_optional().value();
  vang_.z = (float)state_interfaces_[i++].get_optional().value();
}

void AdrcController::write_cmd(const xyz& force, const xyz& torque)
{
  // Write commands to hardware
  int i = 0;
  (void)command_interfaces_[i++].set_value((double)force.x);
  (void)command_interfaces_[i++].set_value((double)force.y);
  (void)command_interfaces_[i++].set_value((double)force.z);

  (void)command_interfaces_[i++].set_value((double)torque.x);
  (void)command_interfaces_[i++].set_value((double)torque.y);
  (void)command_interfaces_[i++].set_value((double)torque.z);

  prev_force_ = force;
  prev_torque_ = torque;

  // Also publish to a ROS topic for external consumers (e.g. wrench_smoke_test).
  if (publish_wrench_ && wrench_pub_) {
    geometry_msgs::msg::WrenchStamped msg;
    msg.header.stamp = get_node()->now();
    msg.header.frame_id = wrench_frame_id_;

    msg.wrench.force.x = force.x;
    msg.wrench.force.y = force.y;
    msg.wrench.force.z = force.z;

    msg.wrench.torque.x = torque.x;
    msg.wrench.torque.y = torque.y;
    msg.wrench.torque.z = torque.z;

    wrench_pub_->publish(msg);
  }
}

void AdrcController::run_position_loop(float dt)
{
  pos_td_.dt = dt;
  pos_eso_.dt = dt;

  // TD: track target position
  ADRC_TD_xyz(&pos_td_, target_pos_);

  // ESO: y = measured position, u = previous input to position plant (here use last v_ref)
  pos_eso_.y = pos_;
  pos_eso_.u = v_ref_;                 // 串联一致性：位置对象输入近似为速度指令
  ESO_xyz(&pos_eso_);

  // ADRC ctrl: actual from ESO, target from TD
  pos_ctrl_.actual_1 = pos_eso_.z1;
  pos_ctrl_.actual_2 = pos_eso_.z2;
  pos_ctrl_.target_1 = pos_td_.x1;
  pos_ctrl_.target_2 = pos_td_.x2;
  ADRC_Ctrl(&pos_ctrl_);

  // output -> v_ref (compensate disturbance z3)
  v_ref_.x = (pos_ctrl_.out.x - pos_eso_.z3.x) / fmaxf(1e-6f, pos_eso_.b0.x);
  v_ref_.y = (pos_ctrl_.out.y - pos_eso_.z3.y) / fmaxf(1e-6f, pos_eso_.b0.y);
  v_ref_.z = (pos_ctrl_.out.z - pos_eso_.z3.z) / fmaxf(1e-6f, pos_eso_.b0.z);

  if (std::isnan(v_ref_.x)) v_ref_.x = 0.0f;
  if (std::isnan(v_ref_.y)) v_ref_.y = 0.0f;
  if (std::isnan(v_ref_.z)) v_ref_.z = 0.0f;
}

void AdrcController::run_velocity_loop(float dt)
{
  vel_td_.dt = dt;
  vel_eso_.dt = dt;

  ADRC_TD_xyz(&vel_td_, v_ref_);

  // ESO: y = measured velocity, u = previous input to velocity plant.
  // velocity plant input is accel-equivalent from thrust: a_eq = T/m - g
  xyz a_eq = make_xyz(0,0, (prev_force_.z / fmaxf(1e-6f,mass_)) - g_);
  vel_eso_.y = vlin_;
  vel_eso_.u = a_eq;           // 一致性：使用上一周期执行推力对应的等效加速度作为 u
  ESO_xyz(&vel_eso_);

  vel_ctrl_.actual_1 = vel_eso_.z1;
  vel_ctrl_.actual_2 = vel_eso_.z2;
  vel_ctrl_.target_1 = vel_td_.x1;
  vel_ctrl_.target_2 = vel_td_.x2;
  ADRC_Ctrl(&vel_ctrl_);

  // Check for NaNs in control output
  if (std::isnan(vel_ctrl_.out.x)) vel_ctrl_.out.x = 0.0f;
  if (std::isnan(vel_ctrl_.out.y)) vel_ctrl_.out.y = 0.0f;
  if (std::isnan(vel_ctrl_.out.z)) vel_ctrl_.out.z = 0.0f;

  a_ref_.x = (vel_ctrl_.out.x - vel_eso_.z3.x) / fmaxf(1e-6f, vel_eso_.b0.x);
  a_ref_.y = (vel_ctrl_.out.y - vel_eso_.z3.y) / fmaxf(1e-6f, vel_eso_.b0.y);
  a_ref_.z = (vel_ctrl_.out.z - vel_eso_.z3.z) / fmaxf(1e-6f, vel_eso_.b0.z);

  // thrust rate command derived from desired accel z
  float T_des = mass_ * (g_ + a_ref_.z);

  // output is ΔT_dot, not T directly
  const float tau = 0.15f;
  Tdot_cmd_ = (T_des - T_) / fmaxf(1e-3f, tau);
  Tdot_cmd_ = clampf(Tdot_cmd_, -tdot_max_, tdot_max_);
}

void AdrcController::run_attitude_loop(float dt)
{
  att_td_.dt = dt;
  att_eso_.dt = dt;

  // desired accel includes gravity for accel2quat (use thrust direction)
  xyz a_for_att = make_xyz(a_ref_.x, a_ref_.y, a_ref_.z + g_);
  q_ref_ = accel2quat(a_for_att, target_yaw_);

  // TD track desired quaternion
  ADRC_TD_quat(&att_td_, &q_ref_);

  // ESO: y_q is measured quaternion, u is previous torque (your point #1)
  att_eso_.y_q = q_meas_;
  att_eso_.u   = prev_torque_;     // 上一周期输出 torque 作为 u
  ESO_quat(&att_eso_);

  // PD on attitude error (using observed quaternion z1_q and TD quaternion q1)
  Quaternion q_err = quat_mul(quat_conj(att_eso_.z1_q), att_td_.q1);
  q_err = quat_norm(q_err);
  xyz e = quat_to_error_vec(q_err);

  // use observed gyro z2 as angular rate estimate
  xyz w_obs = att_eso_.z2;

  xyz torque;
  torque.x = att_kp_.x*e.x + att_kd_.x*(att_td_.w1.x - w_obs.x) - att_eso_.z3.x / fmaxf(1e-6f, att_eso_.b0.x);
  torque.y = att_kp_.y*e.y + att_kd_.y*(att_td_.w1.y - w_obs.y) - att_eso_.z3.y / fmaxf(1e-6f, att_eso_.b0.y);
  torque.z = att_kp_.z*e.z + att_kd_.z*(att_td_.w1.z - w_obs.z) - att_eso_.z3.z / fmaxf(1e-6f, att_eso_.b0.z);

  if (std::isnan(torque.x)) torque.x = 0.0f;
  if (std::isnan(torque.y)) torque.y = 0.0f;
  if (std::isnan(torque.z)) torque.z = 0.0f;

  torque.x = clampf(torque.x, -torque_max_.x, torque_max_.x);
  torque.y = clampf(torque.y, -torque_max_.y, torque_max_.y);
  torque.z = clampf(torque.z, -torque_max_.z, torque_max_.z);

  // integrate thrust using att loop elapsed
  T_ += Tdot_cmd_ * dt;
  T_ = clampf(T_, t_min_, t_max_);

  if (loop_count_++ % 100 == 0) {
    // Recalculate T_des for logging purposes since it's a local variable in run_velocity_loop
    float T_des_log = mass_ * (g_ + a_ref_.z);
    RCLCPP_INFO(get_node()->get_logger(), "T: %.2f, T_des: %.2f, pos.z: %.2f, mass: %.2f, g: %.2f", T_, T_des_log, pos_.z, mass_, g_);
  }

  // Thrust is in body Z frame. Rotate to world frame.
  xyz force_body = make_xyz(0, 0, T_);
  xyz force_world = quat_rot_vec(q_meas_, force_body);

  write_cmd(force_world, torque);
}

controller_interface::return_type AdrcController::update(const rclcpp::Time&, const rclcpp::Duration& period)
{
  float dt = (float)period.seconds();
  if (dt <= 0.f) return controller_interface::return_type::OK;

  read_state();

  acc_pos_ += dt;
  acc_vel_ += dt;
  acc_att_ += dt;

  if (acc_pos_ >= pos_dt_) {
    run_position_loop(acc_pos_);
    acc_pos_ = 0.f;
  }

  if (acc_vel_ >= vel_dt_) {
    run_velocity_loop(acc_vel_);
    acc_vel_ = 0.f;
  }

  if (acc_att_ >= att_dt_) {
    run_attitude_loop(acc_att_);
    acc_att_ = 0.f;
  }

  return controller_interface::return_type::OK;
}

} // namespace quad_controller

PLUGINLIB_EXPORT_CLASS(quad_controller::AdrcController, controller_interface::ControllerInterface)