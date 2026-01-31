#ifndef QUAD_CONTROLLER_ADRC_CONTROLLER_HPP_
#define QUAD_CONTROLLER_ADRC_CONTROLLER_HPP_

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "quad_control/ADRC.h"

#include "geometry_msgs/msg/wrench_stamped.hpp"

namespace quad_controller
{

class AdrcController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration& period) override;

private:
  // Optional debug/control output to ROS (used by wrench_smoke_test forwarder)
  bool publish_wrench_{true};
  std::string wrench_topic_{"/quad/control/wrench"};
  std::string wrench_frame_id_{"base_link_virtual_link"};
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;

  // Params
  float mass_{0.65f};
  float g_{9.81f};

  // Default target should be close to the spawn height to avoid a large initial
  // step response (which can destabilize Gazebo physics).
  xyz target_pos_{0,0,1.0f};
  float target_yaw_{0.0f};

  float pos_dt_{0.10f};
  float vel_dt_{0.02f};
  float att_dt_{0.002f};

  // Conservative defaults for simulation stability.
  // NOTE: These are still runtime-configurable via ROS params.
  float t_min_{0.f}, t_max_{12.f}, tdot_max_{30.f};

  // multi-rate accumulators
  float acc_pos_{0.f}, acc_vel_{0.f}, acc_att_{0.f};

  // TD/ESO/ADRC phases
  TD_phase  pos_td_{}, vel_td_{}, att_td_{};
  ESO_phase pos_eso_{}, vel_eso_{}, att_eso_{};
  adrc_phase pos_ctrl_{}, vel_ctrl_{}, att_ctrl_{};

  // Torque limits (keep conservative; large torques can blow up the solver)
  xyz torque_max_{0.25f,0.25f,0.25f};
  xyz att_kp_{5.0f, 5.0f, 3.0f};
  xyz att_kd_{0.3f, 0.3f, 0.2f};

  // states from interfaces
  xyz pos_{}, vlin_{}, vang_{};
  Quaternion q_meas_{1,0,0,0}; // w,x,y,z (match quad_control Quaternion)

  // loop references (串起来)
  xyz v_ref_{0,0,0};      // output of position loop
  xyz a_ref_{0,0,0};      // output of velocity loop (desired accel)
  Quaternion q_ref_{1,0,0,0}; // from accel2quat

  // thrust rate output/integration
  float T_{0.f};          // thrust N
  float Tdot_cmd_{0.f};   // N/s

  // previous applied wrench (for u consistency)
  xyz prev_force_{0,0,0};
  xyz prev_torque_{0,0,0};

  int loop_count_ = 0;

  // helpers
  void read_state();
  void write_cmd(const xyz& force, const xyz& torque);
  static float clampf(float v, float lo, float hi);

  // loops
  void run_position_loop(float dt);
  void run_velocity_loop(float dt);
  void run_attitude_loop(float dt);
};

} // namespace quad_controller

#endif