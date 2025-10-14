#ifndef ARM_CHANGER_WORKER_HPP
#define ARM_CHANGER_WORKER_HPP

#include "rclcpp/rclcpp.hpp"
#include "sbus_interfaces/msg/sbus_signal.hpp"
#include "dynamixel_interfaces/msg/joint_val.hpp"
#include <array>
#include <Eigen/Dense>
#include <vector>
#include <cmath>

constexpr double half_sqrt2 = 1.4142135623730950488016887/2.0;

class ArmChangerWorker : public rclcpp::Node {
public:
  ArmChangerWorker();
  ~ArmChangerWorker() = default;

private:
  void sbus_callback(const sbus_interfaces::msg::SbusSignal::SharedPtr msg);
  std::array<double,5> compute_ik(const Eigen::Vector3d &p05, const Eigen::Vector3d &heading);
  void joint_callback();

  //check funtion
  bool ik_check(const std::array<double,5>& q, const Eigen::Vector3d& pos_des, const Eigen::Vector3d& heading_des, int arm_num) const;
  bool checksum_on = false;

  // Publishers
  rclcpp::Publisher<dynamixel_interfaces::msg::JointVal>::SharedPtr joint_publisher_;

  // Subscribers
  rclcpp::Subscription<sbus_interfaces::msg::SbusSignal>::SharedPtr sbus_subscription_;

  // Timers
  rclcpp::TimerBase::SharedPtr joint_timer_;

  double delta_x_ = 0;
  double delta_y_ = 0;
  double delta_x_manual = 0;
  double delta_y_manual = 0;
  double delta_z_manual = 0;

  // DH params
  const double DH_a1_ = 134.;
  const double DH_a2_ = 115.;
  const double DH_a3_ = 110.;
  const double DH_a4_ = 24.;
  const double DH_a5_ = 68.;

  // workspace constrain
  double x_min_ = -60.0; 
  double x_max_ =  60.0;
  double y_min_ = -60.0;
  double y_max_ =  60.0;  

  Eigen::VectorXd a1_q_ = (Eigen::VectorXd(5) << 0., 0.095993089, 0.67544228, 0.806341947, 0.0).finished(); // [rad]
  Eigen::VectorXd a2_q_ = (Eigen::VectorXd(5) << 0., 0.095993089, 0.67544228, 0.806341947, 0.0).finished(); // [rad]
  Eigen::VectorXd a3_q_ = (Eigen::VectorXd(5) << 0., 0.095993089, 0.67544228, 0.806341947, 0.0).finished(); // [rad]
  Eigen::VectorXd a4_q_ = (Eigen::VectorXd(5) << 0., 0.095993089, 0.67544228, 0.806341947, 0.0).finished(); // [rad]
  
};


static inline Eigen::Matrix4d T_dh(double a, double alpha, double d, double theta) {
  using std::cos; using std::sin;
  Eigen::Matrix4d T;

  T <<  cos(theta),        -sin(theta) * cos(alpha),   sin(theta) * sin(alpha),    a * cos(theta),
        sin(theta),         cos(theta) * cos(alpha),  -cos(theta) * sin(alpha),    a * sin(theta),
        0.0,                sin(alpha),               cos(alpha),                  d,
        0.0,                0.0,                      0.0,                         1.0;

  return T;
}

inline Eigen::Matrix3d R01(double th1) {
  Eigen::Matrix3d R;
  R << std::cos(th1), 0, std::sin(th1),
        std::sin(th1), 0, -std::cos(th1),
        0,             1, 0;
  return R;
}  

inline Eigen::Matrix3d R12(double th2) {
  Eigen::Matrix3d R;
  R << std::cos(th2), -std::sin(th2), 0,
        std::sin(th2),  std::cos(th2), 0,
        0,              0,             1;
  return R;
}

inline Eigen::Matrix3d R23(double th3) {
  Eigen::Matrix3d R;
  R << std::cos(th3), -std::sin(th3), 0,
        std::sin(th3),  std::cos(th3), 0,
        0,              0,             1;
  return R;
}

inline Eigen::Matrix3d R34(double th4) {
  Eigen::Matrix3d R;
  R << std::cos(th4), 0, -std::sin(th4),
        std::sin(th4), 0,  std::cos(th4),
        0,            -1, 0;
  return R;
}

static inline double map(double input, double in_min, double in_max, double out_min, double out_max) {
  return (input - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

inline std::pair<Eigen::Vector3d,Eigen::Vector3d> arm2body(const Eigen::Vector3d& pos_local, const Eigen::Vector3d& n_local, int arm_number)
{
  const double A_B = 120;
  const double q_B0[4] = {M_PI/4, M_PI/4 + M_PI/2, -(M_PI/4 + M_PI/2), -M_PI/4};
  const double yaw = q_B0[arm_number - 1];
  const Eigen::Matrix4d TB0 = T_dh(A_B, 0.0, 0.0, yaw);
  const Eigen::Matrix3d R   = TB0.block<3,3>(0,0);
  const Eigen::Vector3d t   = TB0.block<3,1>(0,3);

  const Eigen::Vector3d p_base = R * pos_local + t;
  const Eigen::Vector3d n_base = (R * n_local).normalized();

  return {p_base, n_base};
}

#endif // ARM_CHANGER_WORKER_HPP