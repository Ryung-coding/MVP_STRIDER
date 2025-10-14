#include "arm_changer.hpp"

using namespace std::chrono_literals;

ArmChangerWorker::ArmChangerWorker(): Node("arm_changing_node") {

  sbus_subscription_ = this->create_subscription<sbus_interfaces::msg::SbusSignal>("/sbus_signal", 1, std::bind(&ArmChangerWorker::sbus_callback, this, std::placeholders::_1));

  joint_publisher_ = this->create_publisher<dynamixel_interfaces::msg::JointVal>("/joint_cmd", 1);

  joint_timer_ = this->create_wall_timer(std::chrono::milliseconds(10), std::bind(&ArmChangerWorker::joint_callback, this));
}

void ArmChangerWorker::sbus_callback(const sbus_interfaces::msg::SbusSignal::SharedPtr msg) {

  double dx1=0.0, dx2=0.0, dx3=0.0, dx4=0.0;

  if(checksum_on){
    delta_x_manual = delta_x_;
    delta_y_manual = delta_y_;
  }
  else {
  delta_x_manual = map(static_cast<double>(msg->ch[3]), 352, 1696, x_min_, x_max_);
  delta_y_manual = map(static_cast<double>(msg->ch[2]), 352, 1696, y_min_, y_max_);
  delta_z_manual = map(static_cast<double>(msg->ch[10]), 352, 1696, -30, 30);
  
  double expend_1 = map(static_cast<double>(msg->ch[0]), 352, 1696, -1.0, 1.0);
  double expend_2 = map(static_cast<double>(msg->ch[1]), 352, 1696, -1.0, 1.0);
  double expand_val = std::sqrt(expend_1*expend_1 + expend_2*expend_2) * 40.0;
  
  if(expend_1>0 && expend_2>0)      dx4+=expand_val;
  else if(expend_1>0 && expend_2<0) dx3+=expand_val;
  else if(expend_1<0 && expend_2<0) dx2+=expand_val;
  else if(expend_1<0 && expend_2>0) dx1+=expand_val; 
  }
  
  Eigen::Vector3d heading(0.0, 0.0, 1.0);
  Eigen::Vector3d arm_position1(230.0 + half_sqrt2*(-delta_x_manual-delta_y_manual) + dx1, half_sqrt2*(+delta_x_manual-delta_y_manual), 220.0 + delta_z_manual);
  Eigen::Vector3d arm_position2(230.0 + half_sqrt2*(+delta_x_manual-delta_y_manual) + dx2, half_sqrt2*(+delta_x_manual+delta_y_manual), 220.0 + delta_z_manual);
  Eigen::Vector3d arm_position3(230.0 + half_sqrt2*(+delta_x_manual+delta_y_manual) + dx3, half_sqrt2*(-delta_x_manual+delta_y_manual), 220.0 + delta_z_manual);
  Eigen::Vector3d arm_position4(230.0 + half_sqrt2*(-delta_x_manual+delta_y_manual) + dx4, half_sqrt2*(-delta_x_manual-delta_y_manual), 220.0 + delta_z_manual);

  //Base(J1) 2 Body(base)
  auto [arm_position1_body, heading1_body] = arm2body(arm_position1, heading, 1);
  auto [arm_position2_body, heading2_body] = arm2body(arm_position2, heading, 2);
  auto [arm_position3_body, heading3_body] = arm2body(arm_position3, heading, 3);
  auto [arm_position4_body, heading4_body] = arm2body(arm_position4, heading, 4);

  auto a1_radians = compute_ik(arm_position1, heading); //[rad rad rad rad rad]
  auto a2_radians = compute_ik(arm_position2, heading); //[rad rad rad rad rad]
  auto a3_radians = compute_ik(arm_position3, heading); //[rad rad rad rad rad]
  auto a4_radians = compute_ik(arm_position4, heading); //[rad rad rad rad rad]

  //IK check
  if (!ik_check(a1_radians, arm_position1, heading, 1) || !ik_check(a2_radians, arm_position2, heading, 2) || !ik_check(a3_radians, arm_position3, heading, 3) || !ik_check(a4_radians, arm_position4, heading, 4)) {
      return;
  }

  delta_x_ = delta_x_manual;
  delta_y_ = delta_y_manual;

  auto joint_msg = dynamixel_interfaces::msg::JointVal();
  joint_msg.a1_des = a1_radians;
  joint_msg.a2_des = a2_radians;
  joint_msg.a3_des = a3_radians;
  joint_msg.a4_des = a4_radians;

  joint_publisher_->publish(joint_msg);

  std::memcpy(a1_q_.data(), a1_radians.data(), a1_radians.size()*sizeof(double));
  std::memcpy(a2_q_.data(), a2_radians.data(), a2_radians.size()*sizeof(double));
  std::memcpy(a3_q_.data(), a3_radians.data(), a3_radians.size()*sizeof(double));
  std::memcpy(a4_q_.data(), a4_radians.data(), a4_radians.size()*sizeof(double));
}


std::array<double, 5> ArmChangerWorker::compute_ik(const Eigen::Vector3d &p05, const Eigen::Vector3d &heading_input){
  Eigen::Vector3d heading = heading_input.normalized();

  const double a1_ = 134.;
  const double a2_ = 115.;
  const double a3_ = 110.;
  const double a4_ = 24.;
  const double a5_ = 68.;

  const double EPS = 1e-12;

  //Eigen::Vector3d p05(x, y, z);
  Eigen::Vector3d p04 = p05 - a5_ * heading;

  // θ1
  double th1 = std::atan2(p04(1), p04(0));

  // θ5
  Eigen::Vector3d n(p04.y(), -p04.x(), 0);
  double nx5 = std::clamp(n.normalized().dot(heading.normalized()), -1.0, 1.0);
  double th5 = M_PI/2 - std::acos(nx5);
  if (p04.x() * p05.y() - p04.y() * p05.x() > 0.0) th5 = th5;

  Eigen::Vector3d heading_projected = heading - std::sin(th5) * Eigen::Vector3d(std::sin(th1), -std::cos(th1), 0.0);
  if (heading_projected.norm() > EPS) heading_projected /= heading_projected.norm();

  Eigen::Vector3d p01(a1_ * std::cos(th1), a1_ * std::sin(th1), 0);
  Eigen::Vector3d p34 = a4_ * heading_projected;
  Eigen::Vector3d p03 = p04 - p34;
  Eigen::Vector3d p31 = p03 - p01;
  
  // θ3
  double r = std::sqrt(std::pow(p31(0), 2) + std::pow(p31(1), 2));
  double s = p31(2);
  double D = (r * r + s * s - a2_ * a2_ - a3_ * a3_) / (2 * a2_ * a3_);
  D = std::clamp(D, -1.0, 1.0);
  double th3 = std::acos(D);

  // θ2
  double alpha = std::atan2(s, r);
  double beta = std::atan2(a3_ * std::sin(th3), a2_ + a3_ * std::cos(th3));
  double th2 = alpha - beta;

  // θ4
  Eigen::Matrix3d R03 = R01(th1) * R12(th2) * R23(th3);
  Eigen::Vector3d x3 = R03.col(0);
  Eigen::Vector3d z3 = R03.col(2);

  Eigen::Vector3d x4_des = p34;
  const double x4n = x4_des.norm();
  if (x4n > EPS) x4_des /= x4n;           // x4_des = p34 / ||p34||

  double c4 = std::clamp(x3.dot(x4_des), -1.0, 1.0);
  double s4 = z3.dot(x3.cross(x4_des));
  const double th4 = std::atan2(s4, c4);
  
  return {th1, th2, th3, th4, th5};
}


bool ArmChangerWorker::ik_check(const std::array<double,5>& q, const Eigen::Vector3d& pos_des, const Eigen::Vector3d& heading_des, int arm_num) const{
  
  if (q.size() != 5) return false; //vec 검사
  
  const double a[5]     = {DH_a1_, DH_a2_, DH_a3_, DH_a4_, DH_a5_};
  const double alpha[5] = {M_PI/2, 0.0, 0.0, M_PI/2, 0.0};
  const double d[5]     = {0.0, 0.0, 0.0, 0.0, 0.0};
  const double th[5]    = {q[0], q[1], q[2], q[3], q[4]};

  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  for (int i = 0; i < 5; ++i) T *= T_dh(a[i], alpha[i], d[i], th[i]);

  const Eigen::Vector3d pos_fk = T.block<3,1>(0,3);
  Eigen::Vector3d heading_fk = T.block<3,3>(0,0).col(0);

  if (!pos_fk.allFinite() || !heading_fk.allFinite()) return false; //inf나 NaN 검사

  Eigen::Vector3d h_des = heading_des.normalized();
  Eigen::Vector3d h_cur = heading_fk.normalized();

  const double pos_err = (pos_fk - pos_des).norm();
  const double heading_product = std::clamp(h_cur.dot(h_des), -1.0, 1.0);
  const double ang_err = std::atan2(h_cur.cross(h_des).norm(), heading_product);
  bool pos_ok = pos_err <= 10.0; //10mm
  bool ang_ok = ang_err <= 0.01745*2; // 2deg

  return (pos_ok && ang_ok); 
}

void ArmChangerWorker::joint_callback() {
  auto joint_msg = dynamixel_interfaces::msg::JointVal();

  std::memcpy(joint_msg.a1_des.data(), a1_q_.data(), a1_q_.size()*sizeof(double));
  std::memcpy(joint_msg.a2_des.data(), a2_q_.data(), a2_q_.size()*sizeof(double));
  std::memcpy(joint_msg.a3_des.data(), a3_q_.data(), a3_q_.size()*sizeof(double));
  std::memcpy(joint_msg.a4_des.data(), a4_q_.data(), a4_q_.size()*sizeof(double));

  joint_publisher_->publish(joint_msg);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmChangerWorker>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}