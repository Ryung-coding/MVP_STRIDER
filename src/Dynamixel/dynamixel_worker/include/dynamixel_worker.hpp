#ifndef DYNAMIXEL_WORKER_HPP
#define DYNAMIXEL_WORKER_HPP

#include <rclcpp/rclcpp.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>
#include "dynamixel_interfaces/msg/joint_val.hpp"
#include <array>
#include <string>

// Dynamixel Addresses
#define ADDR_OPERATING_MODE        11
#define ADDR_TORQUE_ENABLE         64
#define ADDR_GOAL_POSITION        116
#define ADDR_PRESENT_POSITION     132
#define ADDR_POSITION_P_GAIN       84
#define ADDR_POSITION_I_GAIN       82
#define ADDR_POSITION_D_GAIN       80
#define ADDR_VELOCITY_P_GAIN       78
#define ADDR_VELOCITY_I_GAIN       76

#define PROTOCOL_VERSION 2.0
#define BAUDRATE         4000000
#define DEVICE_NAME      "/dev/ttyUSB1"

#define ARM_NUM   4
#define JOINT_NUM 5

constexpr double PI = 3.14159265358979323846;
constexpr double LPF_ALPHA = 0.20;
constexpr double LPF_BETA  = 1.0 - LPF_ALPHA;

constexpr double rad2ppr_J1 = 6.25 * 2048.0 / PI;
constexpr double ppr2rad_J1 = PI / 2048.0 / 6.25;
constexpr double rad2ppr = 2048.0 / PI;
constexpr double ppr2rad = PI / 2048.0;

constexpr std::array<std::array<uint8_t, JOINT_NUM>, ARM_NUM> DXL_IDS = {{
  { 1,  2,  3,  4,  5},
  { 6,  7,  8,  9, 10},
  {11, 12, 13, 14, 15},
  {16, 17, 18, 19, 20}
}};

constexpr std::array<int, JOINT_NUM> JointSign = { +1, -1, -1, +1, +1 };

struct Gains {
  uint16_t pos_P, pos_I, pos_D, vel_P, vel_I;
};

constexpr std::array<Gains, JOINT_NUM> setGains = {{
  {  800,    0,    0,  100,  20  },
  { 2562, 1348,  809, 1079, 3843 },
  { 2500, 1341, 3843, 1314, 9102 },
  { 2700,  390,  100, 2023, 2023 },
  {  700,    0,    0,  100, 1920 }
}};

inline int32_t rad_2_ppr(int j, double rad) {
  if (j == 0) return static_cast<int32_t>(JointSign[j] * rad * rad2ppr_J1 + 2048.0);
  return static_cast<int32_t>(JointSign[j] * rad * rad2ppr + 2048.0);
}

inline double ppr_2_rad(int j, int32_t ppr) {
  if (j == 0) return static_cast<double>(JointSign[j] * (ppr - 2048) * ppr2rad_J1);
  return static_cast<double>(JointSign[j] * (ppr - 2048) * ppr2rad);
}

class DynamixelNode : public rclcpp::Node {
public:
  explicit DynamixelNode(const std::string &device_name);
  ~DynamixelNode();

private:
  void armchanger_callback(const dynamixel_interfaces::msg::JointVal::SharedPtr msg);
  bool init_Dynamixel();
  void Dynamixel_Write_Read();

  rclcpp::Subscription<dynamixel_interfaces::msg::JointVal>::SharedPtr joint_val_subscriber_;
  rclcpp::Publisher<dynamixel_interfaces::msg::JointVal>::SharedPtr pos_mea_publisher_;

  dynamixel::PortHandler* portHandler_;
  dynamixel::PacketHandler* packetHandler_;
  dynamixel::GroupSyncWrite* groupSyncWrite_;
  dynamixel::GroupSyncRead*  groupSyncRead_;

  bool init_dxl_{false};
  bool real_mode_{false};

  double arm_des_rad[ARM_NUM][JOINT_NUM] = {};
  double arm_cmd[ARM_NUM][JOINT_NUM] = {};
  double arm_mea[ARM_NUM][JOINT_NUM] = {};

  uint32_t dnmxl_err_cnt_{0};
};

#endif
