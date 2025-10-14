#include "dynamixel_worker.hpp"
using namespace dynamixel;

DynamixelNode::DynamixelNode(const std::string &device_name) : Node("dynamixel_node"),
    portHandler_(nullptr),
    packetHandler_(nullptr),
    groupSyncWrite_(nullptr),
    groupSyncRead_(nullptr)
{
  joint_val_subscriber_ = this->create_subscription<dynamixel_interfaces::msg::JointVal>("/joint_cmd", 1, std::bind(&DynamixelNode::armchanger_callback, this, std::placeholders::_1));
  pos_mea_publisher_ = this->create_publisher<dynamixel_interfaces::msg::JointVal>("/joint_mea", 1);

  portHandler_ = PortHandler::getPortHandler(device_name.c_str());
  packetHandler_ = PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  if (!portHandler_->openPort()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open port: %s", device_name.c_str());
    rclcpp::shutdown();
    exit(1);
  }
  if (!portHandler_->setBaudRate(BAUDRATE)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to set baudrate");
    portHandler_->closePort();
    rclcpp::shutdown();
    exit(1);
  }

  if (!init_Dynamixel()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize Dynamixels");
    portHandler_->closePort();
    rclcpp::shutdown();
    exit(1);
  }

  real_mode_ = true;
  init_dxl_ = true;
}

void DynamixelNode::armchanger_callback(const dynamixel_interfaces::msg::JointVal::SharedPtr msg) {
  for (uint8_t j = 0; j < JOINT_NUM; ++j) {
    arm_des_rad[0][j] = msg->a1_des[j];
    arm_des_rad[1][j] = msg->a2_des[j];
    arm_des_rad[2][j] = msg->a3_des[j];
    arm_des_rad[3][j] = msg->a4_des[j];
  }
  if (real_mode_) Dynamixel_Write_Read();
}

void DynamixelNode::Dynamixel_Write_Read() {
  if (!init_dxl_) return;

  groupSyncWrite_->clearParam();
  for (size_t i = 0; i < ARM_NUM; ++i) {
    for (size_t j = 0; j < JOINT_NUM; ++j) {
      arm_cmd[i][j] = LPF_ALPHA * arm_des_rad[i][j] + LPF_BETA * arm_cmd[i][j];
      int32_t ppr_goal = rad_2_ppr(static_cast<int>(j), arm_cmd[i][j]);
      uint8_t param_goal_position[4] = {
        DXL_LOBYTE(DXL_LOWORD(ppr_goal)),
        DXL_HIBYTE(DXL_LOWORD(ppr_goal)),
        DXL_LOBYTE(DXL_HIWORD(ppr_goal)),
        DXL_HIBYTE(DXL_HIWORD(ppr_goal))
      };
      groupSyncWrite_->addParam(DXL_IDS[i][j], param_goal_position);
    }
  }
  groupSyncWrite_->txPacket();

  groupSyncRead_->clearParam();
  for (size_t i = 0; i < ARM_NUM; ++i)
    for (size_t j = 0; j < JOINT_NUM; ++j)
      groupSyncRead_->addParam(DXL_IDS[i][j]);
  groupSyncRead_->txRxPacket();

  for (size_t i = 0; i < ARM_NUM; ++i)
    for (size_t j = 0; j < JOINT_NUM; ++j)
      if (groupSyncRead_->isAvailable(DXL_IDS[i][j], ADDR_PRESENT_POSITION, 4))
        arm_mea[i][j] = ppr_2_rad(static_cast<int>(j), groupSyncRead_->getData(DXL_IDS[i][j], ADDR_PRESENT_POSITION, 4));

  dynamixel_interfaces::msg::JointVal msg;
  for (size_t j = 0; j < JOINT_NUM; ++j) {
    msg.a1_mea[j] = arm_mea[0][j];
    msg.a2_mea[j] = arm_mea[1][j];
    msg.a3_mea[j] = arm_mea[2][j];
    msg.a4_mea[j] = arm_mea[3][j];
  }
  pos_mea_publisher_->publish(msg);
}

bool DynamixelNode::init_Dynamixel() {
  uint8_t dxl_error = 0;
  for (size_t i = 0; i < ARM_NUM; ++i) {
    for (size_t j = 0; j < JOINT_NUM; ++j) {
      uint8_t mode = (j == 0) ? 4 : 3;
      if (packetHandler_->write1ByteTxRx(portHandler_, DXL_IDS[i][j], ADDR_OPERATING_MODE, mode, &dxl_error) != COMM_SUCCESS) return false;
      if (packetHandler_->write1ByteTxRx(portHandler_, DXL_IDS[i][j], ADDR_TORQUE_ENABLE, 1, &dxl_error) != COMM_SUCCESS) return false;
      const Gains& g = setGains[j];
      packetHandler_->write2ByteTxRx(portHandler_, DXL_IDS[i][j], ADDR_POSITION_P_GAIN, g.pos_P, &dxl_error);
      packetHandler_->write2ByteTxRx(portHandler_, DXL_IDS[i][j], ADDR_POSITION_I_GAIN, g.pos_I, &dxl_error);
      packetHandler_->write2ByteTxRx(portHandler_, DXL_IDS[i][j], ADDR_POSITION_D_GAIN, g.pos_D, &dxl_error);
      packetHandler_->write2ByteTxRx(portHandler_, DXL_IDS[i][j], ADDR_VELOCITY_P_GAIN, g.vel_P, &dxl_error);
      packetHandler_->write2ByteTxRx(portHandler_, DXL_IDS[i][j], ADDR_VELOCITY_I_GAIN, g.vel_I, &dxl_error);
    }
  }
  groupSyncWrite_ = new GroupSyncWrite(portHandler_, packetHandler_, ADDR_GOAL_POSITION, 4);
  groupSyncRead_  = new GroupSyncRead(portHandler_, packetHandler_, ADDR_PRESENT_POSITION, 4);
  groupSyncRead_->clearParam();
  for (size_t i = 0; i < ARM_NUM; ++i)
    for (size_t j = 0; j < JOINT_NUM; ++j)
      groupSyncRead_->addParam(DXL_IDS[i][j]);
  groupSyncRead_->txRxPacket();
  for (size_t i = 0; i < ARM_NUM; ++i)
    for (size_t j = 0; j < JOINT_NUM; ++j) {
      int ppr = groupSyncRead_->getData(DXL_IDS[i][j], ADDR_PRESENT_POSITION, 4);
      arm_mea[i][j] = ppr_2_rad(static_cast<int>(j), ppr);
      arm_cmd[i][j] = arm_mea[i][j];
      arm_des_rad[i][j] = arm_mea[i][j];
    }
  init_dxl_ = true;
  return true;
}

DynamixelNode::~DynamixelNode() {
  if (groupSyncWrite_) delete groupSyncWrite_;
  if (groupSyncRead_) delete groupSyncRead_;
  if (portHandler_) portHandler_->closePort();
}

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<DynamixelNode>(DEVICE_NAME);
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    std::cerr << "Exception: " << e.what() << std::endl;
  }
  rclcpp::shutdown();
  return 0;
}
