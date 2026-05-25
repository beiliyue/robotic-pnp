#include "ur5_robot.h"

namespace drgs {
namespace robot {

UR5Robot::~UR5Robot() {
    stop();
}

bool UR5Robot::init(const RobotConfig& config) {
    config_ = config;
    ROS_INFO("UR5Robot[%s]: initializing (IP: %s:%d)",
             config.robot_name.c_str(),
             config.ip_address.c_str(), config.port);

    // UR5 通过 TCP RTDE 协议通信
    // RTDE 提供 125Hz 的状态同步和轨迹流
    // Phase 2: 集成 ur_client_library 或 ur_rtde
    if (!config.ip_address.empty()) {
        connected_ = connectRTDE();
    } else {
        ROS_WARN("UR5Robot[%s]: no IP address, simulation mode", config.robot_name.c_str());
        connected_ = true;  // 模拟模式
    }

    initialized_ = true;
    ROS_INFO("UR5Robot[%s]: initialized (connected=%d)", 
             config.robot_name.c_str(), connected_);
    return true;
}

bool UR5Robot::stop() {
    disconnectRTDE();
    initialized_ = false;
    connected_ = false;
    return true;
}

bool UR5Robot::calibrate() {
    ROS_INFO("UR5Robot[%s]: calibrating (zero-force mode)", config_.robot_name.c_str());
    // UR5 使用 zero-force / freedrive 模式标定
    return true;
}

bool UR5Robot::move_pose(const Pose& target) {
    if (!initialized_) return false;
    
    ROS_INFO("UR5Robot[%s]: move to pose (%.3f, %.3f, %.3f)",
             config_.robot_name.c_str(),
             target.x, target.y, target.z);

    // Phase 2: 通过 RTDE 发送 servoj/movej 指令
    // 或使用 MoveIt 规划后通过 ur_client_library 执行
    return true;
}

bool UR5Robot::move_joints(const std::vector<double>& joint_positions) {
    if (!initialized_) return false;
    ROS_INFO("UR5Robot[%s]: move joints (%zu DOF)", 
             config_.robot_name.c_str(), joint_positions.size());
    return true;
}

bool UR5Robot::move_cartesian_path(const std::vector<Pose>& path) {
    for (const auto& pose : path) {
        if (!move_pose(pose)) return false;
    }
    return true;
}

bool UR5Robot::grasp(double force) {
    ROS_INFO("UR5Robot[%s]: grasp (force=%.1f N, via Modbus/GPIO)", 
             config_.robot_name.c_str(), force);
    // UR5 夹爪通常通过 Modbus TCP 或 GPIO 控制
    return true;
}

bool UR5Robot::release() {
    ROS_INFO("UR5Robot[%s]: release gripper", config_.robot_name.c_str());
    return true;
}

Pose UR5Robot::get_current_pose() {
    // Phase 2: 从 RTDE 读取实际位姿
    return Pose{};
}

JointState UR5Robot::get_joint_state() {
    JointState js;
    js.stamp = ros::Time::now();
    return js;
}

Wrench UR5Robot::get_force() {
    // UR5 RTDE 提供 TCP force 数据
    return Wrench{};
}

bool UR5Robot::is_moving() {
    return false;  // Phase 2: 通过速度判断
}

bool UR5Robot::emergency_stop() {
    ROS_WARN("UR5Robot[%s]: EMERGENCY STOP (speedj 0)", config_.robot_name.c_str());
    return true;
}

bool UR5Robot::clear_error() {
    ROS_INFO("UR5Robot[%s]: clearing safety fault", config_.robot_name.c_str());
    return true;
}

bool UR5Robot::connectRTDE() {
    ROS_INFO("UR5Robot[%s]: RTDE connecting to %s:%d",
             config_.robot_name.c_str(),
             config_.ip_address.c_str(), config_.port);
    // Phase 2: RTDE handshake
    return true;
}

bool UR5Robot::disconnectRTDE() {
    ROS_INFO("UR5Robot[%s]: RTDE disconnecting", config_.robot_name.c_str());
    return true;
}

// ============================================================
// 插件注册 —— 展示 Registry 扩展性
// ============================================================
REGISTER_ROBOT(ur5, [](const RobotConfig& cfg) {
    return std::make_unique<UR5Robot>();
});

extern "C" void plugin_register() {
    ROS_INFO("UR5Robot plugin: register function called");
}

} // namespace robot
} // namespace drgs
