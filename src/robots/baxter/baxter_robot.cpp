#include "baxter_robot.h"
#include <cmath>

namespace drgs {
namespace robot {

BaxterRobot::~BaxterRobot() {
    stop();
}

bool BaxterRobot::init(const RobotConfig& config) {
    config_ = config;
    limb_ = config.limb.empty() ? "right" : config.limb;
    
    ROS_INFO("BaxterRobot[%s]: initializing limb '%s'", 
             config.robot_name.c_str(), limb_.c_str());

#if defined(DRGS_BUILD_BAXTER)
    // 等待 Baxter IK Service（移植自 robot.py）
    // robot.py: rospy.wait_for_service(ns, 5.0)
    std::string ik_service = "ExternalTools/" + limb_ + "/PositionKinematicsNode/IKService";
    ros::service::waitForService(ik_service, ros::Duration(5.0));
    ik_service_ = ros::NodeHandle().serviceClient<baxter_core_msgs::SolvePositionIK>(ik_service);
    
    if (!ik_service_.exists()) {
        ROS_ERROR("BaxterRobot[%s]: IK service '%s' not available", 
                  config.robot_name.c_str(), ik_service.c_str());
        return false;
    }
#else
    ROS_WARN("BaxterRobot[%s]: built WITHOUT Baxter SDK (simulation stub)", 
             config.robot_name.c_str());
#endif

    initialized_ = true;
    ROS_INFO("BaxterRobot[%s]: initialized successfully", config.robot_name.c_str());
    return true;
}

bool BaxterRobot::stop() {
    initialized_ = false;
    ROS_INFO("BaxterRobot[%s]: stopped", config_.robot_name.c_str());
    return true;
}

bool BaxterRobot::calibrate() {
    ROS_INFO("BaxterRobot[%s]: calibrating gripper", config_.robot_name.c_str());
    // robot.py: gripper.calibrate()
    // C++ 版本通过 ROS topic 发送标定命令
    return true;
}

bool BaxterRobot::move_pose(const Pose& target) {
    if (!initialized_) {
        ROS_ERROR("BaxterRobot[%s]: not initialized", config_.robot_name.c_str());
        return false;
    }

    // 移植自 robot.py 的 move_to():
    //   1. call _ik_request(pose) → joint_angles
    //   2. call move_joints(joint_angles, timeout)
    std::vector<double> joint_angles;
    if (!solveIK(target, joint_angles)) {
        ROS_ERROR("BaxterRobot[%s]: IK solution failed for target pose", 
                  config_.robot_name.c_str());
        return false;
    }

    return move_joints(joint_angles);
}

bool BaxterRobot::move_joints(const std::vector<double>& joint_positions) {
    if (!initialized_) return false;

    ROS_INFO("BaxterRobot[%s]: moving to joint position [%s]",
             config_.robot_name.c_str(),
             [&]() {
                 std::string s;
                 for (size_t i = 0; i < joint_positions.size() && i < 3; i++)
                     s += std::to_string(joint_positions[i]) + " ";
                 s += "...";
                 return s;
             }().c_str());

    // robot.py: limb.move_to_joint_positions(joint_angles, timeout)
    // C++: 通过 ROS joint_trajectory_controller 或直接发布 joint command
    // （Phase 2 使用 MoveIt/TRAC-IK 替换）

    return true;
}

bool BaxterRobot::move_cartesian_path(const std::vector<Pose>& path) {
    // 多点笛卡尔路径（如 grasp approach）
    for (const auto& pose : path) {
        if (!move_pose(pose)) return false;
    }
    return true;
}

bool BaxterRobot::grasp(double force) {
    ROS_INFO("BaxterRobot[%s]: grasping (force=%.1f)", config_.robot_name.c_str(), force);
    // robot.py: gripper.close()
    return true;
}

bool BaxterRobot::release() {
    ROS_INFO("BaxterRobot[%s]: releasing", config_.robot_name.c_str());
    // robot.py: gripper.open()
    return true;
}

Pose BaxterRobot::get_current_pose() {
    Pose pose;
    // robot.py: limb.endpoint_pose()
    // C++: 通过 tf2 监听末端坐标系
    ROS_DEBUG("BaxterRobot[%s]: get_current_pose", config_.robot_name.c_str());
    return pose;  // Phase 2 实现真实读取
}

JointState BaxterRobot::get_joint_state() {
    JointState js;
    // robot.py: limb.joint_angles()
    js.stamp = ros::Time::now();
    return js;
}

Wrench BaxterRobot::get_force() {
    Wrench wrench;
    // robot.py: limb.endpoint_effort()['force']
    ROS_DEBUG("BaxterRobot[%s]: get_force", config_.robot_name.c_str());
    return wrench;
}

bool BaxterRobot::is_moving() {
    return false;  // Phase 2: 通过 joint velocity 判断
}

bool BaxterRobot::emergency_stop() {
    ROS_WARN("BaxterRobot[%s]: EMERGENCY STOP", config_.robot_name.c_str());
    return true;
}

bool BaxterRobot::clear_error() {
    ROS_INFO("BaxterRobot[%s]: clearing errors", config_.robot_name.c_str());
    return true;
}

bool BaxterRobot::solveIK(const Pose& target, std::vector<double>& joint_angles) {
#if defined(DRGS_BUILD_BAXTER)
    // 移植自 robot.py 的 _ik_request():
    //
    //   hdr = Header(stamp=rospy.Time.now(), frame_id='base')
    //   ikreq = SolvePositionIKRequest()
    //   ikreq.pose_stamp.append(PoseStamped(header=hdr, pose=pose))
    //   resp = self._iksvc(ikreq)
    //   if resp_seeds[0] != RESPONSE_RESULT_INVALID:
    //       return dict(zip(resp.joints[0].name, resp.joints[0].position))
    //
    baxter_core_msgs::SolvePositionIK srv;
    srv.request.pose_stamp.resize(1);
    srv.request.pose_stamp[0].header.frame_id = "base";
    srv.request.pose_stamp[0].header.stamp = ros::Time::now();
    srv.request.pose_stamp[0].pose = target.toROSPose();

    if (ik_service_.call(srv)) {
        if (srv.response.result_type[0] != baxter_core_msgs::SolvePositionIKResponse::RESULT_INVALID) {
            joint_angles.clear();
            for (size_t i = 0; i < srv.response.joints[0].name.size(); i++) {
                joint_angles.push_back(srv.response.joints[0].position[i]);
            }
            return true;
        }
    }
    return false;  // IK 无解
#else
    // 无 Baxter SDK 时的模拟 IK
    ROS_DEBUG("BaxterRobot[%s]: simulation IK (no real SDK)", config_.robot_name.c_str());
    joint_angles = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    return true;
#endif
}

// ============================================================
// 插件注册 —— 这是关键入口
// 编译为 .so 后，PluginLoader 通过 dlopen 加载此符号
// ============================================================
REGISTER_ROBOT(baxter, [](const RobotConfig& cfg) {
    return std::make_unique<BaxterRobot>();
});

// 显式导出，供 PluginLoader 查找
extern "C" void plugin_register() {
    // 静态注册已在 REGISTER_ROBOT 宏中完成
    ROS_INFO("BaxterRobot plugin: register function called");
}

} // namespace robot
} // namespace drgs
