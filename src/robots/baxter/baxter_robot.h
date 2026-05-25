#ifndef DRGS_BAXTER_ROBOT_H
#define DRGS_BAXTER_ROBOT_H

/**
 * ============================================================
 * BaxterRobot — Baxter 机器人插件
 *
 * 从 baxter-pnp/hardware/robot.py 移植到 C++。
 * 继承 RobotInterface，通过 Registry 注册。
 *
 * 关键移植点：
 *   robot.py 的 connect()     → init()
 *   robot.py 的 _ik_request() → 使用 moveit/TRAC-IK（Phase 2）
 *   robot.py 的 move_to()     → move_pose()
 *   robot.py 的 close/open    → grasp()/release()
 *   robot.py 的 get_force()   → get_force()
 * ============================================================
 */

#include "drgs/robot/robot_interface.h"
#include "drgs/robot/robot_registry.h"

#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <sensor_msgs/JointState.h>

// Baxter SDK （编译时可选）
#if defined(DRGS_BUILD_BAXTER)
#include <baxter_core_msgs/SolvePositionIK.h>
#include <baxter_interface.h>
#endif

namespace drgs {
namespace robot {

class BaxterRobot : public RobotInterface {
public:
    BaxterRobot() = default;
    ~BaxterRobot() override;

    // ---- RobotInterface ----
    bool init(const RobotConfig& config) override;
    bool stop() override;
    bool calibrate() override;

    bool move_pose(const Pose& target) override;
    bool move_joints(const std::vector<double>& joint_positions) override;
    bool move_cartesian_path(const std::vector<Pose>& path) override;

    bool grasp(double force = 0.0) override;
    bool release() override;

    Pose get_current_pose() override;
    JointState get_joint_state() override;
    Wrench get_force() override;
    bool is_moving() override;

    bool emergency_stop() override;
    bool clear_error() override;

    std::string get_robot_type() const override { return "baxter"; }
    int get_dof() const override { return 7; }
    double get_max_payload() const override { return 2.2; }

private:
    // IK 请求（移植自 robot.py 的 _ik_request）
    bool solveIK(const Pose& target, std::vector<double>& joint_angles);

    RobotConfig config_;
    bool initialized_ = false;
    std::string limb_;  // "left" or "right"

#if defined(DRGS_BUILD_BAXTER)
    // Baxter SDK 对象（移植自 robot.py）
    // 注：baxter_interface 是 Python 库，C++ 版本用 ROS Service
    ros::ServiceClient ik_service_;
    ros::Publisher joint_cmd_pub_;
#endif
};

} // namespace robot
} // namespace drgs

#endif // DRGS_BAXTER_ROBOT_H
