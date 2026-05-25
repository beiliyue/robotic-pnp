#ifndef DRGS_UR5_ROBOT_H
#define DRGS_UR5_ROBOT_H

/**
 * ============================================================
 * UR5Robot — UR5 机器人插件
 *
 * 展示 Registry 的可扩展性：完全不同的机器人硬件，
 * 通过统一的 RobotInterface 接入系统。
 *
 * UR5 通信方式: ur_rtde (TCP) 或 ur_client_library
 * 与 Baxter 的区别：
 *   - 6 自由度（非 7）
 *   - 使用 RTDE 协议（非 ROS Service IK）
 *   - 更大的负载和速度
 * ============================================================
 */

#include "drgs/robot/robot_interface.h"
#include "drgs/robot/robot_registry.h"

namespace drgs {
namespace robot {

class UR5Robot : public RobotInterface {
public:
    UR5Robot() = default;
    ~UR5Robot() override;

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

    std::string get_robot_type() const override { return "ur5"; }
    int get_dof() const override { return 6; }
    double get_max_payload() const override { return 5.0; }

private:
    // RTDE 通信（Phase 2 实现）
    bool connectRTDE();
    bool disconnectRTDE();

    RobotConfig config_;
    bool initialized_ = false;
    bool connected_ = false;

    // UR5 专有状态
    std::vector<double> joint_offsets_ = {0.0, -1.57, 0.0, -1.57, 0.0, 0.0};
};

} // namespace robot
} // namespace drgs

#endif // DRGS_UR5_ROBOT_H
