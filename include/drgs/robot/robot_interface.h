#ifndef DRGS_ROBOT_INTERFACE_H
#define DRGS_ROBOT_INTERFACE_H

/**
 * ============================================================
 * RobotInterface — 机器人抽象接口
 *
 * 所有机器人插件必须继承此类并实现全部纯虚方法。
 * 通过 RobotRegistry 注册，实现"机器人无关"设计。
 *
 * 设计思想：
 *   - 面向接口编程，而非面向实现
 *   - 每个机器人一个 .so 插件，动态加载
 *   - 新增机器人不需修改核心调度代码
 *
 * 从 baxter-pnp 移植说明:
 *   - robot.py 的 connect()        → init()
 *   - robot.py 的 move_to()        → move_pose()
 *   - robot.py 的 close_gripper()  → grasp()
 *   - robot.py 的 open_gripper()   → release()
 *   - robot.py 的 current_pose()   → get_current_pose()
 *   - robot.py 的 get_force()      → get_force()
 *   - robot.py 的 go_home()        → move_joints(home) 通过配置
 *   - robot.py 的 _ik_request()    → 独立到 MotionPlanner
 * ============================================================
 */

#include <string>
#include <vector>
#include <memory>
#include <unordered_map>
#include <Eigen/Geometry>
#include <ros/time.h>

namespace drgs {
namespace robot {

// ==================== 数据类型 ====================

/// 位姿（位置 + 四元数姿态）
struct Pose {
    double x = 0.0, y = 0.0, z = 0.0;          // 位置 (m)
    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0; // 四元数

    Eigen::Vector3d position() const { return {x, y, z}; }
    Eigen::Quaterniond orientation() const { return {qw, qx, qy, qz}; }

    void setPosition(const Eigen::Vector3d& p) { x = p.x(); y = p.y(); z = p.z(); }
    void setOrientation(const Eigen::Quaterniond& q) {
        qx = q.x(); qy = q.y(); qz = q.z(); qw = q.w();
    }

    /// 转 ROS geometry_msgs::Pose
    geometry_msgs::Pose toROSPose() const;
    /// 从 ROS geometry_msgs::Pose 构造
    static Pose fromROSPose(const geometry_msgs::Pose& msg);
};

/// 关节状态
struct JointState {
    std::vector<std::string> joint_names;
    std::vector<double> joint_positions;   // rad
    std::vector<double> joint_velocities;  // rad/s
    std::vector<double> joint_efforts;     // N·m
    ros::Time stamp;
};

/// 六维力/力矩
struct Wrench {
    double fx = 0.0, fy = 0.0, fz = 0.0;   // 力 (N)
    double tx = 0.0, ty = 0.0, tz = 0.0;   // 力矩 (N·m)
};

/// 机器人配置 —— 从 YAML/参数服务器加载
struct RobotConfig {
    std::string robot_name;                   // 实例名称, e.g. "baxter_right"
    std::string robot_type;                   // 类型标识, e.g. "baxter", "ur5"
    std::string urdf_path;                    // URDF 文件路径
    std::string ip_address;                   // 机器人 IP (UR5/Franka)
    int port = 0;
    std::string limb = "right";               // Baxter 专用: left/right
    std::vector<double> home_joint_positions; // 归零位姿
    double max_velocity = 0.5;                // m/s
    double max_acceleration = 0.3;            // m/s²
    std::unordered_map<std::string, std::string> extra;  // 扩展字段

    static RobotConfig fromROSNode(ros::NodeHandle& nh, const std::string& prefix);
};

// ==================== 机器人接口 ====================

class RobotInterface {
public:
    virtual ~RobotInterface() = default;

    // ---- 生命周期 ----
    /// 初始化连接 (对应 robot.py 的 connect())
    virtual bool init(const RobotConfig& config) = 0;
    /// 断开连接，释放资源
    virtual bool stop() = 0;
    /// 标定（夹爪/关节）
    virtual bool calibrate() = 0;

    // ---- 运动控制 ----
    /// 笛卡尔空间移动到目标位姿 (对应 robot.py 的 move_to())
    virtual bool move_pose(const Pose& target) = 0;
    /// 关节空间移动到目标角度
    virtual bool move_joints(const std::vector<double>& joint_positions) = 0;
    /// 笛卡尔路径规划（多点）
    virtual bool move_cartesian_path(const std::vector<Pose>& path) = 0;

    // ---- 夹爪控制 ----
    /// 闭合夹爪 (对应 robot.py 的 close_gripper())
    virtual bool grasp(double force = 0.0) = 0;
    /// 张开夹爪 (对应 robot.py 的 open_gripper())
    virtual bool release() = 0;

    // ---- 状态查询 ----
    /// 获取当前末端位姿 (对应 robot.py 的 current_pose())
    virtual Pose get_current_pose() = 0;
    /// 获取关节状态
    virtual JointState get_joint_state() = 0;
    /// 获取末端力 (对应 robot.py 的 get_force())
    virtual Wrench get_force() = 0;
    /// 是否正在运动
    virtual bool is_moving() = 0;

    // ---- 安全 ----
    /// 急停
    virtual bool emergency_stop() = 0;
    /// 清除错误状态
    virtual bool clear_error() = 0;

    // ---- 元数据 ----
    virtual std::string get_robot_type() const = 0;
    virtual int get_dof() const = 0;         // 自由度
    virtual double get_max_payload() const = 0;  // 最大负载 (kg)
};

// ==================== C 风格函数指针接口 ====================
// 用于系统集成或嵌入式场景
// 每个方法对应一个函数指针

typedef void* RobotHandle;

typedef struct {
    bool (*init)(RobotHandle handle, const RobotConfig* config);
    bool (*stop)(RobotHandle handle);
    bool (*move_pose)(RobotHandle handle, const Pose* target);
    bool (*grasp)(RobotHandle handle, double force);
    bool (*release)(RobotHandle handle);
    bool (*get_current_pose)(RobotHandle handle, Pose* out);
    void (*destroy)(RobotHandle handle);
} RobotCVTable;

} // namespace robot
} // namespace drgs

#endif // DRGS_ROBOT_INTERFACE_H
