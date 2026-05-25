/**
 * test_integration.cpp — 集成测试
 *
 * 模拟完整的抓取流程：
 *   Registry → Create Robot → Move → Grasp → Release
 *
 * 评估: 多模块协作、流程完整性
 */

#include <gtest/gtest.h>
#include "drgs/robot/robot_interface.h"
#include "drgs/robot/robot_registry.h"
#include "drgs/concurrent/lockfree_ring_buffer.h"
#include "drgs/concurrent/thread_safe_queue.h"

using namespace drgs::robot;
using namespace drgs::concurrent;

// ==================== 可记录行为的模拟机器人 ====================

class TraceRobot : public RobotInterface {
public:
    std::vector<std::string> trace;

    bool init(const RobotConfig&) override { 
        trace.push_back("init");
        return true; 
    }
    bool stop() override { 
        trace.push_back("stop");
        return true; 
    }
    bool calibrate() override { 
        trace.push_back("calibrate");
        return true; 
    }

    bool move_pose(const Pose& target) override {
        trace.push_back("move_pose:" + std::to_string(target.x) + "," + std::to_string(target.y));
        return true;
    }
    bool move_joints(const std::vector<double>& j) override {
        trace.push_back("move_joints");
        return true;
    }
    bool move_cartesian_path(const std::vector<Pose>& path) override {
        trace.push_back("move_cartesian_path:" + std::to_string(path.size()) + "pts");
        return true;
    }

    bool grasp(double force) override {
        trace.push_back("grasp:" + std::to_string(force));
        return true;
    }
    bool release() override {
        trace.push_back("release");
        return true;
    }

    Pose get_current_pose() override {
        trace.push_back("get_current_pose");
        return {0.5, 0.3, 0.2, 0, 0, 0, 1};
    }
    JointState get_joint_state() override { return {}; }
    Wrench get_force() override { return {}; }
    bool is_moving() override { return false; }
    bool emergency_stop() override { trace.push_back("estop"); return true; }
    bool clear_error() override { trace.push_back("clear_error"); return true; }

    std::string get_robot_type() const override { return "trace_robot"; }
    int get_dof() const override { return 6; }
    double get_max_payload() const override { return 1.0; }
};

// ==================== 测试用例 ====================

/// 完整的抓取流程
TEST(IntegrationTest, FullGraspPipeline) {
    RobotRegistry::instance().clear();

    // 注册
    RobotRegistry::instance().registerRobot("trace", [](const RobotConfig& cfg) {
        return std::make_unique<TraceRobot>();
    });

    // 创建
    RobotConfig cfg;
    cfg.robot_name = "int_test";
    auto robot = RobotRegistry::instance().create("trace", cfg);
    ASSERT_NE(robot, nullptr);

    // 获取 TraceRobot 指针以检查 trace
    auto* trace_robot = dynamic_cast<TraceRobot*>(robot.get());
    ASSERT_NE(trace_robot, nullptr);

    // === 模拟抓取流程 ===

    // 1. 移动到预抓取位姿
    Pose pregrasp;
    pregrasp.x = 0.6; pregrasp.y = 0.0; pregrasp.z = 0.3;
    pregrasp.qw = 1.0;
    EXPECT_TRUE(robot->move_pose(pregrasp));

    // 2. 获取当前位姿（验证 get_current_pose）
    auto current = robot->get_current_pose();
    EXPECT_DOUBLE_EQ(current.x, 0.5);
    EXPECT_DOUBLE_EQ(current.y, 0.3);

    // 3. 执行抓取
    EXPECT_TRUE(robot->grasp(10.0));

    // 4. 释放
    EXPECT_TRUE(robot->release());

    // 验证调用顺序
    auto& t = trace_robot->trace;
    ASSERT_GE(t.size(), 4);
    EXPECT_EQ(t[0], "init");
    EXPECT_TRUE(t[1].find("move_pose:0.6,0.0") != std::string::npos || 
                t[1] == "move_pose:0.600000,0.000000");
    EXPECT_EQ(t[t.size() - 2], "grasp:10.000000");
    EXPECT_EQ(t[t.size() - 1], "release");

    // 输出 trace
    std::cout << "\n=== Integration Trace ===" << std::endl;
    for (size_t i = 0; i < t.size(); i++) {
        std::cout << "  " << i << ": " << t[i] << std::endl;
    }
}

/// 多机器人协作场景
TEST(IntegrationTest, MultiRobotCoordination) {
    RobotRegistry::instance().clear();

    // 注册两个机器人
    RobotRegistry::instance().registerRobot("robot_a", [](const RobotConfig& cfg) {
        return std::make_unique<TraceRobot>();
    });
    RobotRegistry::instance().registerRobot("robot_b", [](const RobotConfig& cfg) {
        return std::make_unique<TraceRobot>();
    });

    // 同时创建
    auto robot_a = RobotRegistry::instance().create("robot_a", RobotConfig{});
    auto robot_b = RobotRegistry::instance().create("robot_b", RobotConfig{});
    ASSERT_NE(robot_a, nullptr);
    ASSERT_NE(robot_b, nullptr);

    // 独立操作
    Pose pose_a, pose_b;
    pose_a.x = 0.5; pose_b.x = 0.3;
    EXPECT_TRUE(robot_a->move_pose(pose_a));
    EXPECT_TRUE(robot_b->move_pose(pose_b));

    auto* trace_a = dynamic_cast<TraceRobot*>(robot_a.get());
    auto* trace_b = dynamic_cast<TraceRobot*>(robot_b.get());

    EXPECT_EQ(trace_a->trace[1], trace_b->trace[1]);  // 都是 move_pose
    EXPECT_NE(trace_a->trace[1], "move_pose:0.300000,0.000000");  // A 是 0.5
}

/// 紧急停止 + 恢复
TEST(IntegrationTest, SafetyAndRecovery) {
    RobotRegistry::instance().clear();

    RobotRegistry::instance().registerRobot("safe", [](const RobotConfig& cfg) {
        return std::make_unique<TraceRobot>();
    });

    auto robot = RobotRegistry::instance().create("safe", RobotConfig{});
    ASSERT_NE(robot, nullptr);

    // 急停
    EXPECT_TRUE(robot->emergency_stop());
    EXPECT_TRUE(robot->clear_error());

    // 急停后可以继续操作
    robot->move_pose(Pose{});
    robot->grasp(5.0);

    auto* trace = dynamic_cast<TraceRobot*>(robot.get());
    bool has_estop = false, has_clear = false, has_grasp = false;
    for (const auto& step : trace->trace) {
        if (step == "estop") has_estop = true;
        if (step == "clear_error") has_clear = true;
        if (step.find("grasp") != std::string::npos) has_grasp = true;
    }
    EXPECT_TRUE(has_estop);
    EXPECT_TRUE(has_clear);
    EXPECT_TRUE(has_grasp);
}

/// 错误处理：创建失败
TEST(IntegrationTest, FailedCreation) {
    RobotRegistry::instance().clear();

    // 注册一个会失败的工厂
    RobotRegistry::instance().registerRobot("failing", [](const RobotConfig& cfg) {
        return nullptr;  // 工厂返回空
    });

    auto robot = RobotRegistry::instance().create("failing", RobotConfig{});
    EXPECT_EQ(robot, nullptr);  // 创建失败
}

/// 边缘情况：空配置
TEST(IntegrationTest, EmptyConfig) {
    RobotRegistry::instance().clear();

    RobotRegistry::instance().registerRobot("empty_cfg", [](const RobotConfig& cfg) {
        return std::make_unique<TraceRobot>();
    });

    // 使用默认配置创建
    auto robot = RobotRegistry::instance().create("empty_cfg", RobotConfig{});
    ASSERT_NE(robot, nullptr);

    // 默认配置下仍可正常使用
    EXPECT_TRUE(robot->move_pose(Pose{}));
    EXPECT_TRUE(robot->grasp(0.0));
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
