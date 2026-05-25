/**
 * ============================================================
 * test_robot_registry.cpp
 *
 * RobotRegistry 单元测试
 *
 * 评估指标:
 *   - Registry 注册/创建/查询功能正确性
 *   - 多线程安全 (并发注册)
 *   - 边缘情况 (重复注册、未知类型)
 * ============================================================
 */

#include <gtest/gtest.h>
#include <thread>
#include <chrono>

#include "drgs/robot/robot_interface.h"
#include "drgs/robot/robot_registry.h"

using namespace drgs::robot;

// ==================== Mock Robot ====================

class MockRobot : public RobotInterface {
public:
    bool init_called = false;
    bool stop_called = false;
    bool grasp_called = false;
    Pose last_target;
    std::string type_;
    int dof_ = 6;

    explicit MockRobot(const std::string& type = "mock", int dof = 6) 
        : type_(type), dof_(dof) {}

    bool init(const RobotConfig& config) override {
        init_called = true;
        return true;
    }
    bool stop() override { stop_called = true; return true; }
    bool calibrate() override { return true; }

    bool move_pose(const Pose& target) override {
        last_target = target;
        return true;
    }
    bool move_joints(const std::vector<double>& joints) override { return true; }
    bool move_cartesian_path(const std::vector<Pose>& path) override { return true; }

    bool grasp(double force) override { grasp_called = true; return true; }
    bool release() override { return true; }

    Pose get_current_pose() override { return {}; }
    JointState get_joint_state() override { return {}; }
    Wrench get_force() override { return {}; }
    bool is_moving() override { return false; }

    bool emergency_stop() override { return true; }
    bool clear_error() override { return true; }

    std::string get_robot_type() const override { return type_; }
    int get_dof() const override { return dof_; }
    double get_max_payload() const override { return 1.0; }
};

// ==================== 测试用例 ====================

/// 注册 & 基础创建
TEST(RobotRegistryTest, RegisterAndCreate) {
    RobotRegistry::instance().clear();
    
    // 注册
    bool ok = RobotRegistry::instance().registerRobot("mock", [](const RobotConfig& cfg) {
        return std::make_unique<MockRobot>();
    });
    EXPECT_TRUE(ok);

    // 查询
    EXPECT_TRUE(RobotRegistry::instance().hasType("mock"));
    EXPECT_EQ(RobotRegistry::instance().size(), 1);

    auto types = RobotRegistry::instance().listTypes();
    ASSERT_EQ(types.size(), 1);
    EXPECT_EQ(types[0], "mock");

    // 创建
    RobotConfig cfg;
    cfg.robot_name = "test_robot";
    cfg.robot_type = "mock";
    auto robot = RobotRegistry::instance().create("mock", cfg);
    ASSERT_NE(robot, nullptr);
    EXPECT_TRUE(robot->init_called);
}

/// 重复注册
TEST(RobotRegistryTest, DuplicateRegistration) {
    RobotRegistry::instance().clear();

    RobotRegistry::instance().registerRobot("dup", [](const RobotConfig& cfg) {
        return std::make_unique<MockRobot>();
    });
    bool second = RobotRegistry::instance().registerRobot("dup", [](const RobotConfig& cfg) {
        return std::make_unique<MockRobot>();
    });
    EXPECT_FALSE(second);  // 重复注册应返回 false
    EXPECT_EQ(RobotRegistry::instance().size(), 1);
}

/// 未知类型创建
TEST(RobotRegistryTest, CreateUnknownType) {
    RobotRegistry::instance().clear();
    
    RobotConfig cfg;
    auto robot = RobotRegistry::instance().create("non_existent", cfg);
    EXPECT_EQ(robot, nullptr);  // 应返回 nullptr
}

/// 多机器人注册
TEST(RobotRegistryTest, MultipleTypes) {
    RobotRegistry::instance().clear();

    RobotRegistry::instance().registerRobot("baxter", [](const RobotConfig& cfg) {
        return std::make_unique<MockRobot>("baxter", 7);
    });
    RobotRegistry::instance().registerRobot("ur5", [](const RobotConfig& cfg) {
        return std::make_unique<MockRobot>("ur5", 6);
    });
    RobotRegistry::instance().registerRobot("franka", [](const RobotConfig& cfg) {
        return std::make_unique<MockRobot>("franka", 7);
    });

    ASSERT_EQ(RobotRegistry::instance().size(), 3);

    auto ur5 = RobotRegistry::instance().create("ur5", RobotConfig{});
    ASSERT_NE(ur5, nullptr);
    EXPECT_EQ(ur5->get_robot_type(), "ur5");
    EXPECT_EQ(ur5->get_dof(), 6);
}

/// 并发注册安全性
TEST(RobotRegistryTest, ConcurrentRegistration) {
    RobotRegistry::instance().clear();

    std::vector<std::thread> threads;
    const int N = 10;

    for (int i = 0; i < N; i++) {
        threads.emplace_back([i]() {
            std::string type = "concurrent_" + std::to_string(i);
            RobotRegistry::instance().registerRobot(type, [](const RobotConfig& cfg) {
                return std::make_unique<MockRobot>();
            });
        });
    }

    for (auto& t : threads) {
        t.join();
    }

    EXPECT_EQ(RobotRegistry::instance().size(), N);
}

/// 机器人实际调用
TEST(RobotRegistryTest, RobotFunctionality) {
    RobotRegistry::instance().clear();

    RobotRegistry::instance().registerRobot("mock_fn", [](const RobotConfig& cfg) {
        return std::make_unique<MockRobot>();
    });

    RobotConfig cfg;
    cfg.robot_name = "func_test";
    auto robot = RobotRegistry::instance().create("mock_fn", cfg);

    Pose target;
    target.x = 0.5; target.y = 0.3; target.z = 0.2;
    target.qw = 1.0;

    bool moved = robot->move_pose(target);
    EXPECT_TRUE(moved);

    auto p = robot->get_current_pose();
    EXPECT_DOUBLE_EQ(p.x, 0.0);  // Mock 返回默认值

    robot->grasp(10.0);
    EXPECT_TRUE(robot->grasp_called);
}

// ============================================================
int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
