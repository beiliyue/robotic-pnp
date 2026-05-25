/**
 * test_plugin_loader.cpp — PluginLoader 单元测试
 *
 * 评估: 插件发现、加载、注册回调的正确性
 */

#include <gtest/gtest.h>
#include "drgs/plugin/plugin_loader.h"
#include "drgs/robot/robot_registry.h"
#include <fstream>

using namespace drgs::plugin;
using namespace drgs::robot;

/// 空目录
TEST(PluginLoaderTest, EmptyDirectory) {
    PluginLoader loader;
    int count = loader.loadAll("/tmp/non_existent_dir_xyz");
    EXPECT_EQ(count, 0);
}

/// 加载前/后 Registry 状态
TEST(PluginLoaderTest, NoPluginsRegistryState) {
    RobotRegistry::instance().clear();
    EXPECT_EQ(RobotRegistry::instance().size(), 0);
}

/// 模拟注册（直接注册，模拟插件行为）
TEST(PluginLoaderTest, ManualRegistration) {
    RobotRegistry::instance().clear();

    // 模拟插件注册行为
    RobotRegistry::instance().registerRobot("test_plugin", [](const RobotConfig& cfg) {
        return nullptr;  // 模拟注册但创建失败
    });

    EXPECT_TRUE(RobotRegistry::instance().hasType("test_plugin"));

    // 创建应返回 nullptr（工厂返回 null）
    auto robot = RobotRegistry::instance().create("test_plugin", RobotConfig{});
    EXPECT_EQ(robot, nullptr);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
