#ifndef DRGS_ROBOT_REGISTRY_H
#define DRGS_ROBOT_REGISTRY_H

/**
 * ============================================================
 * RobotRegistry — 机器人注册表（Singleton）
 *
 * 核心功能：
 *   1. 机器人类型注册（由插件在加载时调用）
 *   2. 根据类型名称创建机器人实例
 *   3. 列出所有已注册类型
 *
 * 设计模式：
 *   - Singleton：全局唯一的注册表
 *   - Factory Method：每个类型关联一个工厂函数
 *   - Plugin：通过动态库 .so 注册
 *
 * 使用示例：
 *   auto robot = RobotRegistry::instance().create("ur5", config);
 *   robot->move_pose(target_pose);
 *
 * 注册示例（在插件 .cpp 中）：
 *   REGISTER_ROBOT(baxter, [](const RobotConfig& cfg) {
 *       return std::make_unique<BaxterRobot>(cfg);
 *   });
 * ============================================================
 */

#include "drgs/robot/robot_interface.h"
#include <functional>
#include <unordered_map>
#include <vector>
#include <memory>
#include <mutex>
#include <string>
#include <iostream>

namespace drgs {
namespace robot {

class RobotRegistry {
public:
    /// 工厂函数类型：接收配置，返回机器人实例
    using FactoryFunc = std::function<std::unique_ptr<RobotInterface>(const RobotConfig&)>;

    /// 获取全局单例
    static RobotRegistry& instance() {
        static RobotRegistry reg;
        return reg;
    }

    /// 注册机器人类型 —— 由插件在初始化时调用
    /// @param type  类型标识，如 "baxter", "ur5", "franka", "xarm"
    /// @param factory 工厂函数
    /// @return true 注册成功, false 类型已存在
    bool registerRobot(const std::string& type, FactoryFunc factory) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (factories_.find(type) != factories_.end()) {
            ROS_WARN("RobotRegistry: type '%s' already registered, skipping.", type.c_str());
            return false;
        }
        factories_[type] = std::move(factory);
        ROS_INFO("RobotRegistry: registered robot type '%s'", type.c_str());
        return true;
    }

    /// 创建机器人实例
    /// @param type   类型标识
    /// @param config 机器人配置
    /// @return 机器人实例指针，失败返回 nullptr
    std::unique_ptr<RobotInterface> create(const std::string& type, const RobotConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = factories_.find(type);
        if (it == factories_.end()) {
            ROS_ERROR("RobotRegistry: unknown robot type '%s'. Available types: %s",
                      type.c_str(), listTypesString().c_str());
            return nullptr;
        }
        auto robot = it->second(config);
        if (!robot) {
            ROS_ERROR("RobotRegistry: factory for '%s' returned null", type.c_str());
            return nullptr;
        }
        if (!robot->init(config)) {
            ROS_ERROR("RobotRegistry: robot '%s' init failed", type.c_str());
            return nullptr;
        }
        ROS_INFO("RobotRegistry: created robot '%s' (type: %s)", config.robot_name.c_str(), type.c_str());
        return robot;
    }

    /// 列出所有已注册类型
    std::vector<std::string> listTypes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::string> types;
        types.reserve(factories_.size());
        for (const auto& [type, _] : factories_) {
            types.push_back(type);
        }
        return types;
    }

    /// 检查类型是否已注册
    bool hasType(const std::string& type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return factories_.find(type) != factories_.end();
    }

    /// 获取注册数量
    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return factories_.size();
    }

    /// 清空所有注册（用于测试）
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        factories_.clear();
    }

private:
    RobotRegistry() = default;
    ~RobotRegistry() = default;
    RobotRegistry(const RobotRegistry&) = delete;
    RobotRegistry& operator=(const RobotRegistry&) = delete;

    std::string listTypesString() const {
        std::string s;
        for (const auto& [type, _] : factories_) {
            if (!s.empty()) s += ", ";
            s += type;
        }
        return s.empty() ? "(none)" : s;
    }

    mutable std::mutex mutex_;
    std::unordered_map<std::string, FactoryFunc> factories_;
};

// ============================================================
// 便捷注册宏 —— 在插件 .cpp 文件中使用
//
// 用法:
//   REGISTER_ROBOT(baxter, [](const RobotConfig& cfg) {
//       return std::make_unique<BaxterRobot>(cfg);
//   });
// ============================================================
#define REGISTER_ROBOT(type_name, factory_func)                              \
    namespace {                                                              \
    struct RegisterHelper_##type_name {                                      \
        RegisterHelper_##type_name() {                                       \
            ::drgs::robot::RobotRegistry::instance().registerRobot(          \
                #type_name, factory_func                                     \
            );                                                               \
            ROS_INFO("REGISTER_ROBOT: %s registered", #type_name);          \
        }                                                                    \
    } _reg_helper_##type_name;                                               \
    }

} // namespace robot
} // namespace drgs

#endif // DRGS_ROBOT_REGISTRY_H
