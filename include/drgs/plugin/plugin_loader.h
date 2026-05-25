#ifndef DRGS_PLUGIN_LOADER_H
#define DRGS_PLUGIN_LOADER_H

/**
 * ============================================================
 * PluginLoader — 动态库插件加载器
 *
 * 扫描指定目录下的 .so 文件，通过 dlopen 加载，
 * 查找 plugin_register 符号并调用，完成插件注册。
 *
 * 支持的插件类型：
 *   - 机器人插件 (*_robot_plugin.so)
 *   - 相机插件 (*_camera_plugin.so)
 *   - 检测后端插件 (*_detection_plugin.so)
 *
 * 使用方式：
 *   PluginLoader loader;
 *   loader.loadAll("/usr/local/lib/drgs/plugins");
 * ============================================================
 */

#include <string>
#include <vector>
#include <memory>
#include <dlfcn.h>
#include <ros/ros.h>

namespace drgs {
namespace plugin {

class PluginLoader {
public:
    PluginLoader() = default;
    ~PluginLoader();

    /// 从目录加载所有 .so 插件
    /// @param plugin_dir 插件目录路径
    /// @return 成功加载的插件数量
    int loadAll(const std::string& plugin_dir);

    /// 加载单个 .so 文件
    /// @param so_path 完整路径
    /// @return true 加载成功
    bool loadSingle(const std::string& so_path);

    /// 卸载所有插件
    void unloadAll();

    /// 获取已加载插件数量
    size_t loadedCount() const { return handles_.size(); }

    /// 获取失败的插件列表
    std::vector<std::string> getFailedPlugins() const { return failed_; }

private:
    std::vector<void*> handles_;        // dlopen handles
    std::vector<std::string> lib_paths_; // 已加载的库路径
    std::vector<std::string> failed_;    // 加载失败的库路径

    PluginLoader(const PluginLoader&) = delete;
    PluginLoader& operator=(const PluginLoader&) = delete;
};

} // namespace plugin
} // namespace drgs

#endif // DRGS_PLUGIN_LOADER_H
