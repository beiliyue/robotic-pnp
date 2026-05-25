#include "drgs/plugin/plugin_loader.h"
#include <filesystem>
#include <algorithm>

namespace fs = std::filesystem;

namespace drgs {
namespace plugin {

PluginLoader::~PluginLoader() {
    unloadAll();
}

int PluginLoader::loadAll(const std::string& plugin_dir) {
    ROS_INFO("PluginLoader: scanning directory '%s'", plugin_dir.c_str());
    int count = 0;

    if (!fs::exists(plugin_dir)) {
        ROS_WARN("PluginLoader: directory '%s' does not exist", plugin_dir.c_str());
        return 0;
    }

    for (const auto& entry : fs::directory_iterator(plugin_dir)) {
        if (!entry.is_regular_file()) continue;
        auto path = entry.path();
        if (path.extension() != ".so") continue;

        if (loadSingle(path.string())) {
            count++;
        }
    }

    ROS_INFO("PluginLoader: loaded %d plugins from '%s'", count, plugin_dir.c_str());
    return count;
}

bool PluginLoader::loadSingle(const std::string& so_path) {
    // 已经加载过则跳过
    if (std::find(lib_paths_.begin(), lib_paths_.end(), so_path) != lib_paths_.end()) {
        ROS_DEBUG("PluginLoader: '%s' already loaded, skipping", so_path.c_str());
        return true;
    }

    // dlopen
    void* handle = dlopen(so_path.c_str(), RTLD_LAZY | RTLD_LOCAL);
    if (!handle) {
        ROS_ERROR("PluginLoader: dlopen failed for '%s': %s", so_path.c_str(), dlerror());
        failed_.push_back(so_path);
        return false;
    }

    // 查找 plugin_register 符号
    using RegisterFunc = void (*)();
    auto register_func = reinterpret_cast<RegisterFunc>(
        dlsym(handle, "plugin_register")
    );

    if (register_func) {
        ROS_INFO("PluginLoader: calling plugin_register() in '%s'", so_path.c_str());
        register_func();
    } else {
        // 部分插件可能没有显式注册函数（使用静态注册宏）
        ROS_DEBUG("PluginLoader: no plugin_register symbol in '%s',"
                  " assuming static registration", so_path.c_str());
    }

    handles_.push_back(handle);
    lib_paths_.push_back(so_path);
    ROS_INFO("PluginLoader: loaded '%s'", so_path.c_str());
    return true;
}

void PluginLoader::unloadAll() {
    ROS_INFO("PluginLoader: unloading %zu plugins", handles_.size());

    for (auto it = handles_.rbegin(); it != handles_.rend(); ++it) {
        if (*it) {
            dlclose(*it);
        }
    }

    handles_.clear();
    lib_paths_.clear();
    failed_.clear();
}

} // namespace plugin
} // namespace drgs
