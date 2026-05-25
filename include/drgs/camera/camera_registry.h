#ifndef DRGS_CAMERA_REGISTRY_H
#define DRGS_CAMERA_REGISTRY_H

#include "drgs/camera/camera_interface.h"
#include <functional>
#include <unordered_map>
#include <memory>
#include <mutex>

namespace drgs {
namespace camera {

class CameraRegistry {
public:
    using FactoryFunc = std::function<std::unique_ptr<CameraInterface>(const CameraConfig&)>;

    static CameraRegistry& instance() {
        static CameraRegistry reg;
        return reg;
    }

    bool registerCamera(const std::string& type, FactoryFunc factory) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (factories_.find(type) != factories_.end()) return false;
        factories_[type] = std::move(factory);
        ROS_INFO("CameraRegistry: registered camera type '%s'", type.c_str());
        return true;
    }

    std::unique_ptr<CameraInterface> create(const std::string& type, const CameraConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = factories_.find(type);
        if (it == factories_.end()) {
            ROS_ERROR("CameraRegistry: unknown camera type '%s'", type.c_str());
            return nullptr;
        }
        auto cam = it->second(config);
        if (!cam || !cam->open(config)) return nullptr;
        return cam;
    }

    std::vector<std::string> listTypes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::string> types;
        for (const auto& [t, _] : factories_) types.push_back(t);
        return types;
    }

    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return factories_.size();
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        factories_.clear();
    }

private:
    CameraRegistry() = default;
    mutable std::mutex mutex_;
    std::unordered_map<std::string, FactoryFunc> factories_;
};

#define REGISTER_CAMERA(type_name, factory_func)                               \
    namespace {                                                                \
    struct RegisterCamera_##type_name {                                        \
        RegisterCamera_##type_name() {                                         \
            ::drgs::camera::CameraRegistry::instance().registerCamera(         \
                #type_name, factory_func                                       \
            );                                                                 \
        }                                                                      \
    } _reg_cam_##type_name;                                                    \
    }

} // namespace camera
} // namespace drgs

#endif // DRGS_CAMERA_REGISTRY_H
