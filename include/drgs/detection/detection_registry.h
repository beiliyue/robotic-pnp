#ifndef DRGS_DETECTION_REGISTRY_H
#define DRGS_DETECTION_REGISTRY_H

#include "drgs/detection/detection_interface.h"
#include <functional>
#include <unordered_map>
#include <memory>
#include <mutex>

namespace drgs {
namespace detection {

class DetectionRegistry {
public:
    using FactoryFunc = std::function<std::unique_ptr<DetectionInterface>(const DetectionConfig&)>;

    static DetectionRegistry& instance() {
        static DetectionRegistry reg;
        return reg;
    }

    bool registerBackend(const std::string& type, FactoryFunc factory) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (factories_.find(type) != factories_.end()) return false;
        factories_[type] = std::move(factory);
        ROS_INFO("DetectionRegistry: registered backend '%s'", type.c_str());
        return true;
    }

    std::unique_ptr<DetectionInterface> create(const std::string& type, const DetectionConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = factories_.find(type);
        if (it == factories_.end()) return nullptr;
        auto det = it->second(config);
        if (!det || !det->load_model(config)) return nullptr;
        return det;
    }

    std::vector<std::string> listTypes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::string> types;
        for (const auto& [t, _] : factories_) types.push_back(t);
        return types;
    }

    size_t size() const { std::lock_guard<std::mutex> lock(mutex_); return factories_.size(); }
    void clear() { std::lock_guard<std::mutex> lock(mutex_); factories_.clear(); }

private:
    DetectionRegistry() = default;
    mutable std::mutex mutex_;
    std::unordered_map<std::string, FactoryFunc> factories_;
};

#define REGISTER_DETECTION_BACKEND(type_name, factory_func)                     \
    namespace {                                                                \
    struct RegisterDetect_##type_name {                                        \
        RegisterDetect_##type_name() {                                         \
            ::drgs::detection::DetectionRegistry::instance().registerBackend(  \
                #type_name, factory_func                                       \
            );                                                                 \
        }                                                                      \
    } _reg_det_##type_name;                                                    \
    }

} // namespace detection
} // namespace drgs

#endif // DRGS_DETECTION_REGISTRY_H
