/**
 * detection_node.cpp — 检测服务节点
 *
 * Phase 2 完整实现，当前为框架 stub。
 *
 * 职责:
 *   - 加载检测模型 (ONNX/TensorRT/RKNN)
 *   - 提供 Detect 服务
 *   - 发布检测结果到 /grasp/detected_object
 *   - 记录推理延迟
 */

#include <ros/ros.h>
#include "drgs/detection/detection_registry.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "drgs_detection");
    ros::NodeHandle nh;

    ROS_INFO("DRGS Detection Node: initializing...");

    std::string backend;
    nh.param("backend", backend, std::string("onnx"));

    if (DetectionRegistry::instance().hasType(backend)) {
        ROS_INFO("Detection: backend '%s' registered", backend.c_str());
    } else {
        ROS_WARN("Detection: backend '%s' not registered", backend.c_str());
    }

    // Phase 2: 加载模型 + 启动 Detect Service
    // Phase 3: 多后端推理 + 延迟监控

    ROS_INFO("DRGS Detection Node: ready");
    ros::spin();

    return 0;
}
