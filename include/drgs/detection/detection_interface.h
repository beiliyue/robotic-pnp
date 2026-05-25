#ifndef DRGS_DETECTION_INTERFACE_H
#define DRGS_DETECTION_INTERFACE_H

/**
 * ============================================================
 * DetectionInterface — 检测推理后端抽象接口
 *
 * 统一不同推理框架的接入，支持：
 *   - PyTorch (LibTorch)
 *   - ONNX Runtime
 *   - TensorRT
 *   - RKNN (Rockchip NPU)
 *
 * 边缘部署策略：
 *   - Jetson Orin: TensorRT INT8/FP16
 *   - RK3588: RKNN
 *   - x86_64 + GPU: TensorRT FP16
 *   - CPU only: ONNX Runtime
 * ============================================================
 */

#include <string>
#include <vector>
#include <memory>
#include <unordered_map>
#include <opencv2/core.hpp>
#include <chrono>

#include "drgs/robot/robot_interface.h"

namespace drgs {
namespace detection {

/// 2D 检测框
struct BoundingBox {
    float x = 0.0f, y = 0.0f;        // 中心点 (归一化 0-1)
    float w = 0.0f, h = 0.0f;        // 宽高 (归一化 0-1)
    float confidence = 0.0f;          // 置信度
    int class_id = -1;
    std::string class_name;
};

/// 抓取位姿
struct GraspHypothesis {
    drgs::robot::Pose pose;           // 抓取位姿
    float width = 0.0f;               // 夹爪宽度 (m)
    float quality = 0.0f;             // 质量分
    BoundingBox bbox;                 // 对应检测框
};

/// 检测结果
struct DetectionResult {
    std::vector<GraspHypothesis> grasps;  // 候选抓取位姿
    double inference_time_ms = 0.0;       // 推理耗时
    int frame_id = 0;
    double timestamp = 0.0;
};

/// 检测配置
struct DetectionConfig {
    std::string backend_type;               // "pytorch", "onnx", "tensorrt", "rknn"
    std::string model_path;                 // 模型文件路径
    std::string model_name;                 // 模型名称（日志用）
    float confidence_threshold = 0.5f;      // 置信度阈值
    float nms_threshold = 0.45f;            // NMS 阈值
    int batch_size = 1;
    int input_width = 640;
    int input_height = 640;
    bool use_fp16 = false;                  // FP16 推理（TensorRT）
    int device_id = 0;                      // GPU/NPU 设备 ID
    std::unordered_map<std::string, std::string> extra;
};

class DetectionInterface {
public:
    virtual ~DetectionInterface() = default;

    /// 加载模型
    virtual bool load_model(const DetectionConfig& config) = 0;
    /// 卸载模型
    virtual bool unload_model() = 0;
    /// 模型是否加载完成
    virtual bool is_loaded() const = 0;

    /// 单帧推理
    virtual DetectionResult infer(const cv::Mat& rgb, const cv::Mat& depth) = 0;

    /// 批量推理
    virtual std::vector<DetectionResult> infer_batch(
        const std::vector<cv::Mat>& rgbs,
        const std::vector<cv::Mat>& depths
    ) = 0;

    /// 模型预热
    virtual bool warm_up(int num_iters = 10) = 0;

    /// 获取推理后端类型
    virtual std::string get_backend_type() const = 0;
    /// 获取平均推理延迟
    virtual double get_avg_inference_time_ms() const = 0;
};

} // namespace detection
} // namespace drgs

#endif // DRGS_DETECTION_INTERFACE_H
