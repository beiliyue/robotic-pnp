#ifndef DRGS_CAMERA_INTERFACE_H
#define DRGS_CAMERA_INTERFACE_H

/**
 * ============================================================
 * CameraInterface — 相机抽象接口
 *
 * 统一所有 RGB-D 相机接入，支持：
 *   - RealSense D435/D455
 *   - Kinect Azure/Azure Kinect DK
 *   - ZED / ZED 2 / ZED 2i
 *   - USB Camera (V4L2)
 *
 * 设计思想同 RobotInterface，通过 CameraRegistry 注册。
 * ============================================================
 */

#include <string>
#include <memory>
#include <unordered_map>
#include <opencv2/core.hpp>
#include <ros/time.h>

namespace drgs {
namespace camera {

/// 相机内参
struct CameraIntrinsics {
    double fx = 0.0, fy = 0.0;
    double cx = 0.0, cy = 0.0;
    double width = 640, height = 480;
    double k1 = 0.0, k2 = 0.0, p1 = 0.0, p2 = 0.0;  // 畸变系数

    bool valid() const { return fx > 0 && fy > 0; }
};

/// 一帧数据（RGB + Depth + 点云）
struct CameraFrame {
    cv::Mat color;           // RGB 图像 (CV_8UC3)
    cv::Mat depth;           // 深度图 (CV_16UC1 或 CV_32FC1, mm/m)
    cv::Mat pointcloud;      // 可选：点云 (CV_32FC3)
    CameraIntrinsics intrinsics;
    double timestamp = 0.0;
    int frame_id = 0;
};

/// 相机配置
struct CameraConfig {
    std::string camera_type;   // "realsense", "kinect", "zed", "usb"
    int device_id = 0;         // USB 设备号
    std::string serial_number; // 序列号
    int width = 640;
    int height = 480;
    int fps = 30;
    bool enable_color = true;
    bool enable_depth = true;
    std::unordered_map<std::string, std::string> extra;
};

class CameraInterface {
public:
    virtual ~CameraInterface() = default;

    /// 打开相机
    virtual bool open(const CameraConfig& config) = 0;
    /// 关闭相机
    virtual bool close() = 0;
    /// 检查相机是否打开
    virtual bool is_open() const = 0;

    /// 获取一帧（阻塞）
    virtual CameraFrame get_frame() = 0;
    /// 尝试获取一帧（非阻塞）
    virtual bool try_get_frame(CameraFrame& frame, int timeout_ms = 10) = 0;

    /// 获取相机参数
    virtual CameraConfig get_config() const = 0;
    /// 设置相机参数（运行时）
    virtual bool set_param(const std::string& param, double value) = 0;

    /// 获取相机类型
    virtual std::string get_camera_type() const = 0;
};

} // namespace camera
} // namespace drgs

#endif // DRGS_CAMERA_INTERFACE_H
