/**
 * test_camera_registry.cpp — CameraRegistry 单元测试
 *
 * 评估: 相机注册表功能、多类型支持
 */

#include <gtest/gtest.h>
#include "drgs/camera/camera_interface.h"
#include "drgs/camera/camera_registry.h"

using namespace drgs::camera;

class MockCamera : public CameraInterface {
public:
    bool opened = false;
    bool open(const CameraConfig& config) override { opened = true; return true; }
    bool close() override { opened = false; return true; }
    bool is_open() const override { return opened; }
    CameraFrame get_frame() override { return {}; }
    bool try_get_frame(CameraFrame& frame, int timeout_ms) override { return false; }
    CameraConfig get_config() const override { return {}; }
    bool set_param(const std::string& p, double v) override { return true; }
    std::string get_camera_type() const override { return "mock_camera"; }
};

TEST(CameraRegistryTest, RegisterAndCreate) {
    CameraRegistry::instance().clear();

    CameraRegistry::instance().registerCamera("mock_cam", [](const CameraConfig& cfg) {
        return std::make_unique<MockCamera>();
    });

    ASSERT_EQ(CameraRegistry::instance().size(), 1);

    CameraConfig cfg;
    auto cam = CameraRegistry::instance().create("mock_cam", cfg);
    ASSERT_NE(cam, nullptr);
    EXPECT_TRUE(cam->is_open());
}

TEST(CameraRegistryTest, MultipleCameras) {
    CameraRegistry::instance().clear();

    CameraRegistry::instance().registerCamera("realsense", [](const CameraConfig& cfg) {
        return std::make_unique<MockCamera>();
    });
    CameraRegistry::instance().registerCamera("kinect", [](const CameraConfig& cfg) {
        return std::make_unique<MockCamera>();
    });

    EXPECT_EQ(CameraRegistry::instance().size(), 2);

    auto types = CameraRegistry::instance().listTypes();
    EXPECT_NE(std::find(types.begin(), types.end(), "realsense"), types.end());
    EXPECT_NE(std::find(types.begin(), types.end(), "kinect"), types.end());
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
