cmake_minimum_required(VERSION 3.10)
project(drgs)

# ============================================================
# 构建模式
# ============================================================
option(DRGS_BUILD_TESTS "Build unit/benchmark tests" ON)
option(DRGS_BUILD_BAXTER "Build Baxter robot plugin" ON)
option(DRGS_BUILD_UR5 "Build UR5 robot plugin" ON)
option(DRGS_USE_MOVEIT "Use MoveIt for motion planning" OFF)
option(DRGS_USE_TRACIK "Use TRAC-IK for IK solving" ON)
option(DRGS_CAMERA_REALSENSE "Build Realsense camera plugin" OFF)
option(DRGS_CAMERA_USB "Build USB camera plugin" OFF)
option(DRGS_COVERAGE "Enable code coverage" OFF)

# ============================================================
# 语言标准
# ============================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ============================================================
# Catkin 初始化
# ============================================================
find_package(catkin REQUIRED COMPONENTS
    roscpp
    rospy
    std_msgs
    geometry_msgs
    sensor_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
    actionlib
    actionlib_msgs
    message_generation
)

# ---- 可选依赖 ----
if(DRGS_BUILD_BAXTER)
    find_package(baxter_core_msgs QUIET)
    find_package(baxter_interface QUIET)
endif()

if(DRGS_BUILD_UR5)
    find_package(ur_msgs QUIET)
    find_package(ur_client_library QUIET)
endif()

if(DRGS_USE_MOVEIT)
    find_package(moveit_core QUIET)
    find_package(moveit_ros_planning_interface QUIET)
endif()

find_package(OpenCV QUIET)
find_package(Eigen3 REQUIRED)
find_package(BehaviorTree REQUIRED)

# ---- Google Test ----
if(DRGS_BUILD_TESTS)
    find_package(rostest REQUIRED)
    enable_testing()
    find_package(GTest REQUIRED)
endif()

# ---- Coverage ----
if(DRGS_COVERAGE)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage -fprofile-arcs -ftest-coverage")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --coverage")
endif()

# ============================================================
# 自定义消息
# ============================================================
add_message_files(
    FILES
    msg/DetectedObject.msg
    msg/GraspPose.msg
    msg/BTStatus.msg
    msg/RobotState.msg
    msg/ServoStatus.msg
)

add_service_files(
    FILES
    srv/Detect.srv
    srv/PlanMotion.srv
    srv/MovePose.srv
)

add_action_files(
    FILES
    action/ExecuteGrasp.action
)

generate_messages(
    DEPENDENCIES
    std_msgs
    geometry_msgs
    sensor_msgs
    actionlib_msgs
)

# ============================================================
# Catkin 包配置
# ============================================================
catkin_package(
    INCLUDE_DIRS
        include
        ${EIGEN3_INCLUDE_DIR}
    LIBRARIES
        drgs_core
        ${PROJECT_NAME}_robot_baxter
        ${PROJECT_NAME}_robot_ur5
    CATKIN_DEPENDS
        roscpp
        std_msgs
        geometry_msgs
        sensor_msgs
        tf2
        tf2_ros
        actionlib
    DEPENDS
        Eigen3
        OpenCV
        BehaviorTree
)

# ============================================================
# 公共头文件目录
# ============================================================
include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
    ${BehaviorTree_INCLUDE_DIRS}
)

# ============================================================
# 核心库：drgs_core
# ============================================================
set(DRGS_CORE_SRC
    src/registry/robot_registry.cpp
    src/registry/camera_registry.cpp
    src/registry/detection_registry.cpp
    src/registry/plugin_loader.cpp
    src/concurrent/lockfree_ring_buffer.cpp
    src/concurrent/thread_safe_queue.cpp
)

add_library(drgs_core SHARED ${DRGS_CORE_SRC})
target_link_libraries(drgs_core
    ${catkin_LIBRARIES}
    ${OpenCV_LIBRARIES}
    ${BehaviorTree_LIBRARIES}
)
target_compile_features(drgs_core PUBLIC cxx_std_17)

# 安装头文件
install(DIRECTORY include/
    DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

# ============================================================
# Baxter 机器人插件
# ============================================================
if(DRGS_BUILD_BAXTER)
    add_library(${PROJECT_NAME}_robot_baxter SHARED
        src/robots/baxter/baxter_robot.cpp
    )
    target_link_libraries(${PROJECT_NAME}_robot_baxter
        drgs_core
        ${catkin_LIBRARIES}
    )
    target_compile_definitions(${PROJECT_NAME}_robot_baxter PRIVATE
        DRGS_BUILD_BAXTER
    )
    install(TARGETS ${PROJECT_NAME}_robot_baxter
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}/drgs/plugins
    )
endif()

# ============================================================
# UR5 机器人插件
# ============================================================
if(DRGS_BUILD_UR5)
    add_library(${PROJECT_NAME}_robot_ur5 SHARED
        src/robots/ur5/ur5_robot.cpp
    )
    target_link_libraries(${PROJECT_NAME}_robot_ur5
        drgs_core
        ${catkin_LIBRARIES}
    )
    target_compile_definitions(${PROJECT_NAME}_robot_ur5 PRIVATE
        DRGS_BUILD_UR5
    )
    install(TARGETS ${PROJECT_NAME}_robot_ur5
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}/drgs/plugins
    )
endif()

# ============================================================
# 可执行节点
# ============================================================
add_executable(drgs_scheduler_node
    src/nodes/scheduler_node.cpp
)
target_link_libraries(drgs_scheduler_node
    drgs_core
    ${catkin_LIBRARIES}
    ${BehaviorTree_LIBRARIES}
)
add_dependencies(drgs_scheduler_node ${${PROJECT_NAME}_EXPORTED_TARGETS})
install(TARGETS drgs_scheduler_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

add_executable(drgs_detection_node
    src/nodes/detection_node.cpp
)
target_link_libraries(drgs_detection_node
    drgs_core
    ${catkin_LIBRARIES}
)
install(TARGETS drgs_detection_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# ============================================================
# 测试
# ============================================================
if(DRGS_BUILD_TESTS)
    # ---- 1. Registry 单元测试 ----
    catkin_add_gtest(test_robot_registry
        tests/test_robot_registry.cpp
    )
    target_link_libraries(test_robot_registry
        drgs_core
        ${catkin_LIBRARIES}
        ${GTEST_LIBRARIES}
        ${rostest_LIBRARIES}
    )

    # ---- 2. 并发工具测试 ----
    catkin_add_gtest(test_lockfree_queue
        tests/test_lockfree_queue.cpp
    )
    target_link_libraries(test_lockfree_queue
        drgs_core
        ${catkin_LIBRARIES}
        ${GTEST_LIBRARIES}
    )

    # ---- 3. 插件加载测试 ----
    catkin_add_gtest(test_plugin_loader
        tests/test_plugin_loader.cpp
    )
    target_link_libraries(test_plugin_loader
        drgs_core
        ${catkin_LIBRARIES}
        ${GTEST_LIBRARIES}
    )

    # ---- 4. 性能基准测试 ----
    catkin_add_gtest(test_benchmark
        tests/test_benchmark.cpp
    )
    target_link_libraries(test_benchmark
        drgs_core
        ${catkin_LIBRARIES}
        ${GTEST_LIBRARIES}
    )

    # ---- 5. Camera Registry 测试 ----
    catkin_add_gtest(test_camera_registry
        tests/test_camera_registry.cpp
    )
    target_link_libraries(test_camera_registry
        drgs_core
        ${catkin_LIBRARIES}
        ${GTEST_LIBRARIES}
    )

    # ---- 6. 集成测试 (Mock Robot) ----
    catkin_add_gtest(test_integration
        tests/test_integration.cpp
    )
    target_link_libraries(test_integration
        drgs_core
        ${catkin_LIBRARIES}
        ${GTEST_LIBRARIES}
    )
endif()

# ============================================================
# 安装其他资源
# ============================================================
install(DIRECTORY bt/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/bt
)
install(DIRECTORY launch/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
install(DIRECTORY config/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
