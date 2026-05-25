# DRGS — Distributed Robotic Grasping System

基于 baxter-pnp (https://github.com/skumra/baxter-pnp) 重构的分布式视觉抓取系统。

## 项目路线

```
baxter-pnp (Python/ROS1/F Baxter)           ← 原始仓库，保留原封不动
    ↓ 重构
DRGS Phase 1 (C++17/ROS1/多机器人)          ← 当前代码
DRGS Phase 2 (+ BehaviorTree + Visual Servo)  ← 计划
DRGS Phase 3 (+ 多线程Pipeline + 多后端)       ← 计划
DRGS Phase 4 (+ Web Monitor + 边缘部署)       ← 计划
```

## 目录结构

```
baxter-pnp-master/               ← 原始代码（未改动）
├── hardware/robot.py            ← Baxter Robot 类（移植来源）
├── tasks/pnp.py                 ← Pick & Place FSM 流程（BT 来源）
├── tasks/calibrate.py           ← 标定流程
├── utils/transforms.py          ← 坐标变换工具
├── run_pnp.py / run_calibration.py  ← 入口
│
└── baxter-pnp-master/           ← 因解压产生的嵌套（实际就在本目录）
    │
    ├── include/drgs/            ← Phase 1 核心接口
    │   ├── robot/               ← RobotInterface + RobotRegistry
    │   ├── camera/              ← CameraInterface + CameraRegistry
    │   ├── detection/           ← DetectionInterface + DetectionRegistry
    │   ├── concurrent/           ← LockFreeRingBuffer + ThreadSafeQueue
    │   └── plugin/              ← PluginLoader (dlopen)
    │
    ├── src/
    │   ├── registry/            ← Registry 实现 + PluginLoader
    │   ├── robots/
    │   │   ├── baxter/          ← BaxterRobot 插件（REGISTER_ROBOT）
    │   │   └── ur5/             ← UR5Robot 插件（扩展性证明）
    │   ├── nodes/               ← ROS1 节点框架
    │   └── concurrent/          ← 并发工具实现
    │
    ├── tests/                   ← GTest 测试套件
    │   ├── test_robot_registry.cpp    ← Registry 单元 + 并发测试
    │   ├── test_lockfree_queue.cpp    ← 队列功能 + 性能基准
    │   ├── test_benchmark.cpp         ← 系统性能基准测试
    │   ├── test_plugin_loader.cpp     ← 插件加载测试
    │   ├── test_camera_registry.cpp   ← Camera Registry 测试
    │   └── test_integration.cpp       ← 集成测试（抓取流程）
    │
    ├── bt/grasp_behavior.xml    ← 抓取行为树（移植 pnp.py）
    ├── launch/drgs_system.launch  ← ROS1 启动文件
    ├── config/drgs_params.yaml  ← 全局配置
    ├── scripts/build_and_test.sh  ← 构建/测试/覆盖率脚本
    │
    ├── docs/
    │   └── interview_qa.md      ← 秋招面试题库（28 题）
    │
    ├── CMakeLists.txt           ← Catkin 构建
    ├── package.xml              ← ROS1 包描述
    └── README.md                ← 本文件
```

## 构建

```bash
# 1. 放到 catkin workspace
cp -r . ~/catkin_ws/src/drgs

# 2. 编译
cd ~/catkin_ws
catkin_make --only-pkg drgs

# 3. 运行测试
catkin_make run_tests_drgs
```

或使用一键脚本：
```bash
./scripts/build_and_test.sh
```

## baxter-pnp → DRGS 映射速查

| baxter-pnp (Python) | DRGS Phase 1 (C++) | 文件 |
|---|---|---|
| `Robot.connect()` | `RobotInterface::init()` | `robot_interface.h:75` |
| `Robot.move_to(pose)` | `RobotInterface::move_pose()` | `robot_interface.h:80` |
| `Robot.close_gripper()` | `RobotInterface::grasp()` | `robot_interface.h:87` |
| `Robot.open_gripper()` | `RobotInterface::release()` | `robot_interface.h:89` |
| `Robot._ik_request()` | `BaxterRobot::solveIK()` | `baxter_robot.cpp:143` |
| `pick()` 流程 | BT `Sequence` | `grasp_behavior.xml:37-68` |
| while 循环 FSM | `RetryUntilSuccessful` | `grasp_behavior.xml:34` |
| 文件 IPC (.npy) | ROS1 Service | 设计文档 5.2 |
