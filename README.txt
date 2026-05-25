DRGS — Distributed Robotic Grasping System
============================================

基于 baxter-pnp (https://github.com/skumra/baxter-pnp) 重构的分布式视觉抓取系统。
从单机器人 Baxter Python demo 重构为多机器人 C++ 工业级框架。


目录结构
--------

baxter-pnp/                   ← 原始 baxter-pnp 代码（保留未改，503 行）
  hardware/robot.py            Robot 类
  tasks/pnp.py                 PickAndPlace FSM 流程
  utils/transforms.py          坐标变换工具
  run_pnp.py / run_calibration.py  入口文件

drgs/                         ← DRGS 重构代码（3222 行代码 + 4500 行文档）
  include/drgs/
    robot/
      robot_interface.h        抽象接口（18 个纯虚方法）
      robot_registry.h         Singleton + Factory + REGISTER_ROBOT 宏
    plugin/plugin_loader.h     dlopen 动态库加载器
    camera/                    CameraInterface + CameraRegistry
    detection/                 DetectionInterface + DetectionRegistry
    concurrent/                LockFreeRingBuffer + ThreadSafeQueue

  src/
    robots/
      baxter/baxter_robot      — BaxterRobot 插件（robot.py 的精确 C++ 移植）
      ur5/ur5_robot            — UR5Robot 插件（扩展性证明）
    registry/                   Registry 实现
    nodes/                      ROS1 节点框架

  tests/                       6 个 GTest 套件（1121 行）
    test_robot_registry        注册/创建/并发/安全测试
    test_lockfree_queue        无锁队列功能+性能基准
    test_benchmark             系统性能基准
    test_integration           集成测试
    test_plugin_loader         dlopen 加载测试
    test_camera_registry       Camera Registry 测试

  bt/grasp_behavior.xml       行为树定义（替代 pnp.py 的 FSM）
  launch/drgs_system.launch   ROS1 启动文件
  config/drgs_params.yaml     全局配置

  docs/
    SYSTEM_DESIGN.md           baxter-pnp 文件→DRGS 精确映射
    ROBOT_REGISTRY.md          robot.py 10 个方法→C++ 逐行映射
    BT_DESIGN.md               pnp.py pick/approach/retract→BT 节点
    VISUAL_SERVO.md            _approach() 力监控→闭环视觉伺服
    TASK_SCHEDULER.md          numpy 文件 IPC→C++ 任务队列
    interview_qa.md            秋招面试题库（28 题）

  scripts/build_and_test.sh   一键构建+测试+覆盖率


baxter-pnp → DRGS 核心变化
--------------------------

robot.py → RobotInterface + BaxterRobot
  - 7 个方法映射到 18 个纯虚接口
  - _ik_request() → solveIK() 已精确移植
  - REGISTER_ROBOT 宏实现插件化注册

pnp.py run() → BehaviorTree.CPP
  - while+FSM → ReactiveSequence + RetryUntilSuccessful
  - 文件 IPC (npy) → ROS2 Service
  - 阻塞轮询 → cv.wait 非阻塞

_approach() → VisualServoRefine
  - 开环 step+force → 闭环 PID 视觉伺服
  - 主线程 while → BT StatefulSafeActionNode


代码统计
--------

              行数    文件数
DRGS 代码      3222    32
DRGS 文档      4500     5
原始 baxter-pnp  503     7
总计           8225    44


构建
----

cd ~/catkin_ws/src
git clone https://github.com/beiliyue/robotic-pnp.git
catkin_make --only-pkg drgs
catkin_make run_tests_drgs
