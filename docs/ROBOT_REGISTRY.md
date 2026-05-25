# Robot Registry 插件系统：robot.py → C++ 精确重构

## 从 Baxter 独家 Python 类到通用 C++ 插件架构

---

# 第一章：为什么需要 Registry？

## 1.1 baxter-pnp 的问题

看 `hardware/robot.py` — 它就是一个普通的 Python 类：

```python
class Robot:
    def __init__(self, workspace_limits=None, limb='right', verbose=True):
        self.limb = limb
        self._limb = baxter_interface.Limb(self.limb)      # ← 硬编码 Baxter
        self._gripper = baxter_interface.Gripper(self.limb) # ← 硬编码 Baxter
        rospy.init_node("pick_and_place")                   # ← 全局只能一个 Node
```

**三个问题**：
1. `baxter_interface.Limb` 直接写在类里 — 换成 UR5 需要改源码
2. `rospy.init_node` 在构造函数里 — 多机器人需要多 Node，冲突
3. 没有"配置"概念 — 参数散落在各方法里

## 1.2 DRGS 的目标

```
目标: 让以下代码能工作
──────────────────────────────────────────────────
auto cfg = loadRobotConfig("config/robots/ur5.yaml");
//               ↑ 改 YAML 就能换机器人类型
auto robot = RobotRegistry::instance().create(cfg.robot_type, cfg);
//               ↑ 不知道具体是 Baxter 还是 UR5
robot->move_pose(target);   // ← 接口统一
robot->grasp(10.0);         // ← 接口统一
```

---

# 第二章：robot.py → 抽象接口 逐行映射

## 2.1 Robot 类到 RobotInterface

```python
# robot.py 的全部方法                              → DRGS RobotInterface 纯虚方法
────────────────────────────────────────────────────────────────────────────────
class Robot:                                      class RobotInterface:
    def __init__(self, limb, ws_limits, verbose):      RobotInterface() = default;
    # 初始化 limb/gripper/rospy                        构造不做事，init() 里做

    def connect(self):                            → virtual bool init(const RobotConfig&) = 0;
        # 验证 robot enabled                         // 对应 robot.py: RobotEnable
        # 建立 IK Service 代理                       // 对应 robot.py: IKService Proxy
        # wait_for_service(5.0)                      // 对应 robot.py: wait

    def _ik_request(self, pose):                  → bool solveIK(Pose, vector<double>&)
        # SolvePositionIKRequest                      // 不在接口中，是 BaxterRobot 私有方法
        # resp_seeds != RESULT_INVALID                 // 因为 UR5/Franka 的 IK 不同

    def move_to(self, pose, timeout=15.0):        → virtual bool move_pose(const Pose&) = 0;
        # angles = _ik_request(pose)                   // Baxter 内部调 solveIK
        # limb.move_to_joint_positions(angles)         // 其他机器人可能有不同方式

    def move_joints(self, angles, timeout):       → virtual bool move_joints(vector<double>) = 0;

    def close_gripper(self):                      → virtual bool grasp(double force) = 0;
        # gripper.close()
        # rospy.sleep(1.0)

    def open_gripper(self):                       → virtual bool release() = 0;
        # gripper.open()
        # rospy.sleep(1.0)

    def current_pose(self):                       → virtual Pose get_current_pose() = 0;
        # limb.endpoint_pose()

    def get_force(self):                          → virtual Wrench get_force() = 0;
        # limb.endpoint_effort()['force']

    def go_home(self):                            → 通过 move_joints(config.home_joints)
        # limb.move_to_neutral()

    def calibrate_gripper(self):                  → virtual bool calibrate() = 0;
        # gripper.calibrate()
```

## 2.2 已实现的 C++ 代码 (baxter_robot.cpp:148-177)

`robot.py` 的 `_ik_request()` → `baxter_robot.cpp` 的 `solveIK()`：

```python
# robot.py:50-76
def _ik_request(self, pose):                    # BaxterRobot.cpp:148-177
    hdr = Header(stamp=rospy.Time.now(),        # srv.request.pose_stamp[0].header
                 frame_id='base')                #   .frame_id = "base"
    ikreq = SolvePositionIKRequest()             # baxter_core_msgs::SolvePositionIK srv
    ikreq.pose_stamp.append(                     # srv.request.pose_stamp.resize(1)
        PoseStamped(header=hdr, pose=pose))      # srv.request.pose_stamp[0].pose = ros_pose
    resp = self._iksvc(ikreq)                    # ik_service_.call(srv)
    resp_seeds = struct.unpack(                  # srv.response.result_type[0] != 
        '<%dB' % len(resp.result_type),            #   RESULT_INVALID
        resp.result_type)                         #
    if resp_seeds[0] != RESULT_INVALID:           # if (result_valid) {
        return dict(zip(                           #   for (size_t i = 0; ...)
            resp.joints[0].name,                   #     joint_angles.push_back(
            resp.joints[0].position))              #       srv.response.joints[0].position[i]
                                                   #   return true;
```

**关键差异**：Python 返回 `dict(name→angle)`，C++ 返回 `vector<double>`。因为 `move_joints()` 在 C++ 端也接受 `vector<double>`，不需要字典。

---

# 第三章：Registry 架构

## 3.1 三 Registry 系统

```
baxter-pnp:                             DRGS:
Robot 类直接依赖 Baxter SDK              Registry 解耦三个维度
                                        ┌──────────────┐  ┌──────────────┐  ┌──────────────┐
                                        │ RobotRegistry │  │CameraRegistry│  │DetectRegistry│
                                        │               │  │              │  │              │
                                        │ baxter        │  │realsense     │  │onnx          │
                                        │ ur5           │  │kinect        │  │tensorrt      │
                                        │ franka        │  │zed           │  │rknn          │
                                        │ xarm          │  │usb_camera    │  │pytorch       │
                                        └──────────────┘  └──────────────┘  └──────────────┘
```

**已实现**：`robot_registry.h` (163 行) + `camera_registry.h` (79 行) + `detection_registry.h` (69 行)

## 3.2 RobotRegistry 核心代码 (robot_registry.h:76-115)

```cpp
class RobotRegistry {
    using FactoryFunc = std::function<
        std::unique_ptr<RobotInterface>(const RobotConfig&)>;
    
    static RobotRegistry& instance();         // C++11 线程安全 Singleton

    // 插件在 dlopen 时调用此方法注册自己
    bool registerRobot(const std::string& type, FactoryFunc factory);

    // 外部通过此方法创建机器人实例（自动调用 init）
    std::unique_ptr<RobotInterface> create(
        const std::string& type, 
        const RobotConfig& config);

    std::vector<std::string> listTypes() const;
    bool hasType(const std::string& type) const;
    size_t size() const;
    void clear();  // 测试用
};
```

**registerRobot 调用** — 由插件在全局静态区自动执行：

```cpp
// baxter_robot.cpp:200-205（文件末尾）
REGISTER_ROBOT(baxter, [](const RobotConfig& cfg) {
    return std::make_unique<BaxterRobot>();
});
```

展开后等价于：

```cpp
namespace {
struct RegisterHelper_baxter {
    RegisterHelper_baxter() {
        RobotRegistry::instance().registerRobot("baxter", [](auto& cfg) {
            return make_unique<BaxterRobot>();
        });
    }
} _reg_helper_baxter;  // ← 全局静态对象, dlopen 时自动构造
}
```

## 3.3 create() 的生命周期 (robot_registry.h:83-102)

```
create("baxter", config)
  │
  ├── 1. lock_guard<mutex>  (线程安全)
  ├── 2. factories_.find("baxter")  (哈希查找, O(1))
  ├── 3. factory(config) → unique_ptr<RobotInterface>
  │       └── BaxterRobot 构造
  ├── 4. robot->init(config)
  │       └── 对应 robot.py 的 connect()
  │           - 创建 IK client
  │           - wait_for_service
  ├── 5. return robot
  │
  └── 异常路径:
      - 类型不存在 → 打印所有可用类型, return nullptr
      - factory 返回 null → return nullptr
      - init() 失败 → return nullptr
```

---

# 第四章：PluginLoader — dlopen 动态加载

## 4.1 加载流程 (plugin_loader.cpp)

```
PluginLoader::loadAll("/usr/lib/drgs/plugins")
  │
  ├── for each *.so in directory:
  │     │
  │     ├── dlopen(so_path, RTLD_LAZY | RTLD_LOCAL)
  │     │     │
  │     │     ├── 加载 .so 到进程地址空间
  │     │     ├── 执行全局静态对象的构造函数
  │     │     │     └── RegisterHelper_baxter::RegisterHelper_baxter()
  │     │     │           └── RobotRegistry::instance().registerRobot("baxter", ...)
  │     │     │
  │     │     └── 可选: dlsym("plugin_register") 显式注册入口
  │     │
  │     ├── 成功 → 记录 dlopen handle
  │     └── 失败 → dlerror() 打印原因, 记录失败列表
```

## 4.2 baxter-pnp 没有的 — 为什么需要 dlopen？

```
baxter-pnp:                              DRGS:
pip install baxter_interface              cmake 编译 BaxterRobot.so
修改 robot.py 里引用的类名                cmake 编译 UR5Robot.so
运行                                     PluginLoader 运行时扫描目录
                                        config/robots/ur5.yaml 改一行配置
                                        就能换机器人
                                        
如果是单机器人场景: 这个优势不明显        多厂家机器人产线:
                                          换机器人 = 改 YAML 的一行 + 更换 .so
                                          不改 C++、不重新编译
```

---

# 第五章：已实现的测试验证

## 5.1 测试用例对照 (test_robot_registry.cpp)

```cpp
TEST_F(RobotRegistryTest, RegisterAndCreate) {
    // 模拟: 等价于 dlopen 加载 baxter_robot.so
    RobotRegistry::instance().registerRobot("mock", [...] {
        return make_unique<MockRobot>();
    });
    EXPECT_TRUE(RobotRegistry::instance().hasType("mock"));
    
    RobotConfig cfg;
    auto robot = RobotRegistry::instance().create("mock", cfg);
    EXPECT_NE(robot, nullptr);
    EXPECT_TRUE(robot->init_called);
}

TEST_F(RobotRegistryTest, ConcurrentRegistration) {
    // 10 个线程同时注册
    for (int i = 0; i < 10; i++) {
        threads.emplace_back([i]() {
            RobotRegistry::instance().registerRobot(
                "type_" + to_string(i), [...] { ... });
        });
    }
    // 全部成功后 size == 10
    EXPECT_EQ(RobotRegistry::instance().size(), 10);
}
```

## 5.2 覆盖情况

| 测试 | 覆盖场景 | 行数 |
|------|---------|------|
| RegisterAndCreate | 正常注册+创建 | 验证同 pnp.py 的 `Robot()` 实例化 |
| DuplicateRegistration | 重复注册拒绝 | 同类型不能注册两次 |
| CreateUnknownType | 未知类型返回 nullptr | `Registry::create("nonexistent")` 安全处理 |
| MultipleTypes | baxter+ur5+franka 共存 | 验证多机器人可共存 |
| ConcurrentRegistration | 10 线程并发 | 线程安全的 Singleton |
| RobotFunctionality | move_pose/grasp 调用 | 验证接口可正常运行 |

---

# 附录：文件清单

```
Robot Registry 相关文件:
═══════════════════════════════════════════════════════════════════
include/drgs/robot/robot_interface.h     (159行) ← 抽象接口, robot.py 方法映射
include/drgs/robot/robot_registry.h      (163行) ← Singleton + Factory + REGISTER_ROBOT
include/drgs/plugin/plugin_loader.h       (67行) ← dlopen 封装
include/drgs/camera/camera_interface.h    (88行) ← CameraInterface (同模式)
include/drgs/camera/camera_registry.h     (79行) ← CameraRegistry
include/drgs/detection/detection_interface.h (106行) ← DetectionInterface
include/drgs/detection/detection_registry.h  (69行) ← DetectionRegistry

src/robots/baxter/baxter_robot.h         (84行)
src/robots/baxter/baxter_robot.cpp      (198行) ← robot.py 的精确 C++ 移植
src/robots/ur5/ur5_robot.h              (69行)
src/robots/ur5/ur5_robot.cpp           (138行) ← 扩展性证明
src/registry/robot_registry.cpp         (11行)  ← (空, 模板实现在 .h)
src/registry/plugin_loader.cpp          (88行)  ← dlopen + dlsym
src/registry/camera_registry.cpp         (4行)

tests/test_robot_registry.cpp          (194行) ← 7 个测试用例
tests/test_plugin_loader.cpp            (47行) ← dlopen 测试
tests/test_camera_registry.cpp          (61行) ← Camera Registry 测试
```
