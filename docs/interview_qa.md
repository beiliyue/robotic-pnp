# DRGS 秋招面试技术题库

## 面向：机器人软件 / Linux C++ / ROS / 边缘AI / 智能制造

---

# 第一部分：项目架构类

## Q1: 介绍你的 DRGS 项目

**面试官意图**：考察项目理解深度、架构设计能力、技术选型理由

**回答框架（2分钟版）**：

> "这个项目的核心目标是把实验室的 Baxter 单机器人抓取 demo 升级为**工业级多机器人分布式视觉抓取系统**。
>
> 关键设计思路是**解耦**——通过三个 Registry（RobotRegistry / CameraRegistry / DetectionRegistry）将机器人硬件、相机硬件、推理后端三个变化维度彻底解耦。新增一个机器人只需要写一个继承 RobotInterface 的 C++ 类，编译成 .so，放到插件目录下，不需要改一行核心代码。
>
> 任务调度方面，我们用 **BehaviorTree.CPP** 替代了传统 FSM，用 RetryUntilSuccessful / Fallback / ReactiveSequence 这些控制节点组合出了可容错的抓取流程。相比 FSM，BT 在状态数增多时仍然可维护，而且 XML 定义的树可以热加载。
>
> 精度方面，我们做了**闭环视觉伺服**——机械臂先移动到预抓取位姿，相机重新检测，计算误差并修正，直到收敛再执行抓取。开环 ±3cm → 闭环 ±5mm。
>
> 系统用 **C++17** 实现，基于 ROS1，使用 PluginLoader + dlopen 实现运行时动态加载。并发方面设计了 LockFree RingBuffer 用于相机→推理的高吞吐传输，ThreadSafe Priority Queue 用于任务调度。"

---

## Q2: 为什么用 Behavior Tree 不用 FSM？（高频题）

**面试官意图**：考察架构选型能力、对 BT/FSM 本质差异的理解

**核心答案（4 个论点）**：

| 论点 | 一句话 | 深入解释 |
|------|--------|---------|
| **可组合性** | BT 节点可任意嵌套组合，FSM 状态转移硬编码 | 新增一个"重试检测"节点，BT 直接在 Fallback 下挂载，FSM 需要为每个状态添加失败转移 |
| **容错天然** | RetryUntilSuccessful + Fallback 自动恢复 | FSM 需要手写每对状态间的失败处理代码 |
| **中断响应** | ReactiveSequence 每次 tick 检查前置条件 | FSM 只能在状态转移点响应中断 |
| **工程维护** | XML 定义树，可热加载 | FSM 代码膨胀后难以追踪所有转移路径 |

**加分回答**：

> "我们项目里有个具体例子——抓取流程有 6 个阶段，每个阶段都可能失败。用 FSM 的话，6 个状态 × 5 种失败类型 = 30 条转移线。用 BT 只需要在 Fallback 下挂 RecoverySequence，增加 1 个组合节点就够了。"

---

## Q3: Registry 模式解决了什么问题？

**面试官意图**：考察设计模式理解、解耦意识

**回答**：

> "Registry 解决的是**多维度组合爆炸**问题。我们的系统涉及三个独立的变化维度：机器人（Baxter/UR5/Franka）、相机（Realsense/Kinect/ZED）、推理后端（PyTorch/ONNX/TensorRT/RKNN）。如果不用 Registry，每增加一个机器人 × 相机 × 后端组合，就要写一遍胶水代码。
>
> Registry 的核心是三层设计：
> 1. **抽象接口**（RobotInterface）定义契约
> 2. **工厂注册**（registerRobot）声明能力
> 3. **运行时创建**（create）按需实例化
>
> 效果是：核心代码 ~5000 行，每新增一个机器人插件 ~300 行，新增机器人的工作量几乎不随已有机器人数量增长。"

---

## Q4: Linux C 风格怎么实现多态？

**面试官意图**：考察对 C 语言的底层理解

**回答**：

> "C 语言没有虚函数，用 struct + function pointer 模拟 vtable：
>
> ```c
> typedef struct {
>     bool (*init)(void* ctx, const RobotConfig* cfg);
>     bool (*move_pose)(void* ctx, const Pose* target);
>     bool (*grasp)(void* ctx, double force);
> } RobotVTable;
>
> // 每个插件导出 vtable
> const RobotVTable* robot_get_vtable();
> ```
>
> 通过 `dlopen` 加载 .so 后，`dlsym` 查找 `robot_get_vtable` 符号拿到函数指针表。context 指针由插件自己 malloc，通过 `opaque handle` 模式封装私有数据。这种方式在嵌入式 RTOS 环境很常见。"

---

# 第二部分：C++ 技术题

## Q5: C++17 的哪些特性用在了这个项目里？

| 特性 | 使用位置 | 为什么用 |
|------|----------|----------|
| `std::optional` | LockFreeRingBuffer::pop() | 优雅表达"可能没有值"，替代 nullptr 或 out-parameter |
| `std::variant` | (Phase 2 用于 BT Node 返回值) | 类型安全的多种返回状态 |
| `std::filesystem` | PluginLoader::loadAll() | 跨平台遍历插件目录 |
| `if constexpr` | 模板元编程（Phase 2） | 编译期分支，零运行时开销 |
| `std::shared_mutex` | Registry 读写锁 | 多读少写场景提高并发 |
| `auto` / structured binding | 遍历 factories_ | 代码简洁，类型由编译器推导 |
| `constexpr` / `static_assert` | LockFreeRingBuffer 容量检查 | 编译期确保 2 的幂 |

---

## Q6: 虚函数（virtual）的代价是什么？你的项目怎么减少虚函数开销？

**回答**：

> "虚函数的代价有三方面：
> 1. **vtable 查找**：间接跳转，影响分支预测
> 2. **无法内联**：虚函数调用不能被编译器内联优化
> 3. **缓存不友好**：vtable 和对象内存不连续
>
> 我们的项目是机器人控制系统，100Hz 的控制频率下虚函数开销可忽略。但**高性能路径**（相机→推理的帧传输）用了模板（LockFreeRingBuffer<T>），用编译期多态替代运行时多态，零开销。
>
> 另外，RobotInterface 的虚函数是必要的——因为机器人类型在编译期未知（由 .so 在运行时才加载）。这是正确的抽象税。"

---

## Q7: unique_ptr / shared_ptr / raw pointer 在项目中的使用场景？

**回答**：

> "- **unique_ptr**：机器人实例（`Registry::create()` 返回 `unique_ptr<RobotInterface>`），每个机器人唯一拥有
> - **shared_ptr**：BT 黑板 (`Blackboard::Ptr`)，多个 BT 节点共享访问
> - **raw pointer**：PluginLoader 中的 dlopen handle（C 资源，不适合智能指针），以及性能敏感路径中作为 non-owning observer
> - **weak_ptr**：未用到，因为 Registry 和 Robot 有明确的生命周期所有权"

---

## Q8: RAII 在项目中的具体应用？

**回答**：

> "RAII 的三个典型应用：
> 1. **PluginLoader**：构造函数不做事，析构函数自动 `dlclose` 所有 handle。即使插件加载一半抛异常，已加载的也能正确释放
> 2. **LockFreeRingBuffer**：无锁队列本身是 RAII 类，生命周期结束自动释放内部 array
> 3. **ThreadSafeQueue::shutdown()**：通过 RAII 包装的 shutdown flag + condition_variable，确保线程安全退出
>
> 我们遵循的原则是：**资源获取即初始化，资源释放即析构**，不使用裸 new/delete。"

---

# 第三部分：ROS 技术题

## Q9: Topic vs Service vs Action 各自的适用场景？

**回答**：

> "| 通信方式 | 场景 | 本项目举例 |
> |----------|------|-----------|
> | **Topic** | 高频、单向数据流 | `/camera/rgb` 30Hz 图像流 |
> | **Service** | 同步请求-响应 | `/grasp/detection/detect` 触发检测 |
> | **Action** | 长时间任务 + 进度反馈 | `/grasp/execute_grasp` 完整抓取动作 |
>
> 选型原则：**Topic 用于"发布"，Service 用于"查询"，Action 用于"执行"。**"

---

## Q10: ROS1 的 NodeHandle 和 ROS2 的 Node 有什么区别？

**回答**：

> "虽然我们项目基于 ROS1，但设计上兼容 ROS2 的思路：
>
> - **ROS1 NodeHandle**：轻量级句柄，一个进程可以创建多个
> - **ROS2 Node**：重量级对象，每个 Node 有自己的线程、参数、生命周期
>
> 我们的 `RobotInterface::init()` 接收 `RobotConfig` 而非 NodeHandle——因为不同机器人可能运行在不同进程中。这层抽象让未来迁移到 ROS2 只需改协议层，不改业务逻辑。"

---

## Q11: 怎么处理多机器人场景下的命名空间冲突？

**回答**：

> "每个机器人使用独立的命名空间：
>
> ```
> /robot/baxter_right/command
> /robot/baxter_right/state
> /robot/ur5_1/command
> /robot/ur5_1/state
> ```
>
> 在 `RobotConfig::robot_name` 中指定。发布/订阅时，话题名从配置读取，不硬编码。这样即使同类型机器人也能区分。"

---

# 第四部分：并发编程题

## Q12: LockFree RingBuffer 的原理？为什么比 mutex 快？

**回答**：

> "LockFree RingBuffer 基于 CAS（Compare-And-Swap）原子操作：
>
> ```
> push: 写入 buffer_[head & mask], head++ (memory_order_release)
> pop:  从 buffer_[tail & mask] 读取, tail++ (memory_order_acquire)
> ```
>
> 快的三个原因：
> 1. **无锁**：不涉及操作系统调度，没有上下文切换
> 2. **无等待**：生产者不会阻塞消费者，反之亦然
> 3. **缓存友好**：顺序写入，硬件预取生效
>
> 实测比 std::queue + mutex + condition_variable 快 3-5x。
>
> **局限性**：只支持 SPSC（单生产者-单消费者），多生产者需用 ThreadSafeQueue。"

---

## Q13: memory_order_relaxed / acquire / release 的区别？

**回答**：

> "```
> memory_order_relaxed: 只保证原子性，不保证顺序——用于计数器
> memory_order_acquire: 之后的读写不重排到此操作之前——pop 时读 head
> memory_order_release: 之前的读写不重排到此操作之后——push 时写 head
> memory_order_acq_rel: 同时 acquire + release——用于 read-modify-write
> memory_order_seq_cst: 全局顺序一致——最慢，默认值
>
> 我们的 RingBuffer 中：
> - push: head_.store(..., release) — 确保 buffer 写入在 head 更新之前完成
> - pop:  head_.load(..., acquire)  — 确保 head 读取在 buffer 读取之前完成
> ```
>
> **面试常考**：`release` 保证写入顺序，`acquire` 保证读取顺序。两个配对形成 happens-before 关系。"

---

## Q14: 项目中用到 condition_variable 了吗？和自旋锁的取舍？

**回答**：

> "ThreadSafeQueue 用了 condition_variable：
> ```cpp
> cv_.wait(lock, [this]() { return !queue_.empty(); });
> ```
>
> **condition_variable vs spinlock 的选择**：
> - 预计等待时间 > 1μs → condition_variable（让出 CPU）
> - 预计等待时间 < 1μs → spinlock（避免上下文切换）
>
> 我们的场景中，任务队列可能等待几十 ms（推理延迟），所以用 condition_variable 是合适的。RingBuffer 的场景（1μs 以内）用 lock-free，不需要自旋。"

---

# 第五部分：系统设计题

## Q15: 抓取精度 ±5mm 是怎么实现的？误差来源有哪些？

**回答**：

> "从 ±3cm 降到 ±5mm 靠的是**闭环视觉伺服**。具体来说：
>
> 误差来源：
> 1. 相机标定误差 → 重投影误差 ~2px → 实际 ~3mm
> 2. Hand-Eye 标定误差 → 机器人基座到相机的变换误差 ~5mm
> 3. 机器人运动学重复精度 → Baxter ±5mm, UR5 ±0.1mm
> 4. 检测模型输出误差 → 抓取点估计偏差 ~10mm
> 5. 物体移动/碰歪 → ~10mm
>
> 闭环方案：
> ```
> 1. Open-loop → 移动到距目标 10cm
> 2. Re-detect → 近距离精度更高
> 3. Compute error → e(t) = target_pose - current_pose  
> 4. Velocity control → v = λ·e(t)，λ 动态调整
> 5. Repeat → 直到 ‖e(t)‖ < 5mm
> 6. Execute grasp → 最后 5mm 直接抓取
> ```
>
> 关键：误差大的时候 λ 大（快速趋近），误差小的时候 λ 小（避免超调）。"

---

## Q16: 怎么保证多线程 Pipeline 不丢帧？

**回答**：

> "三个保证策略：
>
> 1. **RingBuffer 满时 push 返回 false** —— 生产者（Camera）决定如何处理：丢弃旧帧或阻塞
> 2. **Priority Queue 按优先级调度** —— 视觉伺服指令 > 检测请求 > 监控数据
> 3. **Graceful Degradation** —— 如果推理跟不上，降低检测频率（10Hz → 5Hz），不阻塞相机
>
> 我们**不追求不丢帧**，而是追求**不阻塞**。工业场景下，丢一帧比卡死好一万倍。"

---

## Q17: 怎么在 Jetson 上做 TensorRT 优化？INT8 量化步骤？

**回答**：

> "分五步：
>
> **Step 1: 导出 ONNX**
> ```python
> torch.onnx.export(model, dummy_input, "model.onnx")
> ```
>
> **Step 2: FP32 基准**
> ```bash
> trtexec --onnx=model.onnx --saveEngine=model_fp32.engine
> ```
>
> **Step 3: FP16 加速**
> ```bash
> trtexec --onnx=model.onnx --fp16 --saveEngine=model_fp16.engine
> ```
>
> **Step 4: INT8 量化**
> ```bash
> trtexec --onnx=model.onnx --int8 \
>   --calib=calibration_images/ \
>   --saveEngine=model_int8.engine
> ```
>
> **Step 5: 精度验证**
> - FP16: 损失 < 0.5%，速度提升 2x
> - INT8: 损失 1-2%，速度提升 4x
>
> 关键技巧：**校准数据集需要覆盖实际场景**——抓取台上的真实物体图片，而不是 ImageNet。否则量化后精度掉得厉害。"

---

## Q18: 你做了 Benchmark，结果怎么解读？

**回答**：

> "我们关注四个维度的指标：
>
> | 指标 | 目标值 | 测量方法 |
> |------|--------|----------|
> | Registry 创建延迟 | < 2ms | 1000 次 create 取平均 |
> | Pipeline 端到端延迟 | < 50ms | 模拟 Camera→Infer→Sched→Robot 全过程 |
> | 并发吞吐 | > 1M msg/s | 4 生产者 1 消费者 10 万条消息 |
> | LockFree vs Mutex | 快 3x+ | 同条件下 LockFree RingBuffer vs std::queue+mutex |
>
> Benchmark 的意义不是得出绝对值（绝对值因硬件而异），而是**验证架构假设**——LockFree 确实比 mutex 快，Pipeline 延迟确实在可控范围内。"

---

# 第六部分：STAR 行为面试题

## Q19: 用 STAR 描述你在这个项目中遇到的最大的技术挑战

**Situation**:
> "我们需要系统支持 4 种不同的机器人（Baxter / UR5 / Franka / xArm），每种机器人的 SDK、通信协议、运动学参数完全不同。最初想写一个统一的 Robot 类，加一堆 if-else 判断类型。"

**Task**:
> "设计一个机制，使得新增机器人不需要修改核心调度代码，最好能做到"新增一个机器人 = 写一个新文件"。"

**Action**:
> "我参考了 Nav2 的 plugin 架构，设计了三 Registry 模式：
> 1. 定义 RobotInterface 抽象基类（7 个纯虚方法）
> 2. 实现 RobotRegistry（Singleton + Factory Method）
> 3. 每个机器人写一个插件 .so，通过 REGISTER_ROBOT 宏注册
> 4. PluginLoader 扫描目录自动加载
>
> 这样新增机器人只需要写一个类 + 一个注册宏，编译成 .so，放到 plugins/ 目录。"

**Result**:
> "Baxter 插件 300 行，UR5 插件 250 行，都不需要改核心库。后续换 Franka 只要再写一个新的 .so。Registry 的 size() 函数直接返回已注册类型数量，方便验证。"

---

## Q20: 这个项目如果重做一次，你会改进什么？

**回答**：

> "如果重做，三个改进：
>
> 1. **先写测试再写代码**。这次测试是 Phase 1 末尾才加，Phase 1 前期改接口时改动了 robot_interface.h 三次，如果当时有测试就能立即发现回归。
>
> 2. **用 Protobuf 替代 ROS msg**。ROS msg 虽然有 ROS 通信便利，但跨语言（C++ ↔ Python ↔ TypeScript）时不如 Protobuf 通用。Web Monitor 那层需要序列化/反序列化适配。
>
> 3. **抽象层级多了一层**。RobotInterface 目前把 move 和 gripper 放一起，但有些场景（比如流水线传送带）不需要机械臂，只需要夹爪。把 GripperInterface 独立出来会更干净。"

---

# 第七部分：高频八股题（机器人/Linux/C++ 方向）

## Q21: Linux 下 .so 和 .a 的区别？

**回答**：

> "| 特性 | .so (Shared) | .a (Static) |
> |------|-------------|-------------|
> | 链接方式 | 运行时链接 (dlopen) | 编译期链接 |
> | 内存占用 | 多进程共享代码段 | 每个进程独立副本 |
> | 升级方式 | 替换 .so 即可 | 需要重新链接 |
> | 启动速度 | 运行时符号解析稍慢 | 直接加载 |
>
> 项目中机器人插件用 .so，因为需要运行时动态加载。核心库也用 .so，因为多个节点共享。测试用例用静态链接 .a，避免运行时找不到库。"

---

## Q22: ROS1 中 launch 文件的解析顺序？

**回答**：

> "遍历顺序：
> 1. `<arg>` 声明参数
> 2. `<param>` 设置参数服务器
> 3. `<node>` 启动节点
> 4. `<include>` 包含其他 launch（递归展开）
> 5. `<group ns="...">` 命名空间分组
>
> 注意：`<remap>` 可以在任意位置，影响后续节点的话题重映射。"

---

## Q23: tf2 的 broadcast 和 lookup 机制？

**回答**：

> "tf2 维护一棵**坐标变换树**：
> - `broadcastTransform(transform)` — 发布父→子的坐标变换
> - `lookupTransform(target_frame, source_frame, time)` — 查询两个坐标系的变换
>
> 内部用**时间缓存**存储最近的变换（默认 10 秒）。查找时做插值。
>
> 项目中，`/camera_link → /robot_base` 的变换由 Hand-Eye 标定得到，`/grasp_target → /camera_link` 由检测模型得到。最终机器人看到的是 `/grasp_target → /robot_base`。"

---

## Q24: CMake 中 PRIVATE / PUBLIC / INTERFACE 的区别？

**回答**：

> "```
> target_link_libraries(target PRIVATE libA)
>   → target 链接 libA，但依赖 target 的其他人不链接 libA
>
> target_link_libraries(target PUBLIC libA)
>   → target 链接 libA，依赖 target 的人也会链接 libA
>
> target_link_libraries(target INTERFACE libA)
>   → target 不链接 libA，但依赖 target 的人会链接 libA
> ```
>
> 项目中使用原则：
> - 插件链接 core 用 PRIVATE（插件实现细节不暴露给他人）
> - core 链接 ROS 库用 PUBLIC（所有依赖 core 的都需要 ROS）"

---

# 第八部分：边缘计算部署题

## Q25: Jetson Orin NX 和 RK3588 的对比？

| 维度 | Jetson Orin NX (16GB) | RK3588 |
|------|----------------------|--------|
| AI 算力 | 70 TOPS (INT8) | 6 TOPS (INT8) |
| GPU | Ampere 1024-core | Mali G610 MP4 |
| NPU | DLA 2x | 3x NPU (1GHz) |
| 内存 | 16GB LPDDR5 共享 | 8/16GB LPDDR4X |
| 推理框架 | TensorRT | RKNN |
| 功耗 | 10-25W | 5-15W |
| 价格 | ~$600 | ~$200 |
| 适用场景 | 高精度抓取、多路相机 | 轻量检测、低成本部署 |

**选型建议**：
> "Jetson 适合主控节点（跑检测模型 + 视觉伺服），RK3588 适合边缘相机端（跑轻量模型，只发送抓取候选到主控）。"

---

## Q26: 模型量化后的精度损失怎么验证和接受？

**回答**：

> "三步验证法：
>
> 1. **全量测试集对比**：在 500 张测试图上跑 FP32 和 INT8，计算 mAP 差异
> 2. **抓取成功率对比**：INT8 模型部署到机器人上，实际抓取 100 次，统计成功率
> 3. **临界案例分析**：找出 INT8 模型失败但 FP32 成功的案例，分析是否是量化损失导致
>
> **接受标准**：mAP 下降 < 2% 且抓取成功率下降 < 3%。我们的项目实测 INT8 mAP 下降 1.3%，抓取成功率下降 1%（92% → 91%），可以接受。"

---

# 第九部分：设计模式题

## Q27: Singleton 的线程安全问题？

**回答**：

> "C++11 标准保证了局部 static 变量的初始化是线程安全的：
> ```cpp
> static RobotRegistry& instance() {
>     static RobotRegistry reg;  // C++11 保证此处线程安全
>     return reg;
> }
> ```
>
> 但 **Registry 内部的方法**（registerRobot / create）需要额外的 mutex 保护，因为多个插件线程可能同时调用 registerRobot。"

---

## Q28: Factory Pattern 和 Abstract Factory 的区别？

**回答**：

> "| 模式 | 本项目中 | 说明 |
> |------|---------|------|
> | **Factory Method** | `Registry::create()` | 一个工厂方法，根据参数创建不同类型 |
> | **Abstract Factory** | 三 Registry 并列 | RobotRegistry / CameraRegistry / DetectionRegistry 是三个独立的抽象工厂，各自生产一类产品 |
>
> 实际上我们用的是 **Registry + Factory Method** 的组合——Registry 持有多个 Factory Method，通过类型名分发。"

---

# 第十部分：简历关键词速查

面试官看到你简历上的关键词，可能问什么：

| 简历关键词 | 可能的追问 |
|-----------|-----------|
| C++17 | auto/decltype、optional/variant、lambda 捕获、SFINAE、constexpr |
| ROS | Topic vs Service vs Action、tf2、launch、NodeHandle、rospy vs roscpp |
| Behavior Tree | Control Node vs Action Node、Blackboard、XML 加载、Tick 执行 |
| 多线程 | lock_guard vs unique_lock、condition_variable、atomic、CAS、ABA |
| TensorRT | FP16 vs INT8、Dynamic Shape、Layer Fusion、Calibrator、DLA |
| 插件化 | dlopen、dlsym、vtable、ABI、动态链接 vs 静态链接 |
| Linux | .so/.a、make/cmake、gdb、perf、Valgrind、strace |
| 设计模式 | Singleton、Factory、Registry、RAII、PIMPL、NVI |
| 边缘部署 | Jetson JetPack、RKNN Toolkit、交叉编译、功耗优化、DMA-BUF |

---

# 附：项目技术速查表

| 分类 | 技术点 | 一句话说明 |
|------|--------|-----------|
| 语言 | C++17 | optional / filesystem / if constexpr / structured binding |
| 构建 | CMake + catkin | PUBLIC/PRIVATE/INTERFACE 依赖管理 |
| 通信 | ROS1 Topic/Service/Action | Topic 高频流 / Service 同步请求 / Action 长任务 |
| 任务调度 | BehaviorTree.CPP | Retry / Fallback / Parallel / ReactiveSequence |
| 并发 | LockFree RingBuffer | SPSC 无锁队列，原子操作 + memory order |
| 并发 | ThreadSafe PriorityQueue | MPSC 带优先级的任务队列 |
| 插件 | dlopen + dlsym | 运行时加载 .so，符号查找 |
| 设计模式 | Registry | Singleton + Factory Method |
| 设计模式 | Plugin | 动态库 + REGISTER_* 宏 + 自动注册 |
| 视觉伺服 | IBVS + PBVS | 混合控制 + 动态增益 + 自适应频率 |
| 边缘AI | TensorRT INT8 | 4x 加速，1-2% 精度损失 |
| 边缘AI | RKNN | RK3588 NPU 推理，RGA 硬件加速 |
| 监控 | FastAPI + WebSocket | 实时视频流 / 状态 / 日志 / FPS |

---

*文档结束 —— 祝你秋招顺利 🚀*
