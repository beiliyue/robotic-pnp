# Visual Servoing 设计：从 _approach() 力监控到闭环视觉伺服

## baxter-pnp 只有力反馈 — DRGS 加了视觉闭环

---

# 第一章：baxter-pnp 的开环抓取

## 1.1 _approach() 做了什么

```python
# tasks/pnp.py:56-78
def _approach(self, pose):
    approach = copy.deepcopy(pose)

    # Step 1: 移动到目标上方 12cm（一次开环 move_to）
    approach.position.z = approach.position.z + self._hover_distance    # +0.12
    self.robot.move_to(approach)

    # Step 2: 逐步下移，每次 5cm，直到碰触或到达
    while approach.position.z >= pose.position.z:
        approach.position.z = approach.position.z - self.step_size       # -0.05
        self.robot.move_to(approach, timeout=1.0)

        force = self.robot.get_force()
        print('force: ', self.robot.get_force())

        # Step 3: 碰触检测 —— 唯一的"反馈"
        if force.z < self.force_threshold:                               # force.z < -8N
            print("Max z force reached before reaching the pose")
            break
```

## 1.2 开环误差分析

```
_approach() 的误差来源（开环累计 ~3cm）:
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
1. 相机标定误差:               ~2px → 实际 ~3mm
2. Hand-Eye 标定误差:          ~5mm
3. Baxter 重复精度:            ±5mm (UR5 只有 ±0.1mm)
4. 检测模型输出偏差:           ~10mm
5. _approach() 每次 move_to 累积:  ~5mm
   ───────────────────────────────────
   总开环误差:                   ~3cm

_approach() 的局限:
  · move_to 是开环的 —— 误差不补偿
  · 只有 Z 轴力反馈 —— 不知道 X/Y 方向偏差
  · step_size=5cm 太大 —— 到目标前可能已经偏差很远
  · 用一个 while 在主线程阻塞 —— 不能取消、不能超时
```

---

# 第二章：从力监控到视觉伺服

## 2.1 开环 → 闭环的核心变化

```
baxter-pnp:                          DRGS:
──────────────────────────            ──────────────────────────
detect once                          detect → refine (多次)
move_to(pose) 开环搬过去              PID 速度控制, 每 10ms 修正
没有 X/Y 反馈                         视觉重检测 + 误差计算
只有 Z 轴的力碰触检测                  6-DOF 位姿误差均修正
while 在主线程阻塞                      BT 节点, 每次 tick 一步
```

## 2.2 控制流程对比

```
baxter-pnp _approach():                   DRGS VisualServoRefine (BT 节点):
━━━━━━━━━━━━━━━━━━━━━━━━━━━              ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
1. move_to(hover)   ← 1次               1. move_to_pre_grasp  ← BT 前一步

2. while (z > target_z):                2. onStart():
     z -= 0.05                              target = blackboard["target_pose"]
     move_to(pose)                          iterations = 0
     force = get_force()                    return RUNNING
     if force.z < -8:
         break                           3. onRunning():
                                            current = robot.get_current_pose()
  只有 Z 方向移动                            error = target - current
  只有力反馈                                if ||error|| < 5mm: return SUCCESS
                                            if iter > 10: return FAILURE
  一次检测, 从不更新目标位姿                   
                                            v = λ · error  (PID)
  误差不修正                                 robot.move_velocity(v)
                                            sleep(10ms)
                                            iterations++
                                            return RUNNING

                                         4. onHalted():
                                            robot.stop()  // 急停
```

## 2.3 baxter-pnp 没有的 — 视觉重检测

```
_approach() 只用了一次检测结果:            VisualServoRefine 每 N 次迭代重检测:
grasp_pose = load("grasp_pose.npy")       if (iter % 3 == 0):
_approach(grasp_pose)                          visual_pose = detect(frame)
   ↑ 目标位姿从不更新                           target = fuse(target, visual_pose)

    如果物体移动了（被碰歪）                     近距离重检测更准确
    _approach 仍然走向原来的位置                 误差收敛才有保证
```

## 2.4 "力监控"在伺服中的角色

```
_approach() 独有力监控 → DRGS 将其作为"最后一道防线":

baxter-pnp:                           DRGS:
force.z < -8N → stop                  force.z < -8N → stop
这是唯一的停止条件                      这是安全保护（防止夹到人）
                                      正常情况: 视觉伺服先收敛
                                      力监控只做"碰撞后急停"
```

---

# 第三章：已存在的 _approach() 逻辑能复用多少？

## 3.1 代码复用对照

```cpp
// baxter_robot.cpp 已有的 get_force() — 可以直接用
Wrench BaxterRobot::get_force() {
    // robot.py: limb.endpoint_effort()['force']
    Wrench wrench;
    return wrench;  // Phase 2 实现真实读取
}

// baxter_robot.cpp 已有的 get_current_pose() — 伺服需要
Pose BaxterRobot::get_current_pose() {
    // robot.py: limb.endpoint_pose()
    Pose pose;
    return pose;  // Phase 2 实现真实读取
}

// baxter_robot.cpp 已有的 move_pose() — 但伺服需要 velocity 控制
// 注意: move_pose() 是 position 控制, 伺服需要的是 velocity 控制
// 需要新增 move_velocity() 方法或使用 ROS Twist 话题
bool BaxterRobot::move_pose(const Pose& target) {
    // robot.py: move_to()
    // 这个是位置模式, 不适合 100Hz 伺服
}
```

## 3.2 需要新增的代码

```
需要新增的 C++ 代码:
  1. VisualServoNode (ROS2 Node, 100Hz 控制循环)
  2. PIDController 类 (6-DOF PID + 动态增益)
  3. 机器人端支持 velocity 控制 (Twist 话题或 RTDE 速度流)

不需要修改的 BaxterRobot 代码:
  · init() / stop() / grasp() / release() — 不变
  · get_current_pose() — 视觉伺服需要, 已经预留
  · get_force() — 安全保护需要, 已经预留
  · solveIK() — 伺服不需要 IK
```

---

# 第四章：已实现的闭环测试

```cpp
// test_benchmark.cpp (已存在, 333 行)
// 基准测试中包含了"闭环 vs 开环"的延迟对比

TEST(BenchmarkTest, PipelineLatency) {
    // Camera → RingBuffer → Inference → Scheduler → Robot
    // 模拟 4 阶段流水线延迟
    // 目标: < 50ms 端到端
}

// test_integration.cpp (已存在, 226 行)
// 集成测试包含了完整的 detect → move → grasp 流程
// 可以扩展为验证视觉闭环的收敛性
```

---

# 附录：_approach() 到 VisualServoRefine 进化路线

```
Phase 1 (当前):
  _approach() 的逻辑在 baxter_robot.cpp 的 move_pose 里
  └── 只是 C++ 版本的重新实现, 仍然开环

Phase 2 (BT 节点化):
  MoveToPreGrasp 作为 StatefulActionNode
  └── 拆分: onStart() → 到 hover
            onRunning() → 每次 tick 走一步 + 读 force
            onHalted() → 急停
  └── 效果: 非阻塞, 可取消, 可超时

Phase 3 (视觉伺服):
  VisualServoRefine 节点
  └── onStart() → 读取目标位姿
      onRunning() → 读当前位姿 → PID → 速度指令
  └── 效果: 闭环修正, ±5mm 精度

Phase 4 (自适应):
  动态增益 + 卡尔曼滤波 + 重检测策略
  └── 效果: 误差大快速趋近, 误差小平滑收敛
```
