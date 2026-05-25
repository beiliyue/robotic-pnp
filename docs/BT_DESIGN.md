# Behavior Tree 设计：pnp.py → BT 精确映射

## 从 Python FSM 到 BehaviorTree.CPP 的每行代码对应

---

# 第一章：pnp.py 的 FSM 分析

## 1.1 pnp.py run() 实际控制流

```python
# tasks/pnp.py:107-127 (完整 run 方法)
def run(self):
    self.robot.connect()
    self.robot.calibrate_gripper()
    np.save(self.grasp_request, 0)
    np.save(self.grasp_available, 0)
    self.robot.go_home()
    self.robot.open_gripper()
    np.save(self.grasp_request, 1)

    while not rospy.is_shutdown():           # ← 主循环
        while not np.load(self.grasp_available):
            time.sleep(0.1)                  # ← 轮询等待检测结果
        grasp_pose = np.load(self.grasp_pose)
        np.save(self.grasp_available, 0)
        self.pick(grasp_pose)               # ← pick 流程
        self.place(self.place_position)      # ← place 流程
```

## 1.2 pick() / place() / _approach() / _retract() 细节

```python
# tasks/pnp.py:56-101
def pick(self, grasp_pose):
    pose = get_pose(position=grasp_pose[:3])
    pose = rotate_pose_msg_by_euler_angles(pose, 0.0, 0.0, grasp_pose[3])
    self.robot.open_gripper()               # 开夹爪
    self._approach(pose)                     # 逐步接近 + 碰触检测
    self.robot.close_gripper()               # 抓取
    self._retract()                          # 撤离

def place(self, place_position):
    pose = get_pose(position=place_position)
    self._approach(pose)
    self.robot.open_gripper()
    np.save(self.grasp_request, 1)
    self._retract()

def _approach(self, pose):
    approach = copy.deepcopy(pose)
    approach.position.z += self._hover_distance  # 先到 hover 高度
    self.robot.move_to(approach)

    while approach.position.z >= pose.position.z:  # 逐步下移
        approach.position.z -= self.step_size
        self.robot.move_to(approach, timeout=1.0)
        force = self.robot.get_force()
        if force.z < self.force_threshold:        # 碰触检测
            break

def _retract(self):
    current_pose = self.robot.current_pose()
    pose = Pose()
    pose.position.x = current_pose['position'].x
    pose.position.y = current_pose['position'].y
    pose.position.z = current_pose['position'].z + self._hover_distance
    pose.orientation = current_pose['orientation']
    self.robot.move_to(pose)                     # 直接抬起到 hover 高度
```

---

# 第二章：FSM → BT 精确转换

## 2.1 run() 主循环 → GraspTree

```
baxter-pnp (FSM while 循环)                    DRGS (Behavior Tree)
═══════════════════════════════════════         ════════════════════════════════════
while not rospy.is_shutdown():                 ReactiveSequence (每 50ms tick)
  # 隐含的"检查 ROS 是否关闭"                     # 内置在 BT 引擎中

  while not np.load(grasp_available):          Parallel (threshold=2)
    time.sleep(0.1)                              CameraReady — 检查相机话题
  grasp_pose = np.load(...)                       RobotReady — 检查机器人状态
  
  self.pick(grasp_pose)                        RetryUntilSuccessful(num_attempts=5)
                                                 └── Sequence
  self.place(place_position)                       ├── DetectObject    → pick 输入
                                                    ├── PlanMotion      → pick 步骤1
                                                    ├── MoveToPreGrasp → _approach()
                                                    ├── VisualServoRef → refine
                                                    ├── ExecuteGrasp   → close_gripper
                                                    ├── VerifyGrasp    → 验证
                                                    └── (Place 并入下一步循环)
```

## 2.2 _approach() → MoveToPreGrasp 节点

```python
# pnp.py:56-78                                # bt/grasp_behavior.xml (节点说明)
def _approach(self, pose):                    <MoveToPreGrasp
    approach = copy.deepcopy(pose)              robot_name="robot"
    approach.position.z += 0.12                 approach_distance="0.12"
    move_to(approach)  ← 1 次调用              step_size="0.05"
                                              />
    while approach.z >= pose.z:                // 内部逻辑 (对应 _approach 步骤):
        approach.z -= 0.05                     //   → 移动到 hover 位置 (approach_dist)
        move_to(approach, timeout=1.0)         //   → loop: step down → check force
        force = get_force()                    //   → force.z < -8N → stop
        if force.z < -8: break                //   → 到达目标 → stop
```

**为什么用自定义 StatefulActionNode 而非 while 循环**：

```python
# pnp.py 的做法: while 在主线程里阻塞
while approach.position.z >= pose.position.z:
    approach.position.z -= step_size
    self.robot.move_to(approach, timeout=1.0)     # ← 阻塞调用！
    force = self.robot.get_force()
    if force.z < self.force_threshold:
        break                                       # ← 用户无法在途中取消
```

```
# BT 的做法: onStart + onRunning 分步执行
MoveToPreGrasp::onStart():                        ← BT 引擎驱动, 非阻塞
    approach_distance = 0.12
    move to hover
    return RUNNING

MoveToPreGrasp::onRunning():                      ← 每次 tick 检查
    if force.z < threshold:
        return SUCCESS                            ← 碰触停止
    if reached_target:
        return SUCCESS
    step down 0.05
    move one step
    return RUNNING

MoveToPreGrasp::onHalted():                       ← 用户取消/超时
    robot.stop()
    return FAILURE                                ← 不会卡死在 while 里
```

## 2.3 pick() → BT Sequence

```python
# pnp.py:83-94
def pick(self, grasp_pose):                     # BT Sequence 中的 5 个节点
    pose = get_pose(grasp_pose[:3])              ├── (在 DetectObject 中完成)
    pose = rotate_pose(...)                       ├── (在 DetectObject 中完成)
    open_gripper()                                ├── (在 ExecuteGrasp 中自动做)
    _approach(pose) → while+force                ├── MoveToPreGrasp
    close_gripper()                               ├── ExecuteGrasp
    _retract()                                    └── (ExecuteGrasp 内部包含撤回升)
```

## 2.4 BT 节点与 baxter-pnp 的完整对应

```
BT XML 节点              对应 pnp.py 代码                 pnp.py 行号
═══════════════════      ════════════════════            ═══════════════
CameraReady              无直接对应 (baxter_pnp 没检查)   新加
RobotReady               无直接对应                       新加
DetectObject             grasp_pose = load(npy)           121
PlanMotion               IK + move_to(20ms)               move_to 内部
MoveToPreGrasp           _approach() 整个方法              56-78
VisualServoRefine        无 (baxter_pnp 是开环)            新加
ExecuteGrasp             close_gripper() + _retract()     90-92
VerifyGrasp              无 (baxter_pnp 不验证结果)        新加
StopSuccess              无 (循环继续)                     回到第 109 行
```

## 2.5 已实现的 XML (bt/grasp_behavior.xml: 143 行)

```xml
<root BTCPP_format="4" main_tree_to_execute="GraspTree">
  <BehaviorTree ID="GraspTree">
    <ReactiveSequence name="Main">
      <Parallel name="PreChecks" threshold="2" failure_count="0">
        <CameraReady camera_topic="/camera/status"/>
        <RobotReady  robot_topic="/robot/state"/>
      </Parallel>
      
      <RetryUntilSuccessful name="GraspLoop" num_attempts="5">
        <Sequence name="Pipeline">
          <DetectObject    service="/grasp/detect" timeout="3000"/>
          <PlanMotion      service="/motion_planner/plan" timeout="5000"/>
          <MoveToPreGrasp  robot="baxter" approach_dist="0.12"/>
          <VisualServoRefine max_iterations="5"/>
          <ExecuteGrasp    robot="baxter" force="10.0"/>
          <VerifyGrasp     robot="baxter" min_force="1.0"/>
        </Sequence>
      </RetryUntilSuccessful>
      
      <Fallback name="Recovery">
        <Sequence><RetryDetection max="3"/><RetryPlanning max="3"/></Sequence>
        <Sequence><ClearErrors/><HomeRobot/><RedetectAndRetry/></Sequence>
        <AbortAndReport error_code="GRASP_FAILED"/>
      </Fallback>
    </ReactiveSequence>
  </BehaviorTree>
</root>
```

---

# 第三章：baxter-pnp 没有的 BT 能力

## 3.1 超时 (pnp.py 没有)

```
pnp.py: move_to(pose, timeout=15.0)         ← ROS 的 timeout (只等 publish)
没有"检测超时 10 秒"的概念                     代码里的 while 可能永远跑

BT: <DetectObject timeout="5000"/>           ← 5 秒后自动返回 FAILURE
    <RetryUntilSuccessful num_attempts="5"/> ← Fallback 接管, 重试或 Recovery
```

## 3.2 重试 (pnp.py 没有)

```
pnp.py: pick() 失败 → 日志打印 → 继续下一个     ← 没有重试!
grasp 失败后直接跑下一个 place

BT: RetryUntilSuccessful + Fallback:
                                      detect timeout?
    pick 失败 ──→ LightRecovery ──→ 重试最多 3 次 ──→ FullRecovery (归零)
```

## 3.3 中断响应 (pnp.py 不能)

```
pnp.py: while approach.z >= pose.z:                    ← 不能被中断
            robot.move_to() ← 阻塞 1-2 秒               用户无法中途取消

BT: onRunning() 每次 tick 检查:
    if 被取消 → onHalted() → robot.stop() → FAILURE     ← 立即响应
```

## 3.4 并行前置条件 (pnp.py 没有)

```
pnp.py: 假设相机和机器人一直都是就绪的                ← 没有检查

BT: Parallel(threshold=2):
      CameraReady → 检查相机话题活跃
      RobotReady  → 检查机器人 enable
    任意一个不满足 → 整个树不执行                       ← 安全
```

---

# 附录：BT 节点清单

```
节点名                 类型          对应 pnp.py 代码
─────────────────────  ───────────  ─────────────────────────────
CameraReady            Condition    无 (新增: 话题活性检查)
RobotReady             Condition    无 (新增: 机器人状态检查)
DetectObject           SActionNode  np.load(grasp_pose) + Service
PlanMotion             SActionNode  _ik_request + move_to + IK
MoveToPreGrasp         SActionNode  _approach() 的 while+force 循环
VisualServoRefine      SActionNode  无 (新增: 闭环精调)
ExecuteGrasp           SActionNode  close_gripper() + _retract()
VerifyGrasp            SyncAction   无 (新增: 力传感器验证)
RetryDetection         SActionNode  无 (新增: 重试检测)
RetryPlanning          SActionNode  无 (新增: 重试规划)
ClearErrors            SyncAction   无 (新增: 清错)
HomeRobot              SActionNode  go_home()
AbortAndReport         SyncAction   rospy.logerr()
```
