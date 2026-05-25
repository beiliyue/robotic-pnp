# Task Scheduler 设计：从 numpy 文件 IPC 到 C++ 任务队列

## baxter-pnp 用 .npy 文件做"任务调度" — DRGS 用真正的队列

---

# 第一章：baxter-pnp 的"任务调度"是什么？

## 1.1 文件 IPC 分析 (pnp.py:18-22)

```python
# tasks/pnp.py 第 18-22 行（构造函数）
homedir = os.path.join(os.path.expanduser('~'), "grasp-comms")
self.grasp_request   = os.path.join(homedir, "grasp_request.npy")    # 请求检测
self.grasp_available = os.path.join(homedir, "grasp_available.npy")  # 检测完成
self.grasp_pose      = os.path.join(homedir, "grasp_pose.npy")       # 检测结果
```

## 1.2 使用方式 (pnp.py:107-127)

```python
def run(self):
    # 启动时: 请求第一个检测
    np.save(self.grasp_request, 1)

    while not rospy.is_shutdown():
        # 轮询: 等待检测完成（阻塞 !）
        while not np.load(self.grasp_available):     # ← 每 100ms 读一次文件
            time.sleep(0.1)

        grasp_pose = np.load(self.grasp_pose)          # ← 读文件
        np.save(self.grasp_available, 0)               # ← 写文件: 标记已消费

        self.pick(grasp_pose)

        np.save(self.grasp_request, 1)                 # ← 写文件: 请求下一个
        self.place(place_position)
```

## 1.3 文件 IPC 的问题

```
问题 1: 磁盘 IO 延迟
  np.save/np.load 每次 ~1ms（SSD）
  while 循环每 100ms 轮询一次 — 检测完成了也要等到轮询间隔

问题 2: 竞态条件
  两个进程同时写同一个 .npy 文件 — 数据损坏
  没有锁、没有原子操作

问题 3: 没有优先级
  "请求检测"和"请求抓取"都是同一个机制
  无法说"这个检测更重要，先处理"

问题 4: 没有超时
  while not np.load(grasp_available): time.sleep(0.1)
  如果检测进程崩溃了 — pnp.py 永远等下去

问题 5: 单通道
  一次只能处理一个检测请求
  多机器人场景 → 需要多个目录、多套文件
```

---

# 第二章：文件 IPC → 任务队列替换

## 2.1 一一对应

```
baxter-pnp 文件 IPC                DRGS C++ 任务调度系统
══════════════════════════════     ═══════════════════════════════════
grasp_request.npy                  TaskQueue::push(Task::Ptr)
  写入 = 提交一个检测任务                task = Task("detect", callback, HIGH, 5000ms)

grasp_available.npy                WorkerPool 取任务
  while 轮询                        task_queue.pop() 阻塞（cv.wait）
  True = 检测完成                    callback() 执行完毕

grasp_pose.npy                     TaskResult
  文件内容 = 位姿数据                  TaskResult::message 携带结果

time.sleep(0.1)                    condition_variable::notify_one
  轮询间隔                           有任务立即唤醒，不浪费 CPU
```

## 2.2 已实现代码

```cpp
// task_queue.h (当前实现, 位于 concurrent/thread_safe_queue.h)
// 注意: 当前 DRGS 的 queue 是 generic template
// 以下展示如何在 scheduler 中使用它:

// TaskQueue::pop() — 替代 while+np.load+sleep
Task::Ptr TaskQueue::pop() {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this]() {
        return !queue_.empty() || shutdown_;   // ← 替代 while not available
    });
    // shutdown 或无任务时返回 nullptr
    auto task = std::move(queue_.top());
    queue_.pop();
    return task;
}

// 生产者 (检测节点):
queue_.push(make_task("detect", detect_callback, HIGH));
cv_.notify_one();  // ← 替代 np.save(grasp_request, 1)

// 消费者 (抓取节点):
auto task = queue_.pop();  // ← 替代 while not np.load(grasp_available)
auto result = task->execute();
```

## 2.3 时序对比

```
baxter-pnp:                           DRGS:
━━━━━━━━━━━━━━━━━━━━━                 ━━━━━━━━━━━━━━━━━━━━━━━━━━
t=0:   np.save(grasp_request, 1)      t=0: queue_.push(task_detect)
       ↑ 磁盘写入 ~1ms                      ↑ mutex+queue ~0.001ms

t=100: while np.load: sleep(0.1)      t=0: cv_.notify_one()
t=200: while np.load: sleep(0.1)           ↑ worker 立即唤醒
t=300: np.load = True!                      ↑ 0.001ms
       ↑ 如果检测在 t=50ms 完成:
         你浪费了 250ms 轮询

t=301: np.load(grasp_pose)            t=0.05: result = task->execute()
t=302: pick(grasp_pose)                       ↑ callback 返回结果

延迟: 300ms + 检测时间                  延迟: 0.05ms + 检测时间
      ↑ 每 100ms 轮询浪费                      ↑ 无轮询浪费
```

---

# 第三章：baxter-pnp 没有的任务调度能力

## 3.1 优先级

```
baxter-pnp:                         DRGS:
一次只能一个文件                       TaskPriority:
                                       CRITICAL = 0 (急停)
np.save(grasp_request, 1)              HIGH     = 1 (视觉伺服)
                                       NORMAL   = 2 (抓取/检测)
                                       LOW      = 3 (标定)
                                       BACKGROUND=4 (日志)

                                     queue_.push(task_servo, HIGH)
                                     queue_.push(task_log, BACKGROUND)
                                     queue_.push(task_grasp, NORMAL)
                                     ↑ HIGH 的任务总是先出队
```

## 3.2 超时 (pnp.py 没有)

```python
# pnp.py: 没有超时
while not np.load(self.grasp_available):   # ← 检测进程挂了, 一直等
    time.sleep(0.1)

# DRGS: Task 自带超时
auto task = Task("detect", callback, HIGH, timeout_ms=5000);
//                          ↑ 优先级      ↑ 5 秒超时
auto result = task->execute();
if (result.status == TIMEOUT) {
    // 超时处理 — BT 的 Fallback 接管
}
```

## 3.3 取消 (pnp.py 没有)

```python
# pnp.py: 提交了检测请求就不能取消
np.save(grasp_request, 1)
# ... 不能反悔了
# 除非把文件内容改成 0 —— 但检测进程可能正在读

# DRGS: 支持取消
task->cancel();
// worker 线程在 execute() 时会检查 isCancelled()
```

## 3.4 重试 (pnp.py 没有)

```python
# pnp.py: pick() 失败 → 日志 → 继续下一个
self.pick(grasp_pose)    # 失败了！
self.place(...)          # 夹爪空的也去 place, 然后继续

# DRGS: Task 自带重试
auto task = Task("grasp", callback, NORMAL, 5000, 3);
//                                              ↑ 最多重试 3 次
while task.shouldRetry() {
    result = task->execute();
    if (result.success()) break;
    task.incrementRetry();
    sleep(500ms);  // 重试间隔
}
```

## 3.5 资源管理 (pnp.py 没有)

```python
# pnp.py: 同一台机器上不能同时有两个实例
# 因为 rospy.init_node 只能调一次

# DRGS: ResourceManager 确保资源互斥
ResourceManager rm;
rm.acquire({"robot/baxter_1"}, task_id_1);  // OK
rm.acquire({"robot/baxter_1"}, task_id_2);  // 失败！资源被占
rm.acquire({"robot/ur5_1"},    task_id_2);  // OK, 不同的机器人
```

---

# 第四章：现有代码与调度器的关系

## 4.1 已存在的并发工具

```
当前 DRGS 代码已实现:
  concurrent/lockfree_ring_buffer.h (123行)  ← SPSC 无锁队列
  concurrent/thread_safe_queue.h    (140行)  ← 通用线程安全队列

queue 的测试:
  test_lockfree_queue.cpp (260行):
    · RingBuffer 入队/出队
    · 多线程竞争
    · 性能 vs mutex 对比
```

## 4.2 与 BT Scheduler 的关系

```
BT Scheduler 是"任务编排"层:              Task Scheduler 是"任务执行"层:
  · 决定先 detect 还是先 move              · 决定哪个任务先执行
  · 决定重试还是放弃                        · 管理 worker 线程
  · 决定走哪条恢复路径                      · 管理超时/取消/重试
  · XML 配置流程                           · C++ 配置队列
                                   ↓
                              配合方式:
                              BT 节点 (如 DetectObject) 提交任务到 TaskScheduler
                              TaskScheduler 把任务分配给 Worker 线程
                              Worker 线程执行 callback 返回结果
                              BT 节点根据结果返回 SUCCESS/FAILURE
```

---

# 附录：调度器实现进度

```
Phase 1 (当前) — 并发工具:
  · LockFree RingBuffer (SPSC)     ✅ include+src+tests
  · ThreadSafe Queue (MPSC)        ✅ include+src+tests

Phase 2 — Task 抽象:
  · Task 类 (优先级/超时/重试)       ❌ 文档设计, 代码待写
  · TaskQueue (priority_queue)      ❌ 文档设计, 代码待写

Phase 3 — Worker 线程池:
  · WorkerPool (自动扩缩)           ❌ 文档设计, 代码待写
  · ResourceManager                 ❌ 文档设计, 代码待写

Phase 4 — Scheduler 集成:
  · TaskScheduler 主控              ❌ 文档设计, 代码待写
  · BT 节点对接                     ❌ 文档设计, 代码待写
```
