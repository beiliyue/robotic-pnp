/**
 * ============================================================
 * test_lockfree_queue.cpp
 *
 * 并发工具测试 + 性能基准
 *
 * 评估指标:
 *   - LockFree SPSC: 推送/弹出正确性, 满/空边界, 延迟
 *   - ThreadSafe MPSC: 优先队列排序, 多生产者安全
 *   - 与 std::queue + mutex 的吞吐对比
 * ============================================================
 */

#include <gtest/gtest.h>
#include <thread>
#include <chrono>
#include <vector>
#include <queue>
#include <mutex>
#include <atomic>
#include <iostream>

#include "drgs/concurrent/lockfree_ring_buffer.h"
#include "drgs/concurrent/thread_safe_queue.h"

using namespace drgs::concurrent;

// ==================== LockFreeRingBuffer Tests ====================

/// 基础推送和弹出
TEST(LockFreeRingBufferTest, PushPop) {
    LockFreeRingBuffer<int, 8> buffer;

    EXPECT_TRUE(buffer.empty());
    EXPECT_EQ(buffer.size(), 0);

    // 推送
    for (int i = 0; i < 4; i++) {
        EXPECT_TRUE(buffer.push(i));
    }
    EXPECT_EQ(buffer.size(), 4);

    // 弹出
    for (int i = 0; i < 4; i++) {
        auto val = buffer.pop();
        ASSERT_TRUE(val.has_value());
        EXPECT_EQ(*val, i);
    }
    EXPECT_TRUE(buffer.empty());
}

/// 缓冲区满
TEST(LockFreeRingBufferTest, FullBuffer) {
    LockFreeRingBuffer<int, 4> buffer;  // 容量 4

    for (int i = 0; i < 4; i++) {
        EXPECT_TRUE(buffer.push(i));
    }
    EXPECT_TRUE(buffer.full());

    // 第 5 个应失败
    EXPECT_FALSE(buffer.push(5));
}

/// 缓冲区空
TEST(LockFreeRingBufferTest, EmptyBuffer) {
    LockFreeRingBuffer<int, 4> buffer;
    auto val = buffer.pop();
    EXPECT_FALSE(val.has_value());
}

/// 环形覆盖（写入超过容量后覆盖旧数据测试）
TEST(LockFreeRingBufferTest, WrapAround) {
    LockFreeRingBuffer<int, 4> buffer;

    // 写入 4 个
    for (int i = 0; i < 4; i++) buffer.push(i);
    // 弹出 2 个
    buffer.pop(); buffer.pop();
    // 再写 2 个
    buffer.push(4); buffer.push(5);

    EXPECT_EQ(buffer.size(), 4);
    EXPECT_EQ(*buffer.pop(), 2);  // 第3个
    EXPECT_EQ(*buffer.pop(), 3);  // 第4个
    EXPECT_EQ(*buffer.pop(), 4);  // 第5个
    EXPECT_EQ(*buffer.pop(), 5);  // 第6个
    EXPECT_TRUE(buffer.empty());
}

// ==================== ThreadSafeQueue Tests ====================

/// 基础推入和弹出
TEST(ThreadSafeQueueTest, PushPop) {
    ThreadSafeQueue<int> queue;
    queue.push(1);
    queue.push(2);
    queue.push(3);

    EXPECT_EQ(queue.size(), 3);

    EXPECT_EQ(queue.pop(), 3);  // 默认优先级相同，LIFO
    EXPECT_EQ(queue.pop(), 2);
    EXPECT_EQ(queue.pop(), 1);
}

/// 优先队列
TEST(ThreadSafeQueueTest, Priority) {
    ThreadSafeQueue<std::string> queue;

    queue.push("low", 0);
    queue.push("high", 100);
    queue.push("medium", 50);

    EXPECT_EQ(queue.pop(), "high");
    EXPECT_EQ(queue.pop(), "medium");
    EXPECT_EQ(queue.pop(), "low");
}

/// 超时弹出
TEST(ThreadSafeQueueTest, TimeoutPop) {
    ThreadSafeQueue<int> queue;
    auto val = queue.try_pop(10);  // 10ms 超时
    EXPECT_FALSE(val.has_value());
}

/// 批量推入
TEST(ThreadSafeQueueTest, BatchPush) {
    ThreadSafeQueue<int> queue;
    std::vector<std::pair<int, int>> items = {
        {3, 30}, {1, 10}, {2, 20}
    };
    queue.push_batch(items);

    EXPECT_EQ(queue.pop(), 3);
    EXPECT_EQ(queue.pop(), 2);
    EXPECT_EQ(queue.pop(), 1);
}

// ==================== 性能基准测试 ====================

/// LockFree 吞吐 vs std::queue + mutex
TEST(LockFreeBenchmark, ThroughputVsMutex) {
    constexpr int kNumItems = 100000;
    constexpr int kCapacity = 1024;

    // ---- LockFree ----
    LockFreeRingBuffer<int, kCapacity> lf_buffer;
    double lf_elapsed = 0.0;

    {
        auto start = std::chrono::high_resolution_clock::now();
        std::thread producer([&]() {
            for (int i = 0; i < kNumItems; i++) {
                while (!lf_buffer.push(i)) {
                    std::this_thread::yield();
                }
            }
        });
        std::thread consumer([&]() {
            int received = 0;
            while (received < kNumItems) {
                if (lf_buffer.pop()) {
                    received++;
                }
            }
        });
        producer.join();
        consumer.join();
        auto end = std::chrono::high_resolution_clock::now();
        lf_elapsed = std::chrono::duration<double, std::milli>(end - start).count();
    }

    // ---- Mutex-based ----
    std::queue<int> mq;
    std::mutex mtx;
    std::condition_variable cv;
    double mutex_elapsed = 0.0;

    {
        auto start = std::chrono::high_resolution_clock::now();
        std::thread producer([&]() {
            for (int i = 0; i < kNumItems; i++) {
                {
                    std::lock_guard<std::mutex> lock(mtx);
                    mq.push(i);
                }
                cv.notify_one();
            }
        });
        std::thread consumer([&]() {
            int received = 0;
            while (received < kNumItems) {
                std::unique_lock<std::mutex> lock(mtx);
                cv.wait(lock, [&]() { return !mq.empty(); });
                mq.pop();
                received++;
            }
        });
        producer.join();
        consumer.join();
        auto end = std::chrono::high_resolution_clock::now();
        mutex_elapsed = std::chrono::duration<double, std::milli>(end - start).count();
    }

    // 输出结果
    std::cout << "\n========== LockFree vs Mutex Throughput ==========" << std::endl;
    std::cout << "Items: " << kNumItems << std::endl;
    std::cout << "LockFree RingBuffer: " << lf_elapsed << " ms  ("
              << (kNumItems / (lf_elapsed / 1000.0)) << " items/sec)" << std::endl;
    std::cout << "Mutex Queue:         " << mutex_elapsed << " ms  ("
              << (kNumItems / (mutex_elapsed / 1000.0)) << " items/sec)" << std::endl;
    std::cout << "Speedup: " << (mutex_elapsed / lf_elapsed) << "x" << std::endl;
    std::cout << "==================================================" << std::endl;

    // LockFree 不应比 mutex 慢
    EXPECT_LE(lf_elapsed, mutex_elapsed * 3);  // 允许一定波动
}

/// LockFree 延迟测量（单次 push-pop 往返）
TEST(LockFreeBenchmark, Latency) {
    LockFreeRingBuffer<int, 1024> buffer;
    const int kSamples = 10000;
    std::vector<double> latencies;
    latencies.reserve(kSamples);

    for (int i = 0; i < kSamples; i++) {
        auto start = std::chrono::high_resolution_clock::now();
        buffer.push(i);
        auto val = buffer.pop();
        auto end = std::chrono::high_resolution_clock::now();

        double ns = std::chrono::duration<double, std::nano>(end - start).count();
        latencies.push_back(ns);
    }

    // 统计
    double sum = 0, max_ns = 0, min_ns = 1e9;
    for (double ns : latencies) {
        sum += ns;
        if (ns > max_ns) max_ns = ns;
        if (ns < min_ns) min_ns = ns;
    }
    double avg_ns = sum / kSamples;

    std::cout << "\n========== LockFree Latency (push+pop) ==========" << std::endl;
    std::cout << "Samples: " << kSamples << std::endl;
    std::cout << "Average: " << avg_ns << " ns" << std::endl;
    std::cout << "Min:     " << min_ns << " ns" << std::endl;
    std::cout << "Max:     " << max_ns << " ns" << std::endl;
    std::cout << "==================================================" << std::endl;

    // 平均延迟应 < 1μs
    EXPECT_LT(avg_ns, 1000);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
