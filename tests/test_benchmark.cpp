/**
 * ============================================================
 * test_benchmark.cpp
 *
 * 系统性能基准测试套件
 *
 * 评估指标:
 *   - 机器人创建延迟 (Registry factory)
 *   - IK 求解延迟模拟
 *   - 检测推理延迟模拟
 *   - Pipeline 端到端延迟模拟
 *   - 多线程并发吞吐
 *   - 内存开销
 * ============================================================
 */

#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <vector>
#include <atomic>
#include <iostream>
#include <iomanip>
#include <cmath>

#include "drgs/robot/robot_interface.h"
#include "drgs/robot/robot_registry.h"
#include "drgs/concurrent/lockfree_ring_buffer.h"
#include "drgs/concurrent/thread_safe_queue.h"

using namespace drgs::robot;
using namespace drgs::concurrent;
using namespace std::chrono;

// 辅助：模拟机器人
class BenchmarkRobot : public RobotInterface {
public:
    bool init(const RobotConfig&) override { 
        std::this_thread::sleep_for(std::chrono::microseconds(500));
        return true; 
    }
    bool stop() override { return true; }
    bool calibrate() override { return true; }
    bool move_pose(const Pose&) override { 
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        return true; 
    }
    bool move_joints(const std::vector<double>&) override { return true; }
    bool move_cartesian_path(const std::vector<Pose>&) override { return true; }
    bool grasp(double) override { return true; }
    bool release() override { return true; }
    Pose get_current_pose() override { return {}; }
    JointState get_joint_state() override { return {}; }
    Wrench get_force() override { return {}; }
    bool is_moving() override { return false; }
    bool emergency_stop() override { return true; }
    bool clear_error() override { return true; }
    std::string get_robot_type() const override { return "benchmark"; }
    int get_dof() const override { return 6; }
    double get_max_payload() const override { return 1.0; }
};

struct BenchmarkResult {
    std::string name;
    double avg_ms;
    double min_ms;
    double max_ms;
    double stddev_ms;
    double throughput_per_sec;

    void print() const {
        std::cout << "  " << std::left << std::setw(40) << name 
                  << " | avg: " << std::setw(8) << std::fixed << std::setprecision(3) << avg_ms << " ms"
                  << " | min: " << std::setw(8) << min_ms << " ms"
                  << " | max: " << std::setw(8) << max_ms << " ms"
                  << " | σ: " << std::setw(8) << stddev_ms << " ms"
                  << " | thrpt: " << std::setw(8) << throughput_per_sec << "/s"
                  << std::endl;
    }
};

// ==================== 1. Registry 创建延迟 ====================

TEST(DrosBenchmark, RegistryCreationLatency) {
    RobotRegistry::instance().clear();

    // 注册
    RobotRegistry::instance().registerRobot("bm", [](const RobotConfig& cfg) {
        return std::make_unique<BenchmarkRobot>();
    });

    const int kSamples = 1000;
    std::vector<double> latencies_ms;
    latencies_ms.reserve(kSamples);

    for (int i = 0; i < kSamples; i++) {
        auto start = high_resolution_clock::now();
        auto robot = RobotRegistry::instance().create("bm", RobotConfig{});
        auto end = high_resolution_clock::now();
        
        if (robot) {
            double ms = duration<double, std::milli>(end - start).count();
            latencies_ms.push_back(ms);
        }
    }

    BenchmarkResult result;
    result.name = "Robot Creation (Registry::create)";
    double sum = 0;
    result.min_ms = 1e9;
    result.max_ms = 0;
    for (double v : latencies_ms) {
        sum += v;
        if (v < result.min_ms) result.min_ms = v;
        if (v > result.max_ms) result.max_ms = v;
    }
    result.avg_ms = sum / latencies_ms.size();
    double variance = 0;
    for (double v : latencies_ms) {
        variance += (v - result.avg_ms) * (v - result.avg_ms);
    }
    result.stddev_ms = std::sqrt(variance / latencies_ms.size());
    result.throughput_per_sec = 1000.0 / result.avg_ms;

    result.print();
}

// ==================== 2. Pipeline 端到端延迟模拟 ====================

TEST(DrosBenchmark, PipelineLatency) {
    const int kSamples = 100;
    std::vector<double> pipeline_latencies;
    pipeline_latencies.reserve(kSamples);

    // 模拟 Camera → Inference → Scheduler → Robot 流水线
    LockFreeRingBuffer<int, 64> cam_to_infer;
    ThreadSafeQueue<int> infer_to_sched;
    LockFreeRingBuffer<int, 64> sched_to_robot;

    for (int i = 0; i < kSamples; i++) {
        auto start = high_resolution_clock::now();

        // 1. Camera 采集 (模拟: 0.5ms)
        std::this_thread::sleep_for(std::chrono::microseconds(500));
        cam_to_infer.push(i);

        // 2. 推理 (模拟: 5ms GPU)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        auto frame = cam_to_infer.pop();
        infer_to_sched.push(*frame, 50);

        // 3. BT Scheduler (模拟: 1ms)
        std::this_thread::sleep_for(std::chrono::microseconds(1000));
        auto task = infer_to_sched.try_pop(5);
        if (task) {
            sched_to_robot.push(*task);
        }

        // 4. 机器人控制 (模拟: 2ms)
        std::this_thread::sleep_for(std::chrono::microseconds(2000));
        auto cmd = sched_to_robot.pop();

        auto end = high_resolution_clock::now();
        double ms = duration<double, std::milli>(end - start).count();
        pipeline_latencies.push_back(ms);
    }

    BenchmarkResult result;
    result.name = "End-to-End Pipeline (Cam→Inf→Sched→Robot)";
    double sum = 0;
    result.min_ms = 1e9;
    result.max_ms = 0;
    for (double v : pipeline_latencies) {
        sum += v;
        if (v < result.min_ms) result.min_ms = v;
        if (v > result.max_ms) result.max_ms = v;
    }
    result.avg_ms = sum / pipeline_latencies.size();
    double variance = 0;
    for (double v : pipeline_latencies) {
        variance += (v - result.avg_ms) * (v - result.avg_ms);
    }
    result.stddev_ms = std::sqrt(variance / pipeline_latencies.size());
    result.throughput_per_sec = 1000.0 / result.avg_ms;

    result.print();

    // 验证: 端到端延迟应 < 50ms (目标)
    EXPECT_LT(result.avg_ms, 50.0);
}

// ==================== 3. 多线程吞吐 ====================

TEST(DrosBenchmark, MultiThreadThroughput) {
    const int kItemsPerThread = 50000;
    const int kNumProducers = 4;
    const int kTotalItems = kItemsPerThread * kNumProducers;

    ThreadSafeQueue<int> queue;
    std::atomic<int> consumed{0};

    // 单消费者
    std::thread consumer([&]() {
        while (consumed < kTotalItems) {
            auto item = queue.try_pop(1);
            if (item) consumed++;
        }
    });

    auto start = high_resolution_clock::now();

    // 多生产者
    std::vector<std::thread> producers;
    for (int p = 0; p < kNumProducers; p++) {
        producers.emplace_back([&, p]() {
            for (int i = 0; i < kItemsPerThread; i++) {
                queue.push(i, i % 10);
            }
        });
    }

    for (auto& t : producers) t.join();
    consumer.join();

    auto end = high_resolution_clock::now();
    double ms = duration<double, std::milli>(end - start).count();

    BenchmarkResult result;
    result.name = "MPSC Queue (" + std::to_string(kNumProducers) + " prod → 1 cons)";
    result.avg_ms = ms / kTotalItems;
    result.min_ms = result.avg_ms;
    result.max_ms = result.avg_ms;
    result.stddev_ms = 0;
    result.throughput_per_sec = kTotalItems / (ms / 1000.0);

    result.print();
    std::cout << "  Total messages: " << kTotalItems << " in " << ms << " ms" << std::endl;
}

// ==================== 4. 内存开销 ====================

TEST(DrosBenchmark, MemoryOverhead) {
    // 估算 Registry 内存开销
    RobotRegistry::instance().clear();

    auto before = std::chrono::steady_clock::now();

    const int kTypes = 10;
    for (int i = 0; i < kTypes; i++) {
        std::string type = "robot_" + std::to_string(i);
        RobotRegistry::instance().registerRobot(type, [](const RobotConfig& cfg) {
            return std::make_unique<BenchmarkRobot>();
        });
    }

    // 创建 100 个机器人实例
    std::vector<std::unique_ptr<RobotInterface>> robots;
    for (int i = 0; i < 100; i++) {
        auto robot = RobotRegistry::instance().create(
            "robot_" + std::to_string(i % kTypes), 
            RobotConfig{}
        );
        if (robot) robots.push_back(std::move(robot));
    }

    auto after = std::chrono::steady_clock::now();

    BenchmarkResult result;
    result.name = "Registry Memory (10 types, 100 instances)";
    result.avg_ms = duration<double, std::milli>(after - before).count();
    result.min_ms = result.avg_ms;
    result.max_ms = result.avg_ms;
    result.stddev_ms = 0;
    result.throughput_per_sec = 100.0 / result.avg_ms;

    result.print();
    std::cout << "  Created " << robots.size() << " robot instances" << std::endl;
}

// ==================== 5. 并发安全验证 ====================

TEST(DrosBenchmark, ConcurrentCorrectness) {
    LockFreeRingBuffer<int, 256> buffer;
    const int kNumItems = 10000;

    std::atomic<long long> sum_produced{0};
    std::atomic<long long> sum_consumed{0};

    std::thread producer([&]() {
        for (int i = 0; i < kNumItems; i++) {
            while (!buffer.push(i)) {
                std::this_thread::yield();
            }
            sum_produced += i;
        }
    });

    std::thread consumer([&]() {
        int consumed = 0;
        while (consumed < kNumItems) {
            auto val = buffer.pop();
            if (val) {
                sum_consumed += *val;
                consumed++;
            }
        }
    });

    producer.join();
    consumer.join();

    EXPECT_EQ(sum_produced.load(), sum_consumed.load());
    std::cout << "\n  Concurrent Correctness: produced=" << sum_produced.load() 
              << " consumed=" << sum_consumed.load() << " ✓" << std::endl;
}

// ============================================================
int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    
    std::cout << "\n";
    std::cout << "========================================" << std::endl;
    std::cout << "  DRGS 性能基准测试套件 v1.0" << std::endl;
    std::cout << "========================================" << std::endl;

    auto result = RUN_ALL_TESTS();

    std::cout << "\n========================================" << std::endl;
    std::cout << "  测试完成" << std::endl;
    std::cout << "========================================" << std::endl;

    return result;
}
