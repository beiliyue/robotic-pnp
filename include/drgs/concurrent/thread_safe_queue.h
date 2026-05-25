#ifndef DRGS_THREAD_SAFE_QUEUE_H
#define DRGS_THREAD_SAFE_QUEUE_H

/**
 * ============================================================
 * ThreadSafeQueue — 线程安全优先队列（MPSC）
 *
 * 用于行为树调度器：
 *   - 多生产者：检测线程、视觉伺服线程
 *   - 单消费者：BT Scheduler 线程
 *   - 按优先级调度
 *
 * 使用 condition_variable 实现阻塞等待。
 * ============================================================
 */

#include <queue>
#include <mutex>
#include <condition_variable>
#include <optional>
#include <chrono>
#include <vector>

namespace drgs {
namespace concurrent {

template<typename T>
class ThreadSafeQueue {
public:
    ThreadSafeQueue() = default;

    /// 推入元素
    void push(T item, int priority = 0) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            queue_.emplace(priority, std::move(item));
        }
        cv_.notify_one();
    }

    /// 阻塞弹出
    T pop() {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this]() {
            return !queue_.empty() || shutdown_;
        });

        if (shutdown_ && queue_.empty()) {
            throw std::runtime_error("ThreadSafeQueue: pop on shutdown queue");
        }

        auto item = std::move(queue_.top().second);
        queue_.pop();
        return item;
    }

    /// 尝试弹出（非阻塞/超时）
    std::optional<T> try_pop(int timeout_ms = 10) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                          [this]() { return !queue_.empty() || shutdown_; })) {
            return std::nullopt;
        }

        if (queue_.empty()) {
            return std::nullopt;
        }

        auto item = std::move(queue_.top().second);
        queue_.pop();
        return item;
    }

    /// 获取当前大小
    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

    /// 是否为空
    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

    /// 清空队列
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        while (!queue_.empty()) queue_.pop();
    }

    /// 优雅关闭（唤醒所有等待线程）
    void shutdown() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            shutdown_ = true;
        }
        cv_.notify_all();
    }

    /// 唤醒（可安全重复调用）
    void reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        shutdown_ = false;
    }

    /// 批量推入
    void push_batch(std::vector<std::pair<T, int>> items) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& [item, priority] : items) {
                queue_.emplace(priority, std::move(item));
            }
        }
        cv_.notify_all();
    }

private:
    struct PrioritizedItem {
        int priority;
        T item;

        bool operator<(const PrioritizedItem& other) const {
            return priority < other.priority;
        }
    };

    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::priority_queue<PrioritizedItem> queue_;
    bool shutdown_ = false;

    ThreadSafeQueue(const ThreadSafeQueue&) = delete;
    ThreadSafeQueue& operator=(const ThreadSafeQueue&) = delete;
};

} // namespace concurrent
} // namespace drgs

#endif // DRGS_THREAD_SAFE_QUEUE_H
