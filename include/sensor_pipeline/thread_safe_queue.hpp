#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

namespace sensor_pipeline
{

    // 队列满时的处理策略，字符串（来自 yaml）到枚举的转换在读取参数处完成，
    // 队列本身只认类型安全的枚举值。
    enum class QueueFullPolicy
    {
        BLOCK,        // 阻塞直到有空位（可能导致上游卡顿，适合数据不能丢的场景）
        DROP_OLDEST,  // 丢弃队首（最旧）元素，为新元素腾位置（默认，适合实时传感器流）
        DROP_NEWEST   // 丢弃本次要插入的新元素，保留队列现状
    };

    template <typename T>
    class ThreadSafeQueue
    {
    public:
    explicit ThreadSafeQueue(
        size_t capacity = 100,
        QueueFullPolicy policy = QueueFullPolicy::DROP_OLDEST)
    : capacity_(capacity), policy_(policy)
    {
    }

    ThreadSafeQueue(const ThreadSafeQueue &) = delete;
    ThreadSafeQueue & operator=(const ThreadSafeQueue &) = delete;

    // 入队。返回 false 表示该元素被丢弃（仅在 DROP_NEWEST 且队列已满，
    // 或队列已 shutdown 时发生）。
    bool push(T item)
    {
        std::unique_lock<std::mutex> lock(mutex_);

        if (capacity_ > 0 && queue_.size() >= capacity_) {
        switch (policy_) {
            case QueueFullPolicy::BLOCK:
            cv_not_full_.wait(lock, [this] {
                return shutdown_ || queue_.size() < capacity_;
            });
            if (shutdown_) {
                return false;
            }
            break;
            case QueueFullPolicy::DROP_OLDEST:
            queue_.pop_front();
            break;
            case QueueFullPolicy::DROP_NEWEST:
            return false;
        }
        }

        if (shutdown_) {
        return false;
        }

        queue_.push_back(std::move(item));
        lock.unlock();
        cv_not_empty_.notify_one();
        return true;
    }

    // 阻塞式取出。若队列已 shutdown 且为空，返回 std::nullopt（调用方应据此退出循环）。
    std::optional<T> wait_and_pop()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_not_empty_.wait(lock, [this] { return shutdown_ || !queue_.empty(); });

        if (queue_.empty()) {
        return std::nullopt;
        }

        T item = std::move(queue_.front());
        queue_.pop_front();
        lock.unlock();
        cv_not_full_.notify_one();
        return item;
    }

    // 非阻塞取出，队列为空时立即返回 std::nullopt。
    std::optional<T> try_pop()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
        return std::nullopt;
        }
        T item = std::move(queue_.front());
        queue_.pop_front();
        cv_not_full_.notify_one();
        return item;
    }

    size_t size() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

    bool empty() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

    // 关闭队列：唤醒所有等待中的线程，用于节点优雅退出。
    // 调用后 push 一律失败，wait_and_pop 在队列耗尽后返回 nullopt。
    void shutdown()
    {
        {
        std::lock_guard<std::mutex> lock(mutex_);
        shutdown_ = true;
        }
        cv_not_empty_.notify_all();
        cv_not_full_.notify_all();
    }

    bool is_shutdown() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return shutdown_;
    }

    private:
    mutable std::mutex mutex_;     //mutable 关键字允许在 const 成员函数中修改该成员变量
    std::condition_variable cv_not_empty_;
    std::condition_variable cv_not_full_;
    std::deque<T> queue_;
    size_t capacity_;
    QueueFullPolicy policy_;
    bool shutdown_{false};
    };

}  // namespace sensor_pipeline