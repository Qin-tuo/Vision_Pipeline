#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

namespace vp {

/**
 * 线程安全有界“丢旧保新”队列，用于隔离显示、AI 推理、网络发送等慢消费者背压。
 *
 * 契约：
 * - stop() 之后 push() 一律拒收并返回 false，被拒收元素在锁外析构；
 * - stop(false) 默认保留已入队元素供消费者排空，stop(true) 在锁外统一释放残留元素；
 * - 满队列淘汰的旧元素先移出临界区，在释放 mutex 后析构，避免归还回调持锁重入或阻塞。
 */
template <typename T>
class LeakyQueue {
public:
    explicit LeakyQueue(size_t capacity = 1) : capacity_(capacity ? capacity : 1) {}

    bool push(T item) {
        std::optional<T> evicted;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopped_) {
                return false;  // item 在锁外析构
            }
            if (queue_.size() >= capacity_) {
                evicted.emplace(std::move(queue_.front()));
                queue_.pop_front();
                ++dropped_;
            }
            queue_.push_back(std::move(item));
            cv_.notify_one();
        }
        return true;  // evicted 若有值，此处已在锁外析构
    }

    bool pop(T& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this]() { return stopped_ || !queue_.empty(); });
        if (queue_.empty()) {
            return false;
        }
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    bool tryPop(T& out) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
            return false;
        }
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    void stop(bool drop_pending = false) {
        std::deque<T> pending_to_drop;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
            if (drop_pending) {
                pending_to_drop.swap(queue_);
            }
            cv_.notify_all();
        }
        // pending_to_drop 在锁外析构
    }

    uint64_t droppedCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_;
    }

    bool isStopped() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return stopped_;
    }

private:
    size_t capacity_ = 1;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<T> queue_;
    bool stopped_ = false;
    uint64_t dropped_ = 0;
};

}  // namespace vp
