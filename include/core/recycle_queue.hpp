#pragma once

#include <cstdint>
#include <mutex>
#include <vector>

namespace vp {

/**
 * 缓冲槽位归还令牌：
 * VideoFrame 的自定义 Deleter 只负责把 (generation, slot_index) 投递到此队列，
 * 避免在任意消费线程或持锁回调中直接执行 VIDIOC_QBUF。
 */
struct RecycleToken {
    uint64_t generation = 0;
    uint32_t slot_index = 0;
};

class RecycleQueue {
public:
    void push(RecycleToken token) {
        std::lock_guard<std::mutex> lock(mutex_);
        tokens_.push_back(token);
    }

    void drain(std::vector<RecycleToken>& out) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (tokens_.empty()) {
            return;
        }
        out.insert(out.end(), tokens_.begin(), tokens_.end());
        tokens_.clear();
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        tokens_.clear();
    }

private:
    std::mutex mutex_;
    std::vector<RecycleToken> tokens_;
};

}  // namespace vp
