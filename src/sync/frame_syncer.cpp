#include "sync/frame_syncer.hpp"

#include <algorithm>
#include <limits>
#include <time.h>

namespace vp {

namespace {

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

}  // namespace

FrameSyncer::FrameSyncer(Config cfg)
    : cfg_(cfg),
      max_skew_ns_(static_cast<uint64_t>(cfg.max_skew_ms) * 1000000ULL),
      assembly_timeout_ns_(static_cast<uint64_t>(cfg.assembly_timeout_ms) * 1000000ULL),
      disconnect_timeout_ns_(static_cast<uint64_t>(cfg.disconnect_timeout_ms) * 1000000ULL),
      start_ns_(monotonicNowNs()),
      cams_(std::max<uint32_t>(1, cfg.camera_count)) {
    std::lock_guard<std::mutex> lock(mutex_);
    refreshOnlineMaskLocked();
}

void FrameSyncer::setCallback(SyncCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    callback_ = std::move(cb);
}

void FrameSyncer::resetStart(uint64_t now_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    start_ns_ = now_ns;
    for (auto& c : cams_) {
        c.last_rx_ns = 0;
        c.ever_seen = false;
        c.online = true;
        c.queue.clear();
    }
    refreshOnlineMaskLocked();
}

void FrameSyncer::refreshOnlineMaskLocked() {
    uint32_t mask = 0;
    for (size_t i = 0; i < cams_.size() && i < 32; ++i) {
        if (cams_[i].online) {
            mask |= (1u << i);
        }
    }
    stats_.online_mask = mask;
}

void FrameSyncer::pushFrame(VideoFramePtr frame) {
    if (!frame || frame->cam_id >= cams_.size()) {
        return;
    }

    std::vector<FrameSet> ready;
    SyncCallback cb;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const uint64_t rx_ns = frame->dq_mono_ns ? frame->dq_mono_ns : monotonicNowNs();
        CamState& cam = cams_[frame->cam_id];
        cam.last_rx_ns = rx_ns;
        if (!cam.online) {
            cam.online = true;
            ++stats_.recovery_events;
            refreshOnlineMaskLocked();
        }
        cam.ever_seen = true;

        if (cam.queue.size() >= cfg_.max_queue_per_cam) {
            cam.queue.pop_front();
            ++stats_.dropped_stale_frames;
        }
        cam.queue.push_back(std::move(frame));

        tryMatchLocked(ready);
        cb = callback_;
    }

    if (cb) {
        for (auto& fs : ready) {
            cb(std::move(fs));
        }
    }
}

bool FrameSyncer::buildBestMatchLocked(const std::vector<uint32_t>& online_cams,
                                       FrameSet& out_set) {
    const size_t k = online_cams.size();
    if (k == 0) {
        return false;
    }
    for (uint32_t cid : online_cams) {
        if (cams_[cid].queue.empty()) {
            return false;
        }
    }

    std::vector<size_t> cur(k, 0);
    std::vector<size_t> best(k, 0);
    uint64_t best_skew = std::numeric_limits<uint64_t>::max();
    uint64_t best_min_pts = 0;

    auto dfs = [&](auto& self, size_t depth, uint64_t cur_min, uint64_t cur_max) -> void {
        if (depth == k) {
            uint64_t skew = cur_max - cur_min;
            if (skew < best_skew) {
                best_skew = skew;
                best_min_pts = cur_min;
                best = cur;
            }
            return;
        }
        const auto& q = cams_[online_cams[depth]].queue;
        for (size_t idx = 0; idx < q.size(); ++idx) {
            uint64_t pts = q[idx]->pts_ns;
            uint64_t nmin = (depth == 0) ? pts : std::min(cur_min, pts);
            uint64_t nmax = (depth == 0) ? pts : std::max(cur_max, pts);
            if ((nmax - nmin) >= best_skew) {
                continue;
            }
            cur[depth] = idx;
            self(self, depth + 1, nmin, nmax);
        }
    };
    dfs(dfs, 0, 0, 0);

    if (best_skew > max_skew_ns_) {
        size_t oldest_pos = 0;
        uint64_t oldest_pts = cams_[online_cams[0]].queue.front()->pts_ns;
        for (size_t i = 1; i < k; ++i) {
            uint64_t p = cams_[online_cams[i]].queue.front()->pts_ns;
            if (p < oldest_pts) {
                oldest_pts = p;
                oldest_pos = i;
            }
        }
        cams_[online_cams[oldest_pos]].queue.pop_front();
        ++stats_.dropped_stale_frames;
        return false;
    }

    out_set = FrameSet{};
    out_set.ref_pts_ns = best_min_pts;
    out_set.max_skew_ns = best_skew;
    out_set.expected_cameras = cfg_.camera_count;
    out_set.online_mask = stats_.online_mask;
    out_set.degraded = (k < cfg_.camera_count);
    out_set.frames.reserve(k);

    for (size_t i = 0; i < k; ++i) {
        auto& q = cams_[online_cams[i]].queue;
        const size_t pick = best[i];
        for (size_t d = 0; d < pick; ++d) {
            q.pop_front();
            ++stats_.dropped_stale_frames;
        }
        out_set.frames.push_back(std::move(q.front()));
        q.pop_front();
    }

    stats_.last_skew_us = best_skew / 1000ULL;
    if (stats_.last_skew_us > stats_.max_skew_us) {
        stats_.max_skew_us = stats_.last_skew_us;
    }
    if (out_set.degraded) {
        ++stats_.degraded_sets;
    } else {
        ++stats_.synced_sets;
    }
    return true;
}

void FrameSyncer::tryMatchLocked(std::vector<FrameSet>& out_sets) {
    std::vector<uint32_t> online_cams;
    online_cams.reserve(cams_.size());
    for (uint32_t i = 0; i < cams_.size(); ++i) {
        if (cams_[i].online) {
            online_cams.push_back(i);
        }
    }
    if (online_cams.empty()) {
        return;
    }

    for (int iter = 0; iter < 16; ++iter) {
        bool all_non_empty = true;
        for (uint32_t cid : online_cams) {
            if (cams_[cid].queue.empty()) {
                all_non_empty = false;
                break;
            }
        }
        if (!all_non_empty) {
            break;
        }
        FrameSet fs;
        if (buildBestMatchLocked(online_cams, fs)) {
            out_sets.push_back(std::move(fs));
        }
    }
}

void FrameSyncer::tick(uint64_t now_ns) {
    std::vector<FrameSet> ready;
    SyncCallback cb;
    {
        std::lock_guard<std::mutex> lock(mutex_);

        bool status_changed = false;
        for (size_t i = 0; i < cams_.size(); ++i) {
            CamState& cam = cams_[i];
            if (!cam.online) {
                continue;
            }
            uint64_t ref_ns = cam.ever_seen ? cam.last_rx_ns : start_ns_;
            if (now_ns > ref_ns && (now_ns - ref_ns) > disconnect_timeout_ns_) {
                cam.online = false;
                stats_.dropped_stale_frames += cam.queue.size();
                cam.queue.clear();
                ++stats_.disconnect_events;
                status_changed = true;
            }
        }
        if (status_changed) {
            refreshOnlineMaskLocked();
            tryMatchLocked(ready);
        }

        bool timed_out = false;
        for (const auto& cam : cams_) {
            if (cam.online && !cam.queue.empty()) {
                uint64_t age = (now_ns > cam.queue.front()->pts_ns)
                                   ? (now_ns - cam.queue.front()->pts_ns)
                                   : 0;
                if (age > assembly_timeout_ns_) {
                    timed_out = true;
                    break;
                }
            }
        }
        if (timed_out) {
            FrameSet fs;
            fs.expected_cameras = cfg_.camera_count;
            fs.online_mask = stats_.online_mask;
            fs.degraded = true;
            uint64_t min_pts = std::numeric_limits<uint64_t>::max();
            uint64_t max_pts = 0;
            for (auto& cam : cams_) {
                if (!cam.online || cam.queue.empty()) {
                    continue;
                }
                if (cam.queue.size() > 1) {
                    stats_.dropped_stale_frames += (cam.queue.size() - 1);
                    VideoFramePtr newest = std::move(cam.queue.back());
                    cam.queue.clear();
                    min_pts = std::min(min_pts, newest->pts_ns);
                    max_pts = std::max(max_pts, newest->pts_ns);
                    fs.frames.push_back(std::move(newest));
                } else {
                    min_pts = std::min(min_pts, cam.queue.front()->pts_ns);
                    max_pts = std::max(max_pts, cam.queue.front()->pts_ns);
                    fs.frames.push_back(std::move(cam.queue.front()));
                    cam.queue.pop_front();
                }
            }
            if (!fs.frames.empty()) {
                fs.ref_pts_ns = min_pts;
                fs.max_skew_ns = (max_pts >= min_pts) ? (max_pts - min_pts) : 0;
                stats_.last_skew_us = fs.max_skew_ns / 1000ULL;
                if (stats_.last_skew_us > stats_.max_skew_us) {
                    stats_.max_skew_us = stats_.last_skew_us;
                }
                ++stats_.degraded_sets;
                ready.push_back(std::move(fs));
            }
        }

        cb = callback_;
    }

    if (cb) {
        for (auto& fs : ready) {
            cb(std::move(fs));
        }
    }
}

FrameSyncer::Stats FrameSyncer::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

}  // namespace vp
