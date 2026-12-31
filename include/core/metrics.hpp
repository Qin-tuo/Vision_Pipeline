#pragma once

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace vp {

/**
 * M2 量化对照统计器：
 * 记录每秒窗口与全程汇总的采集帧率、上屏不同源帧率、翻页次数、丢帧原因、
 * 进程单核等价 CPU%（/proc/self/stat）、单帧拷贝耗时及 dq->flip P50/P95/P99 延迟。
 */
class Metrics {
public:
    void start(uint64_t now_ns) {
        start_ns_ = now_ns;
        window_start_ns_ = now_ns;
        last_cpu_ticks_ = readProcessCpuTicks();
        window_cpu_ticks_ = last_cpu_ticks_;
        clk_tck_ = sysconf(_SC_CLK_TCK);
        if (clk_tck_ <= 0) {
            clk_tck_ = 100;
        }
    }

    void onCapture(uint64_t seq, uint32_t in_flight) {
        if (has_last_seq_ && seq > last_seq_ + 1) {
            uint64_t gap = seq - last_seq_ - 1;
            win_seq_gaps_ += gap;
            tot_seq_gaps_ += gap;
        }
        has_last_seq_ = true;
        last_seq_ = seq;
        ++win_captured_;
        ++tot_captured_;
        if (in_flight > peak_in_flight_) {
            peak_in_flight_ = in_flight;
        }
    }

    void onDropBusy() {
        ++win_drop_busy_;
        ++tot_drop_busy_;
    }

    void onDropOther() {
        ++win_drop_other_;
        ++tot_drop_other_;
    }

    void onCopyDone(uint64_t copy_us) {
        win_copy_us_ += copy_us;
        ++win_copy_cnt_;
        tot_copy_us_ += copy_us;
        ++tot_copy_cnt_;
    }

    void onFlipComplete(uint64_t dq_to_flip_us, bool is_unique_source) {
        ++win_flips_;
        ++tot_flips_;
        if (is_unique_source) {
            ++win_unique_;
            ++tot_unique_;
        }
        latencies_us_.push_back(dq_to_flip_us);
    }

    struct Snapshot {
        double cap_fps = 0.0;
        double flip_fps = 0.0;
        double cpu_pct = 0.0;
        double avg_copy_us = 0.0;
        double last_lat_us = 0.0;
        uint64_t total_dropped = 0;
    };

    Snapshot latestSnapshot() const { return last_snapshot_; }

    bool maybeReportWindow(uint64_t now_ns, const char* tag,
                           const std::string& extra_suffix = "") {
        uint64_t elapsed_ns = now_ns - window_start_ns_;
        if (elapsed_ns < 1000000000ULL) {
            return false;
        }
        double sec = static_cast<double>(elapsed_ns) / 1e9;
        uint64_t cur_ticks = readProcessCpuTicks();
        double cpu_pct = 0.0;
        if (cur_ticks >= window_cpu_ticks_) {
            double cpu_sec = static_cast<double>(cur_ticks - window_cpu_ticks_) /
                             static_cast<double>(clk_tck_);
            cpu_pct = (cpu_sec / sec) * 100.0;
        }
        double avg_copy_us = win_copy_cnt_
                                 ? static_cast<double>(win_copy_us_) / static_cast<double>(win_copy_cnt_)
                                 : 0.0;

        last_snapshot_.cap_fps = win_captured_ / sec;
        last_snapshot_.flip_fps = win_flips_ / sec;
        last_snapshot_.cpu_pct = cpu_pct;
        last_snapshot_.avg_copy_us = avg_copy_us;
        last_snapshot_.last_lat_us = latencies_us_.empty()
                                         ? 0.0
                                         : static_cast<double>(latencies_us_.back());
        last_snapshot_.total_dropped = tot_drop_busy_ + tot_drop_other_ + tot_seq_gaps_;

        std::cout << std::fixed << std::setprecision(2)
                  << "[" << tag << "] cap_fps=" << last_snapshot_.cap_fps
                  << " unique_fps=" << (win_unique_ / sec)
                  << " flip_fps=" << last_snapshot_.flip_fps
                  << " cpu=" << cpu_pct << "%"
                  << " copy_us=" << avg_copy_us
                  << " drop_busy=" << win_drop_busy_
                  << " seq_gap=" << win_seq_gaps_
                  << " peak_inflight=" << peak_in_flight_
                  << extra_suffix
                  << "\n";

        window_start_ns_ = now_ns;
        window_cpu_ticks_ = cur_ticks;
        win_captured_ = 0;
        win_unique_ = 0;
        win_flips_ = 0;
        win_drop_busy_ = 0;
        win_drop_other_ = 0;
        win_seq_gaps_ = 0;
        win_copy_us_ = 0;
        win_copy_cnt_ = 0;
        return true;
    }

    void printSummary(uint64_t now_ns, const char* tag,
                      const std::string& extra_suffix = "") {
        double sec = static_cast<double>(now_ns - start_ns_) / 1e9;
        if (sec <= 0.0) {
            sec = 1e-9;
        }
        uint64_t cur_ticks = readProcessCpuTicks();
        double cpu_pct = 0.0;
        if (cur_ticks >= last_cpu_ticks_) {
            double cpu_sec = static_cast<double>(cur_ticks - last_cpu_ticks_) /
                             static_cast<double>(clk_tck_);
            cpu_pct = (cpu_sec / sec) * 100.0;
        }
        double avg_copy_us = tot_copy_cnt_
                                 ? static_cast<double>(tot_copy_us_) / static_cast<double>(tot_copy_cnt_)
                                 : 0.0;

        uint64_t p50 = percentile(0.50);
        uint64_t p95 = percentile(0.95);
        uint64_t p99 = percentile(0.99);

        std::cout << std::fixed << std::setprecision(2)
                  << "[" << tag << " SUMMARY] duration=" << sec << "s"
                  << " cap_fps=" << (tot_captured_ / sec)
                  << " unique_fps=" << (tot_unique_ / sec)
                  << " flip_fps=" << (tot_flips_ / sec)
                  << " cpu=" << cpu_pct << "%(1core=100%)"
                  << " avg_copy_us=" << avg_copy_us
                  << " dq_to_flip_us(P50/P95/P99)=" << p50 << "/" << p95 << "/" << p99
                  << " captured=" << tot_captured_
                  << " flips=" << tot_flips_
                  << " drop_busy=" << tot_drop_busy_
                  << " drop_other=" << tot_drop_other_
                  << " seq_gap=" << tot_seq_gaps_
                  << " peak_inflight=" << peak_in_flight_
                  << extra_suffix
                  << "\n";
    }

private:
    uint64_t percentile(double q) const {
        if (latencies_us_.empty()) {
            return 0;
        }
        std::vector<uint64_t> sorted = latencies_us_;
        std::sort(sorted.begin(), sorted.end());
        size_t idx = static_cast<size_t>(q * static_cast<double>(sorted.size() - 1));
        return sorted[idx];
    }

    static uint64_t readProcessCpuTicks() {
        std::ifstream f("/proc/self/stat");
        std::string line;
        if (!std::getline(f, line)) {
            return 0;
        }
        size_t rparen = line.rfind(')');
        if (rparen == std::string::npos || rparen + 2 >= line.size()) {
            return 0;
        }
        std::istringstream iss(line.substr(rparen + 2));
        std::string tok;
        // 字段索引自 comm 后第 3 项 (state) 开始：utime=14 -> idx 11, stime=15 -> idx 12
        uint64_t utime = 0;
        uint64_t stime = 0;
        for (int i = 0; i <= 12; ++i) {
            if (!(iss >> tok)) {
                return 0;
            }
            if (i == 11) {
                utime = std::stoull(tok);
            } else if (i == 12) {
                stime = std::stoull(tok);
            }
        }
        return utime + stime;
    }

    uint64_t start_ns_ = 0;
    uint64_t window_start_ns_ = 0;
    uint64_t last_cpu_ticks_ = 0;
    uint64_t window_cpu_ticks_ = 0;
    long clk_tck_ = 100;

    bool has_last_seq_ = false;
    uint64_t last_seq_ = 0;

    uint64_t win_captured_ = 0;
    uint64_t win_unique_ = 0;
    uint64_t win_flips_ = 0;
    uint64_t win_drop_busy_ = 0;
    uint64_t win_drop_other_ = 0;
    uint64_t win_seq_gaps_ = 0;
    uint64_t win_copy_us_ = 0;
    uint64_t win_copy_cnt_ = 0;

    uint64_t tot_captured_ = 0;
    uint64_t tot_unique_ = 0;
    uint64_t tot_flips_ = 0;
    uint64_t tot_drop_busy_ = 0;
    uint64_t tot_drop_other_ = 0;
    uint64_t tot_seq_gaps_ = 0;
    uint64_t tot_copy_us_ = 0;
    uint64_t tot_copy_cnt_ = 0;

    uint32_t peak_in_flight_ = 0;
    Snapshot last_snapshot_{};
    std::vector<uint64_t> latencies_us_;
};

}  // namespace vp
