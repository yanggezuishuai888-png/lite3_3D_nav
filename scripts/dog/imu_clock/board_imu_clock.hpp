#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace lite3 {

class BoardImuClock {
public:
    enum class Status { WarmingUp, Ready, Dropped, Restart, Wrap };
    struct Result {
        Status status;
        int64_t stamp_ns{0};
    };

    Result update(uint32_t tick, int64_t receive_ns, bool kernel_stamp) {
        if (receive_ns <= 0)
            return {Status::Dropped};
        if (!started_) {
            begin(tick, receive_ns, kernel_stamp);
            return {Status::WarmingUp};
        }

        const int64_t receive_delta = std::max<int64_t>(0, receive_ns - last_receive_ns_);
        const uint32_t step = tick - last_tick_;
        if (step == 0)
            return {Status::Dropped};

        // A forward step must be plausible relative to the host, including
        // short bursts. Unsigned subtraction also unwraps the 32-bit counter.
        const int64_t tick_span = static_cast<int64_t>(step) * kTickNs;
        const bool wrap = tick < last_tick_ && last_tick_ >= 0xf0000000U && tick < 0x10000000U;
        const int64_t tolerance = 250 * kTickNs + receive_delta / 100;
        const bool plausible = std::abs(tick_span - receive_delta) <= tolerance;
        if (!plausible || (tick < last_tick_ && !wrap)) {
            if (tick < last_tick_ && last_tick_ - tick <= 250 && receive_delta < 250 * kTickNs)
                return {Status::Dropped};
            // Isolated late packets cannot move the active epoch. Commit a
            // new epoch only after a coherent run on the candidate timeline.
            const uint32_t change = tick - restart_tick_;
            const int64_t candidate_dt = receive_ns - restart_receive_ns_;
            if (restart_count_ > 0 && change > 0 && change <= 100 &&
                candidate_dt >= 0 && candidate_dt <= 250 * kTickNs) {
                ++restart_count_;
            } else {
                restart_count_ = 1;
            }
            restart_tick_ = tick;
            restart_receive_ns_ = receive_ns;
            if (restart_count_ < 4)
                return {Status::Dropped};
            begin(tick, receive_ns, kernel_stamp);
            return {Status::Restart};
        }

        restart_count_ = 0;
        last_tick_ = tick;
        last_receive_ns_ = std::max(last_receive_ns_, receive_ns);
        elapsed_ticks_ += step;
        observe(receive_ns, kernel_stamp);
        if (anchor_count_ < 2)
            return {wrap ? Status::Wrap : Status::WarmingUp};

        const auto target = base_receive_ns_ + static_cast<int64_t>(
            std::llround(phase_ns_ + ns_per_tick_ * elapsed_ticks_));
        int64_t estimate = target;
        if (last_output_tick_ >= 0) {
            const int64_t advance = static_cast<int64_t>(std::llround(
                ns_per_tick_ * (elapsed_ticks_ - last_output_tick_)));
            const int64_t predicted = last_output_ns_ + advance;
            // Slew phase changes so model updates do not create timestamp jumps.
            constexpr int64_t max_phase_step_ns = 25'000;
            estimate = predicted + std::max(-max_phase_step_ns,
                                          std::min(max_phase_step_ns, target - predicted));
        }
        if (estimate <= last_output_ns_ || estimate > receive_ns + 3 * kTickNs)
            return {Status::Dropped};
        last_output_ns_ = estimate;
        last_output_tick_ = elapsed_ticks_;
        return {wrap ? Status::Wrap : Status::Ready, estimate};
    }

private:
    static constexpr int64_t kTickNs = 1'000'000;
    static constexpr int64_t kWindowTicks = 2'000;
    static constexpr int kSamplesPerWindow = 1024;
    static constexpr int kAnchors = 12;
    struct Anchor {
        int64_t tick;
        int64_t offset_ns;
    };

    void begin(uint32_t tick, int64_t receive_ns, bool kernel_stamp) {
        started_ = true;
        last_tick_ = tick;
        last_receive_ns_ = receive_ns;
        base_receive_ns_ = receive_ns;
        elapsed_ticks_ = window_start_ = 0;
        last_output_tick_ = -1;
        restart_count_ = window_count_ = anchor_count_ = next_anchor_ = 0;
        ns_per_tick_ = kTickNs;
        phase_ns_ = 0.0;
        observe(receive_ns, kernel_stamp);
    }

    void observe(int64_t receive_ns, bool kernel_stamp) {
        if (elapsed_ticks_ - window_start_ >= kWindowTicks) {
            if (window_count_ >= 100) {
                // The low percentile rejects queueing without anchoring to a
                // single possibly noisy minimum or needing a two-way exchange.
                const int rank = window_count_ / 50;
                auto low = residuals_.begin() + rank;
                std::nth_element(residuals_.begin(), low, residuals_.begin() + window_count_);
                anchors_[next_anchor_] = *low;
                next_anchor_ = (next_anchor_ + 1) % kAnchors;
                if (anchor_count_ < kAnchors)
                    ++anchor_count_;
                fit();
            }
            window_count_ = 0;
            window_start_ = elapsed_ticks_;
        }
        if (kernel_stamp && window_count_ < kSamplesPerWindow) {
            residuals_[window_count_++] = {elapsed_ticks_,
                receive_ns - base_receive_ns_ - elapsed_ticks_ * kTickNs};
        }
    }

    void fit() {
        if (anchor_count_ < 2)
            return;
        const auto &origin = anchors_[0];
        double mean_x = 0.0;
        double mean_y = 0.0;
        for (int i = 0; i < anchor_count_; ++i) {
            mean_x += anchors_[i].tick - origin.tick;
            mean_y += anchors_[i].offset_ns;
        }
        mean_x /= anchor_count_;
        mean_y /= anchor_count_;
        double xx = 0.0;
        double xy = 0.0;
        for (int i = 0; i < anchor_count_; ++i) {
            const double x = (anchors_[i].tick - origin.tick) - mean_x;
            xx += x * x;
            xy += x * (anchors_[i].offset_ns - mean_y);
        }
        // Hold the nominal rate during startup. A 1 ms tick makes a short
        // observation baseline a poor estimate of clock frequency.
        const double skew = anchor_count_ >= 4 && xx > 0.0
            ? std::max(-500.0, std::min(500.0, xy / xx)) : 0.0;
        ns_per_tick_ = kTickNs + skew;
        phase_ns_ = mean_y - skew * (origin.tick + mean_x);
    }

    // Order residuals by their delay, independent of board tick ordering.
    friend bool operator<(const Anchor &a, const Anchor &b) {
        return a.offset_ns < b.offset_ns;
    }

    bool started_{false};
    uint32_t last_tick_{0}, restart_tick_{0};
    int64_t restart_receive_ns_{0}, last_receive_ns_{0}, base_receive_ns_{0};
    int64_t elapsed_ticks_{0}, window_start_{0}, last_output_ns_{0}, last_output_tick_{-1};
    int restart_count_{0}, window_count_{0}, anchor_count_{0}, next_anchor_{0};
    double ns_per_tick_{kTickNs}, phase_ns_{0.0};
    std::array<Anchor, kSamplesPerWindow> residuals_{};
    std::array<Anchor, kAnchors> anchors_{};
};

} // namespace lite3
