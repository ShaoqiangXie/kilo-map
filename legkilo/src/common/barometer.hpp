// SPDX-License-Identifier: MIT
#ifndef LEGKILO_BAROMETER_HPP
#define LEGKILO_BAROMETER_HPP

#include <cmath>
#include <deque>
#include <optional>

namespace legkilo {

struct HeightSample {
    double timestamp = 0.0;  // corrected serial reception time [s]
    double height = 0.0;     // module height [m], positive upwards
};

// Caller provides synchronization. Never associate a future sample or extrapolate
// beyond max_age. A backwards clock requires restarting the mapping session.
class HeightBuffer {
   public:
    bool push(const HeightSample& sample) {
        if (!std::isfinite(sample.timestamp) || sample.timestamp < 0.0 || !std::isfinite(sample.height) ||
            sample.timestamp <= last_timestamp_) return false;
        last_timestamp_ = sample.timestamp;
        samples_.push_back(sample);
        if (samples_.size() > 4096) samples_.pop_front();
        return true;
    }

    std::optional<HeightSample> latestBefore(double frame_time, double max_age) {
        if (!std::isfinite(frame_time) || !std::isfinite(max_age) || max_age <= 0.0) return std::nullopt;
        while (samples_.size() > 1 && samples_[1].timestamp <= frame_time) samples_.pop_front();
        if (samples_.empty() || samples_.front().timestamp > frame_time ||
            frame_time - samples_.front().timestamp > max_age) return std::nullopt;
        return samples_.front();
    }

   private:
    double last_timestamp_ = -1.0;
    std::deque<HeightSample> samples_;
};

}  // namespace legkilo
#endif
