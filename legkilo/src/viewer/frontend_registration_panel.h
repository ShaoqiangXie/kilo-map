// SPDX-License-Identifier: MIT
#pragma once

#include <chrono>
#include <deque>
#include <mutex>
#include <vector>

#include "common/frontend_registration_result.h"

namespace legkilo {

class FrontendRegistrationPanel {
   public:
    static constexpr size_t kHistoryCapacity = 300;

    struct HistorySample {
        double frame;
        double match_percent;
        double p2p_p95;
        double ndt_p95;
        double processing_ms;
        double voxel_leaf;
        double probe_points;
        double target_points;
        double sampled_points;
    };

    struct Snapshot {
        FrontendRegistrationResult latest;
        std::vector<HistorySample> history;
        std::chrono::steady_clock::time_point received_at;
    };

    // Called by the frontend thread. Retains only scalar output, with bounded history.
    void update(const FrontendRegistrationResult& result);
    Snapshot snapshot() const;

    // Called only by the viewer thread; all ImGui state stays on that thread.
    void draw(bool* visible);

   private:
    mutable std::mutex mutex_;
    FrontendRegistrationResult latest_;
    std::deque<HistorySample> history_;
    std::chrono::steady_clock::time_point received_at_{};
};

}  // namespace legkilo
