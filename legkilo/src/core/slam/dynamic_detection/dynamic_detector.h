// SPDX-License-Identifier: MIT
// Paper-based Uni-Mapper online dynamic object detection (T-IV 2025, Sec. IV).
#ifndef LEG_KILO_DYNAMIC_DETECTOR_H_
#define LEG_KILO_DYNAMIC_DETECTOR_H_

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace legkilo::dynamic_detection {

using Points = std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>>;

enum class GroundSupport { Coarse, Observed };
enum class Label : std::uint8_t { Other = 0, Ground = 1, Candidate = 2, Dynamic = 3, Invalid = 255 };

struct Config {
    double coarse_size = 2.0;            // paper L_c (m)
    double fine_size = 0.2;              // paper L_f (m)
    double ground_angle_deg = 30.0;      // Eq. (3)
    double ground_margin = 0.1;          // Eq. (4) (m)
    double planar_variance = 0.01;       // m^2; implementation choice
    int min_plane_points = 6;
    int history_size = 10;               // previous accumulated keyframes
    double p_free = 0.7;                 // inverse sensor model; implementation choice
    double p_occupied = 0.3;
    double threshold = 0.5;              // Algorithm 1
    int min_free_hits = 1;
    double max_free_height = 4.0;        // finite cap for unbounded columns (m)
    GroundSupport support = GroundSupport::Coarse;
    void validate() const;
};

struct Stats {
    std::size_t input = 0, valid = 0, ground = 0, candidates = 0, dynamic = 0;
    std::size_t coarse_voxels = 0, ground_voxels = 0, occupied_voxels = 0, free_columns = 0;
    std::size_t previous_keyframes = 0;
    double processing_ms = 0.0;
};

struct Result {
    // Exactly one entry for each input point, in input order. Other means
    // unknown/not a candidate, not proven static. Invalid is not retained.
    std::vector<Label> labels;
    std::vector<float> probability;
    std::vector<std::uint16_t> free_hits, occupied_hits;
    Stats stats;
};

// Input must already be in a FIXED, gravity-aligned world frame. The caller
// accumulates scans and applies pose/gravity transformations. NOT thread-safe:
// a single processing thread owns the history for a single mapping session.
class Detector {
public:
    explicit Detector(Config config = {});
    ~Detector();
    Detector(const Detector&) = delete;
    Detector& operator=(const Detector&) = delete;
    Result process(const Points& points);
    void reset();
    std::size_t historySize() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace legkilo::dynamic_detection
#endif
