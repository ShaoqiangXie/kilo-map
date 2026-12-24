// SPDX-License-Identifier: MIT
#include "core/slam/dynamic_detection/dynamic_detector.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace legkilo::dynamic_detection {
namespace {
using Int = std::int64_t;
struct XY { Int x, y; bool operator==(const XY& r) const { return x == r.x && y == r.y; } };
struct XYZ { Int x, y, z; bool operator==(const XYZ& r) const { return x == r.x && y == r.y && z == r.z; } XY xy() const { return {x,y}; } };
inline std::size_t combine(std::size_t a, Int b) {
    return a ^ (std::hash<Int>{}(b) + 0x9e3779b97f4a7c15ULL + (a << 6) + (a >> 2));
}
struct HashXY { std::size_t operator()(const XY& v) const { return combine(std::hash<Int>{}(v.x), v.y); } };
struct HashXYZ { std::size_t operator()(const XYZ& v) const { return combine(HashXY{}(v.xy()), v.z); } };
XYZ indexOf(const Eigen::Vector3d& p, double leaf) {
    return {static_cast<Int>(std::floor(p.x()/leaf)), static_cast<Int>(std::floor(p.y()/leaf)), static_cast<Int>(std::floor(p.z()/leaf))};
}
// Avoid UB for malformed coordinates, and overflow for neighbor indices.
bool validPoint(const Eigen::Vector3d& p, double leaf) {
    return p.allFinite() && p.cwiseAbs().maxCoeff()/leaf < 1e12;
}
struct Plane {
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
};
struct Cell {
    std::vector<std::size_t> indices;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d m2 = Eigen::Matrix3d::Zero();
    void add(std::size_t i, const Eigen::Vector3d& p) {
        indices.push_back(i);
        const Eigen::Vector3d delta = p - mean;
        mean += delta / static_cast<double>(indices.size());
        m2.noalias() += delta * (p - mean).transpose();
    }
};
struct Interval { Int lower, upper; }; // z indices excluded at both endpoints
struct Measurement {
    std::unordered_set<XYZ,HashXYZ> occupied;
    std::unordered_map<XY,Interval,HashXY> free;
    // Eq. (8): the occupied hit has precedence over inferred free space.
    int query(const XYZ& v) const {
        if (occupied.find(v) != occupied.end()) return -1;
        const auto it = free.find(v.xy());
        return it != free.end() && it->second.lower < v.z && v.z < it->second.upper ? 1 : 0;
    }
};
struct ColumnPlane { Plane plane; bool observed; Int z; };
struct Evidence { std::uint16_t free = 0, occupied = 0; double probability = 0.5; };
double logit(double p) { return std::log(p/(1.0-p)); }
}  // namespace

void Config::validate() const {
    const double ratio = coarse_size / fine_size;
    if (!std::isfinite(ratio) || !std::isfinite(coarse_size) || !std::isfinite(fine_size) ||
        fine_size <= 0 || coarse_size < fine_size || ratio > 64 || std::abs(ratio-std::round(ratio)) > 1e-8 ||
        !std::isfinite(ground_angle_deg) || !(ground_angle_deg > 0 && ground_angle_deg < 90) ||
        !std::isfinite(ground_margin) || ground_margin < 0 || !std::isfinite(planar_variance) || planar_variance < 0 ||
        min_plane_points < 3 || history_size < 1 || history_size > 1000 || min_free_hits < 1 || min_free_hits > history_size ||
        !(p_free > 0.5 && p_free < 1.0) || !(p_occupied > 0.0 && p_occupied < 0.5) || !(threshold >= 0.5 && threshold < 1.0) ||
        !std::isfinite(max_free_height) || max_free_height <= fine_size || max_free_height / fine_size > 1e5 ||
        (support != GroundSupport::Coarse && support != GroundSupport::Observed)) {
        throw std::invalid_argument("invalid Uni-Mapper dynamic detection parameters");
    }
}
struct Detector::Impl {
    explicit Impl(Config c) : config(c) { config.validate(); }
    Config config;
    std::deque<Measurement> history;
};
Detector::Detector(Config config) : impl_(std::make_unique<Impl>(config)) {}
Detector::~Detector() = default;
void Detector::reset() { impl_->history.clear(); }
std::size_t Detector::historySize() const { return impl_->history.size(); }

Result Detector::process(const Points& points) {
    const auto start = std::chrono::steady_clock::now();
    const Config& c = impl_->config;
    Result r;
    r.labels.assign(points.size(), Label::Invalid);
    r.probability.assign(points.size(), 0.5f);
    r.free_hits.assign(points.size(), 0);
    r.occupied_hits.assign(points.size(), 0);
    r.stats.input = points.size();
    r.stats.previous_keyframes = impl_->history.size();
    std::unordered_map<XYZ,Cell,HashXYZ> cells;
    std::unordered_map<XY,Int,HashXY> lowest;
    std::vector<XYZ> fine(points.size());
    Measurement measurement;
    measurement.occupied.reserve(points.size());
    // Eq. 1-2. Hash coarse voxels, Welford centered covariance, and fine hits.
    for (std::size_t i=0;i<points.size();++i) {
        if (!validPoint(points[i],c.fine_size)) continue;
        r.labels[i] = Label::Other; ++r.stats.valid;
        const XYZ v = indexOf(points[i],c.coarse_size);
        cells[v].add(i,points[i]);
        auto l=lowest.emplace(v.xy(),v.z);
        l.first->second=std::min(l.first->second,v.z);
        fine[i]=indexOf(points[i],c.fine_size);
        measurement.occupied.insert(fine[i]);
    }
    r.stats.coarse_voxels=cells.size(); r.stats.occupied_voxels=measurement.occupied.size();
    if (!r.stats.valid) return r; // no observation, do not consume a history slot
    // Eq. 3. Detect horizontally oriented planes, excluding observed points in
    // lower coarse voxels of the same XY column (roof/vegetation rejection).
    std::unordered_map<XYZ,Plane,HashXYZ> ground;
    const double cos_angle=std::cos(c.ground_angle_deg*3.14159265358979323846/180.0);
    for (const auto& [v,cell] : cells) {
        if (cell.indices.size()<static_cast<std::size_t>(c.min_plane_points) || v.z!=lowest.at(v.xy())) continue;
        const Eigen::Matrix3d cov=(cell.m2+cell.m2.transpose())*(0.5/static_cast<double>(cell.indices.size()));
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        if (eig.info()!=Eigen::Success || !eig.eigenvalues().allFinite() || eig.eigenvalues()[0]>c.planar_variance || eig.eigenvalues()[1]<=1e-6) continue;
        Eigen::Vector3d normal=eig.eigenvectors().col(0);
        if (normal.z()<0) normal=-normal;
        if (normal.z()>cos_angle) ground.emplace(v,Plane{normal,cell.mean});
    }
    r.stats.ground_voxels=ground.size();
    // Eq. 4. Ground-assisted candidate selection: G and the 26 neighboring
    // measured coarse voxels C. Infer a local ground plane from adjacent G.
    std::unordered_map<XY,ColumnPlane,HashXY> planes;
    for (const auto& [v,cell] : cells) {
        Plane plane;
        const auto own=ground.find(v);
        const bool observed=own!=ground.end();
        if (observed) plane=own->second;
        else {
            Eigen::Vector3d n=Eigen::Vector3d::Zero(), p=Eigen::Vector3d::Zero();
            int count=0;
            for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) for (int dz=-1;dz<=1;++dz) {
                const auto it=ground.find({v.x+dx,v.y+dy,v.z+dz});
                if (it==ground.end()) continue;
                n+=it->second.normal; p+=it->second.center; ++count;
            }
            if (!count || n.norm()<1e-9) continue;
            plane={n.normalized(),p/static_cast<double>(count)};
        }
        for (auto i : cell.indices) {
            if (plane.normal.dot(points[i]-plane.center)<c.ground_margin) { r.labels[i]=Label::Ground; ++r.stats.ground; }
            else { r.labels[i]=Label::Candidate; ++r.stats.candidates; }
        }
        const auto cur=planes.find(v.xy());
        if (cur==planes.end() || (observed && !cur->second.observed) || (observed==cur->second.observed && v.z<cur->second.z))
            planes.insert_or_assign(v.xy(),ColumnPlane{plane,observed,v.z});
    }
    // Eq. 5-6. Fine XY columns with ground support; non-ground returns set
    // the nearest upper bound, including non-candidates (occluders).
    std::unordered_map<XY,Int,HashXY> ground_max, non_ground_min;
    for (std::size_t i=0;i<points.size();++i) {
        if (r.labels[i]==Label::Invalid) continue;
        const XYZ v=fine[i];
        if (r.labels[i]==Label::Ground) {
            auto it=ground_max.emplace(v.xy(),v.z); it.first->second=std::max(it.first->second,v.z);
        } else {
            auto it=non_ground_min.emplace(v.xy(),v.z); it.first->second=std::min(it.first->second,v.z);
        }
    }
    const Int ratio=static_cast<Int>(std::llround(c.coarse_size/c.fine_size));
    const Int height=static_cast<Int>(std::ceil(c.max_free_height/c.fine_size))+1;
    for (const auto& [v,cp] : planes) {
        const Plane& p=cp.plane;
        for (Int x=v.x*ratio;x<(v.x+1)*ratio;++x) for (Int y=v.y*ratio;y<(v.y+1)*ratio;++y) {
            const XY xy{x,y};
            const auto floor_hit=ground_max.find(xy);
            if (c.support==GroundSupport::Observed && floor_hit==ground_max.end()) continue;
            const double wx=(x+0.5)*c.fine_size, wy=(y+0.5)*c.fine_size;
            const double z=p.center.z()-(p.normal.x()*(wx-p.center.x())+p.normal.y()*(wy-p.center.y()))/p.normal.z();
            Int lo=static_cast<Int>(std::floor(z/c.fine_size));
            if (floor_hit!=ground_max.end()) lo=std::max(lo,floor_hit->second);
            Int hi=lo+height;
            const auto hit=non_ground_min.find(xy);
            if (hit!=non_ground_min.end()) hi=std::min(hi,hit->second);
            if (hi>lo+1) measurement.free.emplace(xy,Interval{lo,hi});
        }
    }
    r.stats.free_columns=measurement.free.size();
    // Eq. 7-8, Algorithm 1. Query strictly PREVIOUS frames, not this frame.
    // Unknown contributes nothing. Cache evidence per candidate fine voxel.
    const double free_log=logit(c.p_free), occ_log=logit(c.p_occupied);
    std::unordered_map<XYZ,Evidence,HashXYZ> evidence;
    for (std::size_t i=0;i<points.size();++i) {
        if (r.labels[i]!=Label::Candidate) continue;
        auto it=evidence.try_emplace(fine[i]);
        Evidence& ev=it.first->second;
        if (it.second) {
            for (const auto& prior : impl_->history) {
                const int q=prior.query(fine[i]);
                if (q>0) ++ev.free; else if (q<0) ++ev.occupied;
            }
            const double log_odds=ev.free*free_log+ev.occupied*occ_log;
            ev.probability=1.0/(1.0+std::exp(-std::clamp(log_odds,-60.0,60.0)));
        }
        r.free_hits[i]=ev.free; r.occupied_hits[i]=ev.occupied; r.probability[i]=static_cast<float>(ev.probability);
        if (ev.probability>c.threshold+1e-12 && ev.free>=c.min_free_hits) { r.labels[i]=Label::Dynamic; ++r.stats.dynamic; }
    }
    impl_->history.push_back(std::move(measurement));
    if (impl_->history.size()>static_cast<std::size_t>(c.history_size)) impl_->history.pop_front();
    r.stats.processing_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    return r;
}
}  // namespace legkilo::dynamic_detection
