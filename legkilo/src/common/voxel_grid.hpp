// SPDX-License-Identifier: MIT
// @file voxel_grid.hpp
// @brief Parallel voxel grid downsampling utilities.
// @author Ou Guangjun
// @created 2025-01-18
// @maintainer ouguangjun98@gmail.com
//
// Downsampling strategies (brief):
// - MedianRepresentative: encode + sort by voxel key, then pick the input point closest to the voxel center.
// - RandomPerVoxelQuota: encode + sort; per voxel take up to K evenly-strided indices, then apply a global random
//   prune with std::sample to meet the overall target.
#ifndef LEG_KILO_VOXEL_GRID_H
#define LEG_KILO_VOXEL_GRID_H

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>

#include "common/math_utils.hpp"
#include "common/pcl_types.h"

namespace legkilo {

enum class SamplingMode { MedianRepresentative, RandomPerVoxelQuota };

class VoxelGrid {
   public:
    using KeyType = int64_t;

    VoxelGrid(float resolution, SamplingMode mode, size_t target_num = 2000, float overshoot = 1.5f, size_t seed = 42)
        : sampling_mode_(mode), target_num_(target_num), overshoot_(overshoot), seed_(seed) {
        setResolution(resolution);
    }

    void setResolution(float resolution) {
        if (resolution < 0.001f) {
            resolution = 0.001f;
            std::cerr << "[VoxelGrid] Warning: resolution too small, set to minimum 0.001 m." << std::endl;
        }
        resolution_ = resolution;
        resolution_inv_ = 1.0f / resolution_;
    }

    void filter(const CloudPtr& cloud_in, CloudPtr& cloud_out) const {
        cloud_out->clear();
        if (!cloud_in || cloud_in->points.empty()) return;

        switch (sampling_mode_) {
            case SamplingMode::MedianRepresentative: filterMedian(cloud_in, cloud_out); break;
            case SamplingMode::RandomPerVoxelQuota: filterRandomPerVoxel(cloud_in, cloud_out); break;
        }

        // Both filtering implementations append directly to points for speed.
        // Keep the PCL organization metadata in sync: transformPointCloud()
        // passes width to PointCloud::assign(), where a zero width causes SIGFPE.
        pcl_utils::setUnorganizedCloudMetadata(cloud_out, cloud_in->is_dense);//设置cloud_out点云的宽和高，设置是否稠密
    }

   private:
    void buildEntries(const CloudPtr& cloud_in, std::vector<std::pair<KeyType, size_t>>& entries) const {
        const size_t N = cloud_in->points.size();
        entries.resize(N);//为每个点创建一个存储体素键和点索引的pair

        const double inv_res = static_cast<double>(resolution_inv_);
        //将所有的数据拆分成多个块，每个块最多1024个点，使用tbb::parallel_for并行处理每个块 每个块是r
        tbb::parallel_for(tbb::blocked_range<size_t>(0, N, 1024), [&](const tbb::blocked_range<size_t>& r) {
            for (size_t i = r.begin(); i < r.end(); ++i) {
                const auto& pt = cloud_in->points[i];
                Eigen::Vector3d p(static_cast<double>(pt.x), static_cast<double>(pt.y), static_cast<double>(pt.z));
                const Eigen::Vector3i key_i = voxelKeyFastFloor(p, inv_res);//计算点的体素键
                const KeyType code = encodeKey(key_i);//三维整数坐标 key = (x, y, z)，打包成一个 64 位整数，方便用作体素（voxel）的唯一编号或哈希表的键。
                entries[i].first = code;
                entries[i].second = i;//原始点云的索引
            }
        });

        tbb::parallel_sort(entries.begin(), entries.end(),
                           [](const auto& a, const auto& b) { return a.first < b.first; });
    }

    // --- 计算分组边界 ---
    // 这个函数的作用是：将 entries 中连续具有相同栅格键的元素划为一组，并把每组的起始位置和元素数量保存到 groups。
    void computeGroups(const std::vector<std::pair<KeyType, size_t>>& entries,
                       std::vector<std::pair<size_t, size_t>>& groups) const {
        groups.clear();
        const size_t N = entries.size();//{entries存储了点所属栅格的 key, 点在原始点云中的索引}
        if (N == 0) return;
        size_t start = 0;
        // entries[i].first	栅格标识，用来判断两个点是否属于同一个栅格
        // entries[i].second	原始点云中的点索引，用来找到对应的点
        while (start < N) {
            size_t begin = start;
            size_t end = start + 1;
            // 只要后面的元素与当前组的 key 相同，就继续向后移动。循环结束后，end 指向第一个不同 key 的元素，或者等于 N
            while (end < N && entries[end].first == entries[begin].first) { ++end; }
            groups.emplace_back(begin, end - begin);//左开右闭，一起放进去同一个组
            start = end;//继续下一组
        }
    }
    //每个体素内保留一个点，具体保留的点的选择方式由采样模式决定 buildEntries()
    void filterMedian(const CloudPtr& cloud_in, CloudPtr& cloud_out) const {
        cloud_out.reset(new PointCloudType());
        if (!cloud_in || cloud_in->empty()) return;
        // 构建并排列 (体素键（点属于体素的编号）, 原始点在点云队列的索引)，使同一体素的点连续存放。
        std::vector<std::pair<KeyType, size_t>> entries;
        buildEntries(cloud_in, entries);//为每一个点计算体素键，并将体素键和点的索引存储在entries中，然后对entries按体素键进行排序，使得同一体素的点连续存放。
        // groups存储相同栅格的点
        // groups[i].first   // 这一组在 entries 中的起始下标
        // groups[i].second  // 这一组包含多少个元素
        std::vector<std::pair<size_t, size_t>> groups;
        computeGroups(entries, groups);//将相同栅格的点放到同一组

        cloud_out->points.reserve(groups.size());//为输出点云预留内存容量，预计每个栅格输出一个点。
        for (const auto& g : groups) {//遍历每一个栅格分组
            const size_t begin = g.first;
            const size_t len = g.second;
            if (len == 0) continue;//取得当前分组在 entries 中的起始下标和点数，空组直接跳过。   取出来一个栅格内的点云
            const size_t mid_off = len / 2;
            const size_t idx = entries[begin + mid_off].second;//先定位当前组的中间元素，再通过 .second 取得它在原始点云中的索引。
            cloud_out->points.push_back(cloud_in->points[idx]);//为输出点云预留内存容量，预计每个栅格输出一个点。
        }
        cloud_out->points.shrink_to_fit();//请求释放多余的预留容量，不改变点的数量和内容；是否实际缩减容量由实现决定。
    }

    void filterRandomPerVoxel(const CloudPtr& cloud_in, CloudPtr& cloud_out) const {
        cloud_out.reset(new PointCloudType());
        if (!cloud_in) return;
        const size_t N = cloud_in->points.size();
        if (target_num_ >= N || N == 0) {
            *cloud_out = *cloud_in;
            return;
        }

        std::vector<std::pair<KeyType, size_t>> entries;
        buildEntries(cloud_in, entries);
        std::vector<std::pair<size_t, size_t>> groups;
        computeGroups(entries, groups);

        const size_t num_voxels = groups.size();
        if (num_voxels == 0) return;

        size_t points_per_voxel = static_cast<size_t>(target_num_ * overshoot_ / num_voxels);
        if (points_per_voxel == 0) points_per_voxel = 1;

        const size_t max_total = static_cast<size_t>(std::ceil(overshoot_ * target_num_));

        tbb::enumerable_thread_specific<std::vector<size_t>> tls_indices;

        tbb::parallel_for(tbb::blocked_range<size_t>(0, groups.size(), 64), [&](const tbb::blocked_range<size_t>& r) {
            auto& local = tls_indices.local();

            for (size_t gi = r.begin(); gi < r.end(); ++gi) {
                const size_t begin = groups[gi].first;
                const size_t m = groups[gi].second;
                if (m == 0) continue;
                if (m <= points_per_voxel) {
                    for (size_t off = 0; off < m; ++off) local.push_back(entries[begin + off].second);
                } else {
                    if (points_per_voxel == 1) {
                        local.push_back(entries[begin + m / 2].second);
                    } else {
                        const size_t sample_last = points_per_voxel - 1;
                        const size_t group_last = m - 1;
                        for (size_t off = 0; off < points_per_voxel; ++off) {
                            const size_t sample_off = (off * group_last + sample_last / 2) / sample_last;
                            local.push_back(entries[begin + sample_off].second);
                        }
                    }
                }
            }
        });

        std::vector<size_t> selected;
        {
            size_t total = 0;
            tls_indices.combine_each([&](const std::vector<size_t>& v) { total += v.size(); });
            selected.reserve(total);
            tls_indices.combine_each([&](std::vector<size_t>& v) {
                selected.insert(selected.end(), v.begin(), v.end());
                v.clear();
                v.shrink_to_fit();
            });
        }

        if (selected.size() > max_total) {
            std::vector<size_t> shrunk;
            shrunk.reserve(max_total);
            std::mt19937 cut_rng = std::mt19937(seed_);
            std::sample(selected.begin(), selected.end(), std::back_inserter(shrunk), max_total, cut_rng);
            selected.swap(shrunk);
        }

        cloud_out->points.reserve(selected.size());
        for (size_t i : selected) cloud_out->points.push_back(cloud_in->points[i]);
    }

   private:
    VoxelGrid() = delete;
    float resolution_ = 0.5f;
    float resolution_inv_ = 2.0f;
    SamplingMode sampling_mode_ = SamplingMode::RandomPerVoxelQuota;
    size_t target_num_ = 2000;
    float overshoot_ = 1.5f;
    size_t seed_ = 42;
};
}  // namespace legkilo
#endif  // LEG_KILO_VOXEL_GRID_H
