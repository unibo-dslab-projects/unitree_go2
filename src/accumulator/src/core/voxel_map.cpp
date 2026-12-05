#include "accumulator/core/voxel_map.hpp"

#include <cmath>
#include <stdexcept>

namespace accumulator {
    namespace {
        // large primes from Teschner et al. 2003, "Optimized Spatial Hashing for
        // Collision Detection of Deformable Objects"
        constexpr std::size_t kPrimeX = 73856093;
        constexpr std::size_t kPrimeY = 19349663;
        constexpr std::size_t kPrimeZ = 83492791;

        Voxel voxel_of(const VoxelStatistics &statistics)
        {
            const double point_count = statistics.point_count;
            // safe only while Point is float: the mean of floats in one cube rounds back into it
            const Point mean{
                static_cast<float>(statistics.sum_x / point_count),
                static_cast<float>(statistics.sum_y / point_count),
                static_cast<float>(statistics.sum_z / point_count),
                static_cast<float>(statistics.sum_intensity / point_count),
            };
            return Voxel{mean, statistics.num_scan_seen};
        }
    }  // namespace

    bool VoxelKey::operator==(const VoxelKey &other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }

    std::size_t VoxelKeyHash::operator()(const VoxelKey &key) const
    {
        // cast necessary because multiplying signed numbers can overflow
        // also called 'spatial hashing'
        return (static_cast<std::size_t>(key.x) * kPrimeX) ^ static_cast<std::size_t>(key.y) * kPrimeY ^
               static_cast<std::size_t>(key.z) * kPrimeZ;
    }

    VoxelMap::VoxelMap(double voxel_size) : voxel_size_(voxel_size)
    {
        if (!(voxel_size > 0.0)) {
            throw std::invalid_argument("voxel_size must be positive");
        }
    }

    std::size_t VoxelMap::add_scan(const std::vector<Point> &points)
    {
        ++scans_added_;
        std::size_t new_voxel_count = 0;
        for (const auto &point : points) {
            const VoxelKey key = key_of(point);
            const auto [entry, is_new] = voxels_.try_emplace(key);
            VoxelStatistics &statistics = entry->second;

            statistics.sum_x += point.x;
            statistics.sum_y += point.y;
            statistics.sum_z += point.z;
            statistics.sum_intensity += point.intensity;
            ++statistics.point_count;
            // every point moves the mean, so the cube goes out with the next delta
            mark_pending(key, statistics);

            // scans are numbered from 1, so a new cube (0) always counts this one
            if (statistics.last_scan_number != scans_added_) {
                statistics.last_scan_number = scans_added_;
                ++statistics.num_scan_seen;
            }
            if (is_new) {
                ++new_voxel_count;
            }
        }
        return new_voxel_count;
    }

    std::vector<Voxel> VoxelMap::take_changed_voxels()
    {
        std::vector<Voxel> changed;
        changed.reserve(pending_.size());
        for (const VoxelKey &key : pending_) {
            VoxelStatistics &statistics = voxels_.at(key);
            statistics.is_pending = false;
            changed.push_back(voxel_of(statistics));
        }
        pending_.clear();
        return changed;
    }

    std::vector<Voxel> VoxelMap::all() const
    {
        std::vector<Voxel> all_voxels;
        all_voxels.reserve(voxels_.size());
        for (const auto &entry : voxels_) {
            all_voxels.push_back(voxel_of(entry.second));
        }
        return all_voxels;
    }

    std::size_t VoxelMap::size() const
    {
        return voxels_.size();
    }

    double VoxelMap::voxel_size() const
    {
        return voxel_size_;
    }

    VoxelKey VoxelMap::key_of(const Point &point) const
    {
        // floor because a cast rounds toward 0, so -0.03 and +0.03 both map to 0
        // floor puts -0.03 to -1
        return VoxelKey{
            static_cast<std::int32_t>(std::floor(point.x / voxel_size_)),
            static_cast<std::int32_t>(std::floor(point.y / voxel_size_)),
            static_cast<std::int32_t>(std::floor(point.z / voxel_size_)),
        };
    }

    void VoxelMap::mark_pending(const VoxelKey &key, VoxelStatistics &statistics)
    {
        // a cube hit by many points inside one delta period is sent once
        if (!statistics.is_pending) {
            statistics.is_pending = true;
            pending_.push_back(key);
        }
    }

}  // namespace accumulator
