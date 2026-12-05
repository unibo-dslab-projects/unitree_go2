// Unit tests for VoxelMap: which cube a point falls in, the mean, the scan count, the changed cubes.
#include "accumulator/core/voxel_map.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace accumulator {
    namespace {

        constexpr double kVoxelSize = 0.05;

        Point point_at(float x)
        {
            return Point{x, 0.0F, 0.0F, 0.0F};
        }

        // a plain cast rounds toward 0 and would put both points in cube 0
        TEST(VoxelMap, PointsEitherSideOfZeroFallInDifferentCubes)
        {
            VoxelMap map(kVoxelSize);

            EXPECT_EQ(map.add_scan({point_at(-0.03F), point_at(0.03F)}), 2U);
        }

        // receivers find the cube again with floor(x / voxel_size): the mean must give back cube 0.
        // 0.049999997 is the largest float in cube 0.
        TEST(VoxelMap, MeanOfPointsOnTheEdgeStaysInTheirCube)
        {
            VoxelMap map(kVoxelSize);
            map.add_scan(std::vector<Point>(1000, point_at(0.049999997F)));

            const std::vector<Voxel> voxels = map.all();

            ASSERT_EQ(voxels.size(), 1U);
            EXPECT_EQ(std::floor(voxels[0].mean.x / kVoxelSize), 0.0);
        }

        TEST(VoxelMap, CountsScansNotPoints)
        {
            VoxelMap map(kVoxelSize);
            map.add_scan(std::vector<Point>(5, point_at(0.01F)));
            EXPECT_EQ(map.all()[0].num_scan_seen, 1U);

            map.add_scan({point_at(0.02F)});
            EXPECT_EQ(map.all()[0].num_scan_seen, 2U);
        }

        TEST(VoxelMap, ChangedCubesComeBackOnceWithTheirCurrentMean)
        {
            VoxelMap map(kVoxelSize);
            map.add_scan({point_at(0.01F), point_at(0.03F)});
            map.add_scan({point_at(0.02F)});

            const std::vector<Voxel> changed = map.take_changed_voxels();

            ASSERT_EQ(changed.size(), 1U);
            EXPECT_FLOAT_EQ(changed[0].mean.x, 0.02F);
            EXPECT_TRUE(map.take_changed_voxels().empty());
        }

        TEST(VoxelMap, VoxelSizeNotPositiveIsRefused)
        {
            EXPECT_THROW(VoxelMap(0.0), std::invalid_argument);
            EXPECT_THROW(VoxelMap(-kVoxelSize), std::invalid_argument);
        }

        // a different value on every axis, so a sum copied into the wrong field shows
        TEST(VoxelMap, MeanCoversEveryField)
        {
            VoxelMap map(kVoxelSize);
            map.add_scan({Point{0.01F, 0.02F, 0.03F, 10.0F}, Point{0.03F, 0.04F, 0.01F, 20.0F}});

            const Point mean = map.all()[0].mean;

            EXPECT_FLOAT_EQ(mean.x, 0.02F);
            EXPECT_FLOAT_EQ(mean.y, 0.03F);
            EXPECT_FLOAT_EQ(mean.z, 0.02F);
            EXPECT_FLOAT_EQ(mean.intensity, 15.0F);
        }

        TEST(VoxelMap, SameCloudTwiceAddsNoCube)
        {
            const std::vector<Point> cloud{point_at(0.01F), point_at(0.07F), point_at(-0.2F)};
            VoxelMap map(kVoxelSize);

            EXPECT_EQ(map.add_scan(cloud), 3U);
            EXPECT_EQ(map.add_scan(cloud), 0U);
        }

    }  // namespace
}  // namespace accumulator
