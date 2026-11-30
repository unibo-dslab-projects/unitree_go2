#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>

namespace calibration {
    // the plane normal * p + distance = 0, with a unit normal pointing from the plane towards the
    // origin (the lidar): for the floor, "up".
    struct Plane {
        Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
        double distance = 0.0;  // from the origin, metres
        std::size_t inliers = 0;
    };

    struct FloorSearch {
        double min_distance = 0.2;  // the Go2 lidar sits about 0.3 to 0.4 m above the floor
        double max_distance = 0.7;
        double tolerance = 0.03;  // metres from the plane that still count as on it
        int iterations = 600;
        double refit_band = 0.08;  // metres
        int refit_rounds = 10;
        std::size_t max_points = 40000;
        unsigned int seed = 1;  // fixed, so every run gives the same answer
    };

    // RANSAC: among the planes between min_distance and max_distance from the origin, the one with
    // the most points within tolerance. Then refit_rounds times: the least-squares plane through
    // the points within refit_band of the current plane, so the result does not depend on the seed.
    // In the raw cloud of a standing robot that is the floor; inliers counts the points of the last
    // refit. Empty if none is found.
    std::optional<Plane>
    find_floor(const std::vector<Eigen::Vector3d> &points, const FloorSearch &search = FloorSearch{});

    /// Angle between two directions, in degrees, 0 to 180. Vector lengths do not matter. Used for
    /// the tilt of a floor normal or of gravity against +z, and for the floor against gravity.
    /// Not angle_between_deg (fitting.hpp): that one compares two rotations, and an Eigen
    /// expression converts to both, so one name would make every call ambiguous.
    double angle_between_directions_deg(const Eigen::Vector3d &a, const Eigen::Vector3d &b);

    // A lidar whose every range reads `offset` metres too long bends a flat plane into a bowl: a
    // point whose ray meets the plane normal at angle a appears at distance + offset * cos(a) from
    // the lidar, deepest straight below. The Go2 L1 read about +0.12 m on 2026-10-13.
    struct RangeOffset {
        double offset = 0.0;    // metres; the correction shortens every ray by this much
        double distance = 0.0;  // the true distance from the lidar to the plane, metres
        double residual = 0.0;  // rms of what the fit leaves, metres
        std::size_t points = 0;
    };

    // least squares of distance_i = distance + offset * cos(a_i) over the points within `band`
    // metres of the plane (found with the offset still in it). Throws std::invalid_argument with
    // fewer than 3 such points or when they all see the plane at one angle.
    RangeOffset fit_range_offset(const std::vector<Eigen::Vector3d> &points, const Plane &plane, double band = 0.08);
}
