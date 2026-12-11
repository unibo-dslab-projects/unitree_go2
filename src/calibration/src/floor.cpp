#include "calibration/floor.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <random>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>  // cross()

namespace calibration {
    namespace {
        constexpr double kMinCrossNorm = 1e-9;  // three points on (almost) one line give no plane

        // least squares through the points within band of plane: the direction in which they spread
        // least is the normal, kept on the side of the old one (towards the origin).
        Plane refit_plane(const std::vector<Eigen::Vector3d> &points, const Plane &plane, double band)
        {
            Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
            std::vector<Eigen::Vector3d> near_plane;
            for (const Eigen::Vector3d &point : points) {
                if (std::abs(plane.normal.dot(point) + plane.distance) < band) {
                    near_plane.push_back(point);
                    centroid += point;
                }
            }
            centroid /= static_cast<double>(near_plane.size());
            Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();
            for (const Eigen::Vector3d &point : near_plane) {
                spread += (point - centroid) * (point - centroid).transpose();
            }
            Eigen::Vector3d normal = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(spread).eigenvectors().col(0);
            if (normal.dot(plane.normal) < 0.0) {
                normal = -normal;
            }
            return Plane{normal, -normal.dot(centroid), near_plane.size()};
        }
    }  // namespace

    std::optional<Plane> find_floor(const std::vector<Eigen::Vector3d> &points, const FloorSearch &search)
    {
        if (points.size() < 3) {
            return std::nullopt;
        }

        std::mt19937 random(search.seed);
        std::vector<Eigen::Vector3d> sample;
        if (points.size() > search.max_points) {
            sample.reserve(search.max_points);
            std::sample(points.begin(), points.end(), std::back_inserter(sample), search.max_points, random);
        } else {
            sample = points;
        }

        std::uniform_int_distribution<std::size_t> pick(0, sample.size() - 1);
        std::optional<Plane> best;
        for (int i = 0; i < search.iterations; ++i) {
            const Eigen::Vector3d &a = sample[pick(random)];
            const Eigen::Vector3d &b = sample[pick(random)];
            const Eigen::Vector3d &c = sample[pick(random)];

            Eigen::Vector3d normal = (b - a).cross(c - a);
            if (normal.norm() < kMinCrossNorm) {
                continue;
            }
            normal.normalize();
            double distance = -normal.dot(a);
            if (distance < 0.0) {  // turn the normal towards the origin
                normal = -normal;
                distance = -distance;
            }
            if (distance < search.min_distance || distance > search.max_distance) {
                continue;
            }

            const auto inliers =
                static_cast<std::size_t>(std::count_if(sample.begin(), sample.end(), [&](const Eigen::Vector3d &point) {
                    return std::abs(normal.dot(point) + distance) < search.tolerance;
                }));
            if (!best || inliers > best->inliers) {
                best = Plane{normal, distance, inliers};
            }
        }
        if (!best) {
            return best;
        }

        // three random points give a rough normal; refits on all the floor points give the precise one
        for (int round = 0; round < search.refit_rounds; ++round) {
            best = refit_plane(sample, *best, search.refit_band);
        }
        return best;
    }

    double angle_between_directions_deg(const Eigen::Vector3d &a, const Eigen::Vector3d &b)
    {
        // rounding can push the cosine just past 1, where acos gives nan
        const double cosine = std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0);
        return std::acos(cosine) * 180.0 / EIGEN_PI;
    }
}
