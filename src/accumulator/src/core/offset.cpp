#include "accumulator/core/offset.hpp"

#include <cmath>

namespace accumulator {
    Point apply_offset(Point center, Point point_scan)
    {
        const float ray_x = point_scan.x - center.x;
        const float ray_y = point_scan.y - center.y;
        const float ray_z = point_scan.z - center.z;
        // calculating euclidean distance
        const float distance = std::sqrt(ray_x * ray_x + ray_y * ray_y + ray_z * ray_z);
        const float offset_metres = range_offset_mm / 1000.0F;

        if (distance <= offset_metres) {
            return point_scan;
        }

        const float scale = (distance - offset_metres) / distance;
        return {center.x + ray_x * scale, center.y + ray_y * scale, center.z + ray_z * scale, point_scan.intensity};
    }

    Point lidar_center(const Pose &pose)
    {
        // v' = v + 2w (u x v) + 2 u x (u x v), with u = (qx, qy, qz): rotation by a unit quaternion
        const double vx = lidar_in_base_link.x;
        const double vy = lidar_in_base_link.y;
        const double vz = lidar_in_base_link.z;
        const double tx = 2.0 * (pose.qy * vz - pose.qz * vy);
        const double ty = 2.0 * (pose.qz * vx - pose.qx * vz);
        const double tz = 2.0 * (pose.qx * vy - pose.qy * vx);

        return {
            static_cast<float>(pose.x + vx + pose.qw * tx + (pose.qy * tz - pose.qz * ty)),
            static_cast<float>(pose.y + vy + pose.qw * ty + (pose.qz * tx - pose.qx * tz)),
            static_cast<float>(pose.z + vz + pose.qw * tz + (pose.qx * ty - pose.qy * tx)),
        };
    }
}
