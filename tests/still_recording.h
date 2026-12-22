#pragma once

// A recording short enough for the tests that need a real run.

#include "laz_export.h"

#include <Eigen/Core>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

// Four seconds of a sensor at rest in front of two walls and above a floor, as lidar0000.laz and imu0000.csv (200
// samples and 20,000 points per second). time_shift_s: the points' times against the IMU's.
inline bool write_still_recording(const std::filesystem::path &folder, double time_shift_s = 0.0)
{
    std::ofstream imu(folder / "imu0000.csv", std::ios::binary);
    imu << "timestamp gyroX gyroY gyroZ accX accY accZ imuId timestampUnix\n";
    std::vector<Eigen::Vector3d> points;
    std::vector<unsigned short> intensity;
    std::vector<double> times;
    for (long long i = 0; i < 800; i++)
        imu << 1000000000000ll + i * 5000000ll << " 0 0 0 0 0 1 0 " << 1000000000000ll + i * 5000000ll << "\n";
    for (int i = 0; i < 80000; i++)
    {
        const double a = std::fmod(i * 0.754877, 1.0), b = std::fmod(i * 0.569840, 1.0);
        const double u = 8.0 * a - 4.0, v = 3.0 * b - 1.0;
        points.push_back(i % 3 == 0 ? Eigen::Vector3d(4.0, u, v) : i % 3 == 1 ? Eigen::Vector3d(u, 4.0, v) : Eigen::Vector3d(u, 8.0 * b - 4.0, -1.0));
        intensity.push_back(100);
        times.push_back((1000.0 + i * 4.0 / 80000) * 1e-9 + time_shift_s * 1e-9); // exportLaz writes 1e9 times this
    }
    return imu.good() && exportLaz((folder / "lidar0000.laz").string(), points, intensity, times);
}
