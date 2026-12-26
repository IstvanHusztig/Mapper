#include "startup_gyro_bias.h"

#include "angle_units.h"

#include <algorithm>
#include <array>
#include <vector>

namespace
{
    using GyroAxes = std::array<std::vector<double>, 3>; // per axis [deg/s]

    GyroAxes gyro_of(const Imu &imu, std::size_t begin, std::size_t n)
    {
        GyroAxes axes;
        for (int axis = 0; axis < 3; axis++)
        {
            axes[axis].reserve(n);
            for (std::size_t i = begin; i < begin + n; i++)
                axes[axis].push_back(imu[i].gyro[axis] * RAD_TO_DEG);
        }
        return axes;
    }

    double sum_of_squares_about_mean(const std::vector<double> &values)
    {
        double mean = 0.0;
        for (const double v : values)
            mean += v;
        mean /= static_cast<double>(values.size());

        double sum = 0.0;
        for (const double v : values)
            sum += (v - mean) * (v - mean);
        return sum;
    }

    double summed_variance(const GyroAxes &axes)
    {
        return (sum_of_squares_about_mean(axes[0]) + sum_of_squares_about_mean(axes[1]) + sum_of_squares_about_mean(axes[2])) /
               static_cast<double>(axes[0].size());
    }

    double median(std::vector<double> &values)
    {
        const auto middle = values.begin() + values.size() / 2;
        std::nth_element(values.begin(), middle, values.end());
        return *middle;
    }
}

StartupGyroBias find_startup_gyro_bias(const Imu &imu, std::size_t nr_samples, double max_variance)
{
    StartupGyroBias result;
    if (nr_samples == 0)
        return result;

    for (std::size_t begin = 0; begin + nr_samples < imu.size(); begin += nr_samples)
    {
        const double end_s = imu[begin + nr_samples - 1].timestamps.first - imu.front().timestamps.first;
        if (begin > 0 && end_s > startup_gyro_bias_search_s)
            break;

        GyroAxes axes = gyro_of(imu, begin, nr_samples);
        const double variance = summed_variance(axes);
        const Eigen::Vector3d middle(median(axes[0]), median(axes[1]), median(axes[2]));
        const double turn_deg_s = middle.cwiseAbs().maxCoeff();
        if (begin == 0)
        {
            result.start_variance = variance;
            result.start_turn_deg_s = turn_deg_s;
        }
        if (variance > max_variance || turn_deg_s > startup_gyro_bias_max_deg_s)
            continue;

        result.deg_s = middle;
        result.first_sample = begin;
        result.variance = variance;
        break;
    }
    return result;
}
