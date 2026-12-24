// The fit of one piece of a cloud onto another (cloud_registration.h) against a known move.

#include <doctest/doctest.h>

#include "cloud_registration.h"
#include "transformations.h"

#include <cmath>
#include <random>
#include <vector>

using namespace cloud_registration;

namespace
{
    constexpr double DEG = M_PI / 180.0;

    // a room of 12 x 8 x 3 m with a pillar, its middle at `centre`: points every 6 cm or so on its surfaces, 1 cm noise
    std::vector<Eigen::Vector3d> room(const Eigen::Vector3d &centre, unsigned seed)
    {
        std::mt19937 random(seed);
        const auto uniform = [&](double from, double to) { return from + (to - from) * (random() / 4294967296.0); };
        const auto noise = [&] { return 0.01 * (uniform(-1, 1) + uniform(-1, 1) + uniform(-1, 1)); }; // sigma 1 cm
        std::vector<Eigen::Vector3d> out;
        const auto add = [&](double x, double y, double z) { out.push_back(centre + Eigen::Vector3d(x, y, z)); };
        for (int k = 0; k < 24000; k++)
            add(uniform(-6, 6), uniform(-4, 4), -1.5 + noise());
        for (int k = 0; k < 9000; k++)
        {
            add(uniform(-6, 6), (k % 2 ? 4.0 : -4.0) + noise(), uniform(-1.5, 1.5));
            add((k % 2 ? 6.0 : -6.0) + noise(), uniform(-4, 4), uniform(-1.5, 1.5));
        }
        for (int k = 0; k < 2000; k++)
        {
            const double a = uniform(0, 2 * M_PI), r = 0.4 + noise();
            add(2.0 + r * std::cos(a), 1.0 + r * std::sin(a), uniform(-1.5, 1.5));
        }
        return out;
    }

    // a turn about the vertical through c, then a shift
    Eigen::Affine3d move_about(const Eigen::Vector3d &c, double yaw, const Eigen::Vector3d &shift)
    {
        Eigen::Affine3d T = Eigen::Affine3d::Identity();
        T.translate(c + shift);
        T.rotate(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
        T.translate(-c);
        return T;
    }

    struct Fit
    {
        double turn_deg = 0.0, shift_m = 0.0; // what is left of the error, the shift at the room's centre
        Eigen::Affine3d T;
        Eigen::Matrix<double, 6, 6> information;
    };

    // the room seen twice, the second time off by 0.4 deg and 6, 5, 5 cm, fitted back
    Fit fit_room_at(const Eigen::Vector3d &centre)
    {
        const std::vector<Eigen::Vector3d> target = room(centre, 1);
        const Eigen::Affine3d back = move_about(centre, 0.4 * DEG, Eigen::Vector3d(0.06, -0.05, 0.05)); // the right answer
        std::vector<Eigen::Vector3d> source = room(centre, 2);
        const Eigen::Affine3d off = back.inverse();
        for (Eigen::Vector3d &p : source)
            p = off * p;
        Fit fit;
        fit.T = ndt_refine(source, target, Eigen::Affine3d::Identity(), true, &fit.information);
        const Eigen::Affine3d left = fit.T * off;
        fit.turn_deg = Eigen::AngleAxisd(left.linear()).angle() / DEG;
        fit.shift_m = (left * centre - centre).norm();
        return fit;
    }
}

TEST_CASE("cloud registration: the fit does not depend on how far the place is from the origin")
{
    for (const double distance : {0.0, 10.0, 30.0, 100.0, 300.0})
    {
        CAPTURE(distance);
        const Fit fit = fit_room_at(Eigen::Vector3d(0.8 * distance, -0.6 * distance, 2.0));
        MESSAGE("at " << distance << " m: " << fit.turn_deg << " deg and " << 1000.0 * fit.shift_m << " mm left of 0.4 deg and 93 mm");
        CHECK(fit.turn_deg < 0.03);
        CHECK(fit.shift_m < 0.005);
    }
}
