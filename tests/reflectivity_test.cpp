// The normalized reflectivity (src/domain/reflectivity.h, change reflectivity-normalization, task 3.2): the same made-up
// known answers as tests/test_reflectivity.py (the Python reference), the LAZ writer's extra fields and the [output]
// settings.
#include <doctest/doctest.h>

#include "laz_export.h"
#include "odometry_config.h"
#include "reflectivity.h"
#include "toml_config_repository.h"

#include <laszip/laszip_api.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <random>
#include <vector>

namespace
{
constexpr double PI = 3.14159265358979323846;
const Eigen::Vector3d LEVER(0.04412, -0.011, -0.02329);
constexpr double T0_S = 1.0;     // first node [s]
constexpr double PASS2_S = 40.0; // first node of the second pass [s]
constexpr double NODE_DT = 0.1;
constexpr double SAT = 2000.0; // the tests' saturation value (raw values here run up to 1000)

Eigen::Matrix3d yaw(double a) { return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }

double median_of(std::vector<double> v)
{
    std::sort(v.begin(), v.end());
    const std::size_t n = v.size();
    return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

// as Scene in tests/test_reflectivity.py: the plane z = 0 on a 1 cm grid, x and y in [-1.5, 1.5); each point seen from
// one of 12 sensor origins 1.5 m above it, half of them in a second pass 39 s later; the node poses carry yaws, so the
// lever arm matters. Raw value = round(albedo * cos(incidence)), the albedo 1000 (or 500 for x >= 0 with two materials).
// Two extra cases: one point seen at 80 deg from an extra node (grazing), one with the raw value SAT (saturated).
// The node of each point is drawn from a fixed generator (the reference draws its own; the answers don't depend on it).
struct Scene
{
    std::vector<Eigen::Vector3d> xyz;
    std::vector<double> t, range, cos;
    std::vector<unsigned short> raw;
    std::vector<double> albedo;
    std::vector<double> node_t;
    std::vector<Eigen::Affine3d> node_pose;
    std::size_t grazing = 0, saturated = 0;

    explicit Scene(bool two_materials, unsigned seed)
    {
        const int g = 300;
        auto at = [](int i) { return -1.5 + 0.01 * i; };
        for (int iy = 0; iy < g; iy++)
            for (int ix = 0; ix < g; ix++)
                xyz.emplace_back(at(ix), at(iy), 0.0);
        std::vector<Eigen::Vector3d> origins;
        for (double x : {-1.2, 0.0, 1.2})
            for (double y : {-1.0, 1.0})
                origins.emplace_back(x, y, 1.5);
        const std::size_t k = origins.size();
        for (std::size_t j = 0; j < k; j++)
            origins.push_back(origins[j] + Eigen::Vector3d(0.3, -0.2, 0.2));
        const std::size_t nk = origins.size(); // 12
        for (std::size_t j = 0; j < nk / 2; j++)
            node_t.push_back(T0_S + NODE_DT * j);
        for (std::size_t j = 0; j < nk - nk / 2; j++)
            node_t.push_back(PASS2_S + NODE_DT * j);
        std::vector<Eigen::Matrix3d> R;
        for (std::size_t j = 0; j < nk; j++)
            R.push_back(yaw(0.7 * j + 0.3));
        grazing = std::size_t(200 * g + 200); // (0.5, 0.5)
        origins.push_back(xyz[grazing] + Eigen::Vector3d(-1.5 * std::tan(80.0 * PI / 180.0), 0.0, 1.5));
        node_t.push_back(PASS2_S + 10.0);
        R.push_back(yaw(-1.1));
        for (std::size_t j = 0; j < origins.size(); j++)
        {
            Eigen::Affine3d pose = Eigen::Affine3d::Identity();
            pose.linear() = R[j];
            pose.translation() = origins[j] - R[j] * LEVER;
            node_pose.push_back(pose);
        }
        std::mt19937 gen(seed);
        saturated = std::size_t(150 * g + 100); // (-0.5, 0)
        for (std::size_t i = 0; i < xyz.size(); i++)
        {
            const std::size_t node = i == grazing ? nk : std::size_t(gen() % nk);
            t.push_back(node_t[node] + 0.05);
            const Eigen::Vector3d beam = xyz[i] - origins[node];
            range.push_back(beam.norm());
            cos.push_back(std::abs(beam.z()) / beam.norm());
            albedo.push_back(two_materials && xyz[i].x() >= 0 ? 500.0 : 1000.0);
            raw.push_back(i == saturated ? (unsigned short)SAT : (unsigned short)std::nearbyint(albedo.back() * cos.back()));
        }
    }
};

struct Result
{
    std::vector<unsigned short> normalized;
    ReflectivityFields fields;
    double factor = 0.0;
};

ReflectivityParameters test_parameters()
{
    ReflectivityParameters p;
    p.saturation_value = SAT;
    return p;
}

// the three passes of save_result, with the cloud given in `parts` chunks
Result process(const Scene &s, int parts = 1)
{
    ReflectivityNormalizer n(test_parameters(), SensorTrack(s.node_t, s.node_pose, LEVER));
    std::vector<std::vector<Eigen::Vector3d>> xyz(parts);
    std::vector<std::vector<unsigned short>> raw(parts);
    std::vector<std::vector<double>> t(parts);
    for (std::size_t i = 0; i < s.xyz.size(); i++)
    {
        const std::size_t c = i * parts / s.xyz.size();
        xyz[c].push_back(s.xyz[i]);
        raw[c].push_back(s.raw[i]);
        t[c].push_back(s.t[i]);
    }
    for (int c = 0; c < parts; c++)
        n.add_to_grid(xyz[c]);
    n.finish_grid();
    for (int c = 0; c < parts; c++)
        n.add_to_scale(xyz[c], raw[c], t[c]);
    n.finish_scale();
    Result r;
    r.factor = n.factor();
    for (int c = 0; c < parts; c++)
    {
        ReflectivityFields f;
        n.apply(xyz[c], raw[c], t[c], f);
        r.normalized.insert(r.normalized.end(), raw[c].begin(), raw[c].end());
        r.fields.raw_intensity.insert(r.fields.raw_intensity.end(), f.raw_intensity.begin(), f.raw_intensity.end());
        r.fields.range_m.insert(r.fields.range_m.end(), f.range_m.begin(), f.range_m.end());
        r.fields.incidence_deg.insert(r.fields.incidence_deg.end(), f.incidence_deg.begin(), f.incidence_deg.end());
        r.fields.mark.insert(r.fields.mark.end(), f.mark.begin(), f.mark.end());
    }
    long long total = 0;
    for (long long m : n.marks())
        total += m;
    CHECK(total == (long long)s.xyz.size());
    CHECK(n.summary().find("marks: 0 reliable") != std::string::npos);
    return r;
}
} // namespace

TEST_CASE("reflectivity: one Lambertian plane seen from several positions, normalized values equal within 1 %")
{
    const Scene s(false, 1);
    const Result r = process(s);
    std::vector<double> raw, norm;
    double max_inc_err = 0.0, max_range_err = 0.0;
    for (std::size_t i = 0; i < s.xyz.size(); i++)
        if (r.fields.mark[i] == 0)
        {
            raw.push_back(r.fields.raw_intensity[i]);
            norm.push_back(r.normalized[i]);
            max_inc_err = std::max(max_inc_err, std::abs(r.fields.incidence_deg[i] - std::acos(s.cos[i]) * 180.0 / PI));
            max_range_err = std::max(max_range_err, std::abs(r.fields.range_m[i] - s.range[i]));
        }
    CHECK(double(raw.size()) > 0.99 * double(s.xyz.size()));
    CHECK(*std::max_element(raw.begin(), raw.end()) / *std::min_element(raw.begin(), raw.end()) > 2.0); // the raw values differ by the cosines
    const double med = median_of(norm);
    double worst = 0.0;
    for (double v : norm)
        worst = std::max(worst, std::abs(v / med - 1.0));
    CHECK(worst < 0.01);
    // the incidence found is the true one (lever arm and node lookup right)
    CHECK(max_inc_err < 0.05);
    CHECK(max_range_err < 1e-3);
}

TEST_CASE("reflectivity: two materials at a factor of 2 stay 2 within 2 %")
{
    const Scene s(true, 2);
    const Result r = process(s);
    std::vector<double> left, right;
    double cmin[2] = {1, 1}, cmax[2] = {0, 0};
    for (std::size_t i = 0; i < s.xyz.size(); i++)
    {
        if (r.fields.mark[i] != 0)
            continue;
        const int side = s.xyz[i].x() < 0 ? 0 : 1;
        (side == 0 ? left : right).push_back(r.normalized[i]);
        cmin[side] = std::min(cmin[side], s.cos[i]);
        cmax[side] = std::max(cmax[side], s.cos[i]);
    }
    for (int side = 0; side < 2; side++) // each half seen at mixed angles
    {
        CHECK(cmin[side] < 0.6);
        CHECK(cmax[side] > 0.95);
    }
    CHECK(median_of(left) / median_of(right) == doctest::Approx(2.0).epsilon(0.02));
}

TEST_CASE("reflectivity: a point at 80 deg is marked grazing and keeps its raw value; a saturated value is marked")
{
    const Scene s(false, 1);
    const Result r = process(s);
    const std::size_t g = s.grazing;
    CHECK(r.fields.mark[g] == 2);
    CHECK(r.fields.incidence_deg[g] == doctest::Approx(80.0).epsilon(0.05 / 80.0));
    CHECK(r.normalized[g] == s.raw[g]);
    CHECK(r.fields.raw_intensity[g] == s.raw[g]);

    const std::size_t k = s.saturated;
    CHECK(r.fields.mark[k] == 4);
    CHECK(r.normalized[k] == (unsigned short)SAT);
    CHECK(OdometryConfig{}.reflectivity_saturation_value == 151); // the design's default
}

TEST_CASE("reflectivity: the result does not depend on how the cloud is cut into chunks beyond the centroids' sums")
{
    const Scene s(false, 1);
    const Result one = process(s, 1);
    const Result three = process(s, 3);
    // the marks and the normalized values agree; a centroid summed in another order may move a normal by rounding only
    std::size_t differ = 0;
    for (std::size_t i = 0; i < s.xyz.size(); i++)
        if (one.fields.mark[i] != three.fields.mark[i] || std::abs(int(one.normalized[i]) - int(three.normalized[i])) > 1)
            differ++;
    CHECK(differ == 0);
    // the same input in the same order: bit for bit, whatever the threads did
    const Result again = process(s, 3);
    CHECK(again.normalized == three.normalized);
    CHECK(std::memcmp(again.fields.incidence_deg.data(), three.fields.incidence_deg.data(), 4 * s.xyz.size()) == 0);
}

TEST_CASE("reflectivity: voxel normals of a flat, a rough and a sparse cloud")
{
    std::vector<Eigen::Vector3d> plane;
    for (int iy = 0; iy < 25; iy++)
        for (int ix = 0; ix < 25; ix++)
            plane.emplace_back(0.02 * ix, 0.02 * iy, 0.3 * 0.02 * ix); // tilted plane
    const VoxelNormals flat = voxel_normals(plane, 0.10, 10, 0.05);
    const Eigen::Vector3d expect = Eigen::Vector3d(-0.3, 0.0, 1.0).normalized();
    for (std::size_t i = 0; i < plane.size(); i++)
    {
        REQUIRE(flat.stable[i] == 1);
        CHECK(1.0 - std::abs(flat.normal[i].dot(expect)) < 1e-9);
    }
    std::mt19937 gen(3);
    std::uniform_real_distribution<double> u(0.0, 0.5);
    std::vector<Eigen::Vector3d> rough(3000);
    for (auto &p : rough)
        p = Eigen::Vector3d(u(gen), u(gen), u(gen)); // a volume: no stable normal
    const VoxelNormals vol = voxel_normals(rough, 0.10, 10, 0.05);
    CHECK(std::count(vol.stable.begin(), vol.stable.end(), std::uint8_t(1)) == 0);
    std::vector<Eigen::Vector3d> sparse;
    for (std::size_t i = 0; i < plane.size(); i += 40)
        sparse.push_back(plane[i]); // too few neighbours
    const VoxelNormals few = voxel_normals(sparse, 0.10, 10, 0.05);
    CHECK(std::count(few.stable.begin(), few.stable.end(), std::uint8_t(1)) == 0);
}

TEST_CASE("reflectivity: the written value rounds half to even and clips; the scale factor is the ratio of the medians")
{
    CHECK(written_reflectivity(10, ReflectivityMark::Reliable, 2.5, 1.0) == 2);
    CHECK(written_reflectivity(10, ReflectivityMark::Reliable, 3.5, 1.0) == 4);
    CHECK(written_reflectivity(10, ReflectivityMark::Reliable, 1e9, 1.0) == 65535);
    CHECK(written_reflectivity(10, ReflectivityMark::Grazing, 99.0, 2.0) == 10);
    bool measured = false;
    CHECK(reflectivity_scale_factor({1, 2, 3, 4}, {2, 4, 6, 8}, &measured) == doctest::Approx(0.5));
    CHECK(measured);
    CHECK(reflectivity_scale_factor({}, {}, &measured) == 1.0);
    CHECK_FALSE(measured);
}

TEST_CASE("reflectivity: the LAZ writer's extra fields, and none without them")
{
    const std::vector<Eigen::Vector3d> points = {{1.0, 2.0, 3.0}, {-4.0, 5.5, 0.25}, {0.0, 0.0, 9.0}};
    const std::vector<unsigned short> intensity = {10, 20, 30};
    const std::vector<double> times = {1.5, 2.5, 3.5};
    ReflectivityFields f;
    f.raw_intensity = {7, 8, 9};
    f.range_m = {1.25f, 2.5f, 3.75f};
    f.incidence_deg = {10.0f, std::numeric_limits<float>::quiet_NaN(), 80.0f};
    f.mark = {0, 3, 2};
    const auto dir = std::filesystem::temp_directory_path();
    const std::string with = (dir / "lidar_odometry_tests_reflectivity_fields.laz").string();
    const std::string without = (dir / "lidar_odometry_tests_reflectivity_none.laz").string();
    REQUIRE(exportLaz(with, points, intensity, times, 0.0, 0.0, 0.0, &f));
    REQUIRE(exportLaz(without, points, intensity, times));

    const auto read = [](const std::string &file, int &record_length, std::vector<std::vector<laszip_U8>> &extra, std::vector<unsigned short> &inten)
    {
        laszip_POINTER r;
        REQUIRE(laszip_create(&r) == 0);
        laszip_BOOL compressed = 0;
        REQUIRE(laszip_open_reader(r, file.c_str(), &compressed) == 0);
        laszip_header *h;
        laszip_get_header_pointer(r, &h);
        record_length = h->point_data_record_length;
        laszip_point *p;
        laszip_get_point_pointer(r, &p);
        for (laszip_U32 i = 0; i < h->number_of_point_records; i++)
        {
            REQUIRE(laszip_read_point(r) == 0);
            extra.emplace_back(p->extra_bytes, p->extra_bytes + p->num_extra_bytes);
            inten.push_back(p->intensity);
        }
        bool has_descriptor = false;
        for (laszip_U32 v = 0; v < h->number_of_variable_length_records; v++)
            has_descriptor = has_descriptor || (std::strcmp(h->vlrs[v].user_id, "LASF_Spec") == 0 && h->vlrs[v].record_id == 4 &&
                                                h->vlrs[v].record_length_after_header == 4 * 192);
        laszip_close_reader(r);
        laszip_destroy(r);
        return has_descriptor;
    };
    int len = 0;
    std::vector<std::vector<laszip_U8>> extra;
    std::vector<unsigned short> inten;
    CHECK(read(with, len, extra, inten));
    CHECK(len == 28 + 11);
    REQUIRE(extra.size() == 3);
    CHECK(inten == intensity);
    for (std::size_t i = 0; i < 3; i++)
    {
        REQUIRE(extra[i].size() == 11);
        std::uint16_t raw;
        float range, inc;
        std::memcpy(&raw, extra[i].data(), 2);
        std::memcpy(&range, extra[i].data() + 2, 4);
        std::memcpy(&inc, extra[i].data() + 6, 4);
        CHECK(raw == f.raw_intensity[i]);
        CHECK(range == f.range_m[i]);
        CHECK((std::isnan(f.incidence_deg[i]) ? std::isnan(inc) : inc == f.incidence_deg[i]));
        CHECK(extra[i][10] == f.mark[i]);
    }
    extra.clear();
    inten.clear();
    CHECK_FALSE(read(without, len, extra, inten));
    CHECK(len == 28);
    CHECK(extra[0].empty());
    std::filesystem::remove(with);
    std::filesystem::remove(without);
}

TEST_CASE("reflectivity: the [output] settings are loaded and saved")
{
    TomlConfigRepository repo;
    const auto file = (std::filesystem::temp_directory_path() / "lidar_odometry_tests_output_table.toml").string();
    OdometryConfig defaults;
    CHECK(defaults.normalize_reflectivity);
    CHECK(defaults.reflectivity_min_range_m == 1.0);
    CHECK(defaults.reflectivity_max_incidence_deg == 75.0);
    CHECK(defaults.reflectivity_normal_radius_m == 0.10);
    CHECK(defaults.reflectivity_normal_voxel_m == 0.02);
    CHECK(defaults.reflectivity_flatness_max == 0.05);
    CHECK(defaults.reflectivity_saturation_value == 151);
    CHECK(defaults.reflectivity_range_k == 0.0);
    CHECK(defaults.reflectivity_range_ref_m == 10.0);
    CHECK(defaults.reflectivity_response == "cosine");

    OdometryConfig c;
    c.normalize_reflectivity = false;
    c.reflectivity_min_range_m = 0.5;
    c.reflectivity_max_incidence_deg = 70.0;
    c.reflectivity_normal_radius_m = 0.2;
    c.reflectivity_normal_voxel_m = 0.03;
    c.reflectivity_flatness_max = 0.04;
    c.reflectivity_saturation_value = 255;
    c.reflectivity_range_k = -0.5;
    c.reflectivity_range_ref_m = 5.0;
    c.reflectivity_response = "fitted";
    RunPaths paths;
    GuiPreferences gui;
    REQUIRE(repo.save(file, c, paths, gui));
    OdometryConfig l;
    REQUIRE(repo.load(file, l, paths, gui));
    CHECK(l.normalize_reflectivity == false);
    CHECK(l.reflectivity_min_range_m == 0.5);
    CHECK(l.reflectivity_max_incidence_deg == 70.0);
    CHECK(l.reflectivity_normal_radius_m == 0.2);
    CHECK(l.reflectivity_normal_voxel_m == 0.03);
    CHECK(l.reflectivity_flatness_max == 0.04);
    CHECK(l.reflectivity_saturation_value == 255);
    CHECK(l.reflectivity_range_k == -0.5);
    CHECK(l.reflectivity_range_ref_m == 5.0);
    CHECK(l.reflectivity_response == "fitted");
    std::filesystem::remove(file);
}
