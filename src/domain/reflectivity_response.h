#pragma once

// How the recorded reflectivity answers to the range and to the angle of incidence, measured on the recording itself
// (change reflectivity-fitted-response, design D1-D6; the reference is tools/reflectivity_response.py):
//   D1  log(raw) = level(piece) + f(range bin) + g(angle). A piece is a 5 cm voxel of one output chunk: one bit of
//       surface seen from several places, so what differs between its points is the response and noise;
//   D2  range bins of 2.5 cm from 0.3 to 3 m, then each 10 % wider, to 60 m, fitted as a value per bin; angle bins of
//       2.5 deg to 80 deg, fitted as the line through the values at their centres (with 5 deg the line cut the corner
//       of a law that bends near grazing, and the range bins took the rest: 2 % on a floor). The lookup interpolates both;
//   D3  least squares over all bins at once, the pieces' levels eliminated, Huber weights, 10 rounds. A bin is measured
//       with at least 2000 points of the fit and a standard error of at most 5 % against the block's anchor; the others
//       take the nearest measured bin's factor. The errors take the points as independent: they sort bins, no more;
//   D4  at most 20 million points enter: with more, whole pieces are drawn by a hash of their chunk and place;
//   D5  the written value is the raw one divided by both factors; a saturated one is kept;
//   D6  with fewer than half of all points in measured range bins the response is not used: the cosine instead.
// The result does not depend on the number of threads: each chunk's sums are its own, joined in the chunks' order.

#include <Eigen/Dense>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace reflectivity_response
{
constexpr double PIECE_M = 0.05;
constexpr std::size_t MIN_PIECE_POINTS = 6;
constexpr long long MIN_BIN_POINTS = 2000;
constexpr double MAX_STANDARD_ERROR = 0.05;
constexpr std::size_t MAX_FIT_POINTS = 20'000'000;
constexpr double MIN_MEASURED_SHARE = 0.5;

const std::vector<double> &range_edges();
const std::vector<double> &angle_edges();
// the bin of a value (edges[k] <= value < edges[k + 1]); -1 outside, also for NaN
int bin_of(double value, const std::vector<double> &edges);
// whether a piece enters at this share: a number in [0, 1) from its chunk and voxel alone, below the share
bool drawn(std::size_t chunk, std::uint64_t voxel_key, double share);

// runs body(i) for every i in [0, n), in any order or in parallel
using ForEachIndex = std::function<void(std::size_t n, const std::function<void(std::size_t)> &body)>;
void for_each_parallel(std::size_t n, const std::function<void(std::size_t)> &body);
} // namespace reflectivity_response

// the points of the fit, chunk by chunk
class ResponseSamples
{
public:
    // total_points: of the whole cloud, for the share of the pieces drawn
    ResponseSamples(std::size_t total_points, double saturation_value,
                    std::size_t most_points = reflectivity_response::MAX_FIT_POINTS);
    // all points of the next output chunk, in one call; incidence_deg is NaN without a normal
    void add_chunk(const std::vector<Eigen::Vector3d> &points, const std::vector<unsigned short> &raw,
                   const std::vector<float> &range_m, const std::vector<float> &incidence_deg);

    struct Sample
    {
        std::uint16_t raw;
        std::int16_t range_bin;
        float incidence_deg;
    };
    struct Chunk
    {
        std::vector<Sample> samples;            // piece after piece
        std::vector<std::uint32_t> piece_sizes; // each at least MIN_PIECE_POINTS
    };
    const std::vector<Chunk> &chunks() const { return chunks_; }
    double share() const { return share_; }
    long long points() const { return points_; } // all points given, and how many of them lie in each bin
    const std::vector<long long> &range_points() const { return range_points_; }
    const std::vector<long long> &angle_points() const { return angle_points_; }

private:
    double share_, saturation_value_;
    long long points_ = 0;
    std::vector<long long> range_points_, angle_points_;
    std::vector<Chunk> chunks_;
};

// one block of the table, range or angle
struct ResponseBins
{
    std::vector<double> log_factor;     // a bin not measured holds the nearest measured one's
    std::vector<double> standard_error; // NaN where the data do not connect the bin to the anchor
    std::vector<std::uint8_t> measured;
    std::vector<long long> points, fit_points; // of the whole cloud; of the fit
    std::string reference = "none";            // where the factor is 1
};

struct ReflectivityResponse
{
    ReflectivityResponse(); // every factor 1, nothing measured, the cosine to be used
    ResponseBins range, angle;
    long long points = 0, fit_points = 0, pieces = 0;
    double share = 1.0;          // of the pieces drawn
    double measured_share = 0.0; // of all points, in measured range bins
    bool use_cosine = true;      // the response is not used (D6), for this reason
    std::string reason = "no points";
    // about the fit, as logarithms; NaN without one
    double spread, last_round_moved, scatter_recorded, scatter_corrected;

    double log_factor(double range_m, double incidence_deg) const; // without an angle (NaN) the range's alone
    std::uint16_t written(double raw, double range_m, double incidence_deg, double saturation_value) const;
    std::vector<std::string> summary() const; // log lines
};

ReflectivityResponse fit_reflectivity_response(
    const ResponseSamples &samples,
    const reflectivity_response::ForEachIndex &for_each = reflectivity_response::for_each_parallel);
