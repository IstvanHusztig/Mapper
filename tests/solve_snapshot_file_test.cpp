#include <doctest/doctest.h>

#include "odometry_config.h"
#include "solve_snapshot_file.h"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace fs = std::filesystem;

// The solve snapshot file's format (src/infrastructure/solve_snapshot_file.h) against a fixture the Python reader is tested
// on too (tests/data/term_probes/solve_snapshots_fixture.bin, read by TermProbeSolveSnapshotFile in
// tests/test_term_probes.py): a change on either side fails its own tests. The header's settings hash is the default
// settings', so it is left out of the comparison. LO_UPDATE_GOLDEN=1 rewrites the fixture (a deliberate format change, in
// its own commit, with the Python test's values checked).
namespace
{
    std::string read_bytes(const fs::path &p)
    {
        std::ifstream in(p, std::ios::binary);
        return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    }

    // two columns (a node's x, the start velocity's x), one source, the twelve motions
    WindowSolveSnapshotRecord fixture_record()
    {
        WindowSolveSnapshotRecord r;
        r.window = 7;
        r.state = "result";
        r.time_s = 12.5;
        WindowSolveSnapshot &s = r.snapshot;
        s.times = {12.5};
        s.along = Eigen::Vector3d(0.0, 1.0, 0.0);
        s.columns = {{"x", 0}, {"v_start_x", -1}};
        s.lm_factor = 2.0;
        s.turn_defined = true;
        SolveSource src;
        src.name = "edge_position";
        src.normal.resize(2, 2);
        src.normal.insert(0, 0) = 2.0;
        src.normal.insert(0, 1) = 0.5;
        src.normal.insert(1, 0) = 0.5;
        src.normal.insert(1, 1) = 3.0;
        src.normal.makeCompressed();
        src.gradient = Eigen::Vector2d(0.1, -0.2);
        s.sources.push_back(src);
        s.solved = Eigen::Vector2d(0.3, -0.4);
        s.applied = Eigen::Vector2d(0.15, -0.4);
        s.damping_factor = Eigen::Vector2d(0.5, 1.0);
        for (int i = 0; i < 12; i++)
            s.motions.push_back(Eigen::Vector2d(0.1 * (i + 1), -0.01 * (i + 1)));
        return r;
    }

    // the bytes after the header's settings hash (8 magic + 4 format + 4+8 producer + 4+len run + 4+16 hash)
    std::string after_header(const std::string &bytes, const std::string &run)
    {
        const std::size_t header = 8 + 4 + 4 + 8 + 4 + run.size() + 4 + 16;
        return bytes.size() >= header ? bytes.substr(header) : std::string();
    }
}

TEST_CASE("solve snapshot file: the writer gives the fixture the Python reader is tested on")
{
    const fs::path folder = fs::temp_directory_path() / "lo_solve_snapshot_fixture";
    fs::remove_all(folder);
    {
        FolderSolveSnapshotSink sink(folder, OdometryConfig{}, "fixture_");
        sink.write(fixture_record());
        WindowSolveSnapshotRecord failed;
        failed.window = 8;
        failed.state = "guess";
        failed.time_s = 13.0;
        failed.snapshot.failure = "a node within 3 deg of fi = +-90 deg";
        sink.write(failed);
        REQUIRE(sink.ok());
        CHECK(sink.records() == 2);
    }
    const std::string run = "lo_solve_snapshot_fixture/fixture";
    const std::string written = read_bytes(folder / "fixture_solve_snapshots.bin");
    REQUIRE(written.substr(0, 8) == "DMSOLVE1");
    REQUIRE(written.find(run) != std::string::npos);
    const fs::path fixture = fs::path(LO_REPO_DIR) / "tests" / "data" / "term_probes" / "solve_snapshots_fixture.bin";
    if (const char *update = std::getenv("LO_UPDATE_GOLDEN"); update && std::string(update) == "1")
    {
        std::ofstream(fixture, std::ios::binary) << written;
        MESSAGE("rewrote " << fixture.string());
    }
    REQUIRE(fs::exists(fixture));
    CHECK(after_header(written, run) == after_header(read_bytes(fixture), run));
    fs::remove_all(folder);
}
