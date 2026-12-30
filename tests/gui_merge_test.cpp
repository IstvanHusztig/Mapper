// Merging two results in the window (change merge-two-clouds) without a window: what the dialog offers and says, and the
// whole way from two results open in tabs over the preview to the merged result in a tab of its own, on made-up results.

#include <doctest/doctest.h>

#include "laz_export.h"
#include "merge_follower.h"
#include "place_marks.h"
#include "place_notes_file.h"
#include "run_follower.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    class NullLogger : public Logger
    {
    public:
        void write(LogLevel, std::string_view) override {}
    };

    constexpr double DEG = 3.14159265358979323846 / 180.0;

    struct Folder
    {
        fs::path path;
        explicit Folder(const std::string &name) : path(fs::temp_directory_path() / ("dmapper_gui_merge_" + name))
        {
            fs::remove_all(path);
            fs::create_directories(path);
        }
        ~Folder()
        {
            std::error_code error;
            fs::remove_all(path, error);
        }
    };

    const Eigen::Vector3d rock_a(-6.0, 0.9, -1.2), rock_b(6.0, -0.8, -1.2);

    // a passage along x, 30 m long, with two boxes on its floor
    std::vector<Eigen::Vector3d> passage(unsigned seed)
    {
        std::mt19937 engine(seed);
        const auto uniform = [&](double from, double to) { return from + (to - from) * (engine() / 4294967296.0); };
        std::vector<Eigen::Vector3d> out;
        for (int k = 0; k < 40000; k++)
        {
            out.emplace_back(uniform(-15, 15), uniform(-1.5, 1.5), k % 2 ? 1.2 : -1.2);
            out.emplace_back(uniform(-15, 15), k % 2 ? 1.5 : -1.5, uniform(-1.2, 1.2));
        }
        for (int k = 0; k < 6000; k++)
        {
            const double side = uniform(-0.5, 0.5), face = k % 2 ? 0.5 : -0.5;
            const Eigen::Vector3d p = k % 4 < 2 ? Eigen::Vector3d(side, face, uniform(0, 0.7)) : Eigen::Vector3d(face, side, uniform(0, 0.7));
            out.push_back((k % 8 < 4 ? rock_a : rock_b) + p);
        }
        return out;
    }

    // a result of one chunk: a walk along x through this passage, everything moved into the result's own map; the two rocks
    // marked as merging spots. blur_m: every point moved by up to this much, so that no surface is left
    void make_result(const fs::path &folder, unsigned seed, const Eigen::Affine3d &to_map, const Eigen::Vector3d &click_error, double blur_m = 0.0)
    {
        fs::create_directories(folder);
        std::ofstream(folder / "session_poses.mrp") << "1\nscan_lio_0.laz\n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n";
        {
            std::ofstream trajectory(folder / "trajectory_lio_0.csv");
            trajectory << "header\n";
            for (int k = 0; k < 300; k++)
            {
                const Eigen::Vector3d at = to_map * Eigen::Vector3d(-15.0 + 0.1 * k, 0, 0);
                const Eigen::Matrix3d r = to_map.rotation();
                trajectory << std::llround((1.0 + 0.1 * k) * 1e9);
                for (int row = 0; row < 3; row++)
                    trajectory << " " << r(row, 0) << " " << r(row, 1) << " " << r(row, 2) << " " << at[row];
                trajectory << " 1794565125506232832 0 0 0\n";
            }
        }
        std::vector<Eigen::Vector3d> points;
        std::vector<double> times;
        std::mt19937 engine(seed + 100);
        const auto blur = [&] { return blur_m * (engine() / 2147483648.0 - 1.0); };
        for (const Eigen::Vector3d &p : passage(seed))
        {
            points.push_back(to_map * p + (blur_m > 0.0 ? Eigen::Vector3d(blur(), blur(), blur()) : Eigen::Vector3d::Zero()));
            times.push_back(1.0 + 29.0 * times.size() / 86000.0);
        }
        REQUIRE(exportLaz((folder / "scan_lio_0.laz").string(), points, std::vector<unsigned short>(points.size(), 100), times, 0, 0, 0));
        PlaceNotes notes;
        for (const Eigen::Vector3d &rock : {rock_a, rock_b})
        {
            const Eigen::Vector3d at = to_map * rock + click_error;
            PlaceNote spot;
            spot.id = "A" + std::to_string(notes.places.size() + 1);
            spot.title = "Merging spot " + std::to_string(notes.places.size() + 1);
            spot.added = true;
            spot.time_s = 10.0;
            spot.spot = {at.x(), at.y(), at.z()};
            notes.places.push_back(spot);
        }
        REQUIRE(write_place_notes(folder, notes).empty());
    }

    Eigen::Affine3d known_move() { return Eigen::Translation3d(40, -7, 2) * Eigen::AngleAxisd(140 * DEG, Eigen::Vector3d::UnitZ()) * Eigen::Affine3d::Identity(); }

    // the window's parts without the window, two results open
    struct Desk
    {
        Folder folder;
        GuiViewModel model;
        RunView view;
        TabBook tabs;
        RunFollower runs{model, view, tabs, "Results"};
        MergeFollower merge{model, view, tabs, "Results"};
        std::array<std::uint64_t, 2> results{};

        explicit Desk(const std::string &name) : folder(name)
        {
            make_result(folder.path / "one", 1, Eigen::Affine3d::Identity(), {0.2, -0.1, 0.1});
            make_result(folder.path / "two", 2, known_move().inverse(), Eigen::Vector3d::Zero());
            for (const std::size_t k : {0, 1})
            {
                const std::string path = (folder.path / (k == 0 ? "one" : "two")).string();
                results[k] = tabs.add_result_of(0, "Results", path, k == 0 ? "one" : "two");
                model.results().ask(results[k], path);
                view.show_result(results[k]);
            }
        }
        // frames until this holds, 30 s at most
        bool frames_until(const std::function<bool()> &holds)
        {
            for (int k = 0; k < 3000; k++)
            {
                runs.update();
                merge.update();
                if (holds())
                    return true;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            return false;
        }
        // the first two clouds and their spots, as the dialog fills them in
        MergeReady choose(MergeChoice &choice)
        {
            settle(choice, merge.clouds());
            return merge_ready(choice, merge.clouds());
        }
        // the merged results written, a half-written one too
        std::vector<std::string> written() const
        {
            std::vector<std::string> found;
            for (const fs::directory_entry &entry : fs::directory_iterator(folder.path))
                if (entry.path().filename().string().starts_with("merged_result"))
                    found.push_back(entry.path().string());
            return found;
        }
        bool preview_there() const { return tabs.front().type == MergeFollower::preview_type; }
    };

    MergeCloud cloud(std::uint64_t tab, const std::vector<Eigen::Vector3d> &spots)
    {
        MergeCloud c{tab, "cloud " + std::to_string(tab), "C:/data/" + std::to_string(tab), {}};
        for (const Eigen::Vector3d &at : spots)
            c.spots.push_back({"A" + std::to_string(c.spots.size() + 1), "spot", at});
        return c;
    }
}

TEST_CASE("merge dialog: filled with the open clouds and their spots in order; what is gone leaves the choice")
{
    std::vector<MergeCloud> clouds{cloud(4, {{0, 0, 0}, {9, 0, 0}, {20, 0, 0}}), cloud(7, {{0, 0, 0}, {0, 9, 0}})};
    MergeChoice choice;
    settle(choice, clouds);
    CHECK(choice.tabs == std::array<std::uint64_t, 2>{4, 7});
    CHECK(choice.spots[0] == std::array<std::string, 2>{"A1", "A1"});
    CHECK(choice.spots[1] == std::array<std::string, 2>{"A2", "A2"});
    CHECK(merge_ready(choice, clouds).ask);
    CHECK_FALSE(merge_ready(choice, clouds).warning);

    choice.spots[1][0] = "A3"; // the user's choice stays
    settle(choice, clouds);
    CHECK(choice.spots[1][0] == "A3");
    clouds[0].spots.pop_back(); // its spot deleted
    settle(choice, clouds);
    CHECK(choice.spots[1][0] == "A2");
    clouds.pop_back(); // its tab closed
    settle(choice, clouds);
    CHECK(choice.tabs == std::array<std::uint64_t, 2>{4, 0});
    CHECK_FALSE(merge_ready(choice, clouds).ask);
}

TEST_CASE("merge dialog: spots of the same name become a pair, whatever their order; the user's choice goes before it")
{
    std::vector<MergeCloud> clouds{cloud(4, {{0, 0, 0}, {9, 0, 0}, {20, 0, 0}}), cloud(7, {{0, 9, 0}, {0, 0, 0}})};
    const auto name = [&](std::size_t c, const std::vector<std::string> &names) {
        for (std::size_t k = 0; k < names.size(); k++)
            clouds[c].spots[k].title = names[k];
    };
    name(0, {"entrance", "Rock", "corner"});
    name(1, {"corner", " rock "});
    using Pair = std::array<std::string, 2>;
    MergeChoice choice;
    settle(choice, clouds);
    CHECK(choice.spots[0] == Pair{"A2", "A2"}); // the rock; "entrance" is in one cloud only
    CHECK(choice.spots[1] == Pair{"A3", "A1"}); // the corner
    settle(choice, clouds);
    CHECK(choice.spots[0] == Pair{"A2", "A2"});

    // named later, with the dialog open: the pairs follow the names
    name(1, {"rock", "corner"});
    settle(choice, clouds);
    CHECK(choice.spots[0] == Pair{"A2", "A1"});
    CHECK(choice.spots[1] == Pair{"A3", "A2"});

    // the user takes another spot of cloud 1: it stays, and the rest is filled around it
    choice.spots[0][0] = "A1";
    settle(choice, clouds);
    CHECK(choice.spots[0][0] == "A1");
    CHECK(choice.spots[1] == Pair{"A2", "A1"});
    CHECK(choice.spots[0][1] == "A2");
    settle(choice, clouds);
    CHECK(choice.spots[0] == Pair{"A1", "A2"});

    // no name in both: in their order; a name of spaces only is none
    MergeChoice other;
    name(0, {" ", "b", "c"});
    name(1, {" ", "e"});
    settle(other, clouds);
    CHECK(other.spots[0] == Pair{"A1", "A1"});
    CHECK(other.spots[1] == Pair{"A2", "A2"});
}

TEST_CASE("merge dialog: it says why a choice cannot be merged")
{
    const auto words = [](const std::vector<MergeCloud> &clouds, const std::function<void(MergeChoice &)> &change = [](MergeChoice &) {}) {
        MergeChoice choice;
        settle(choice, clouds);
        change(choice);
        const MergeReady ready = merge_ready(choice, clouds);
        CHECK_FALSE(ready.ask);
        CHECK(ready.warning);
        return ready.words;
    };
    const std::vector<Eigen::Vector3d> two{{0, 0, 0}, {9, 0, 0}};
    CHECK(words({cloud(1, two), cloud(2, {{0, 0, 0}})}).find("cloud 2 needs two tie points") == 0);
    CHECK(words({cloud(1, two), cloud(2, {{0, 0, 0}, {12, 0, 0}})}).find("swapped") != std::string::npos);
    CHECK(words({cloud(1, {{0, 0, 0}, {1, 0, 0}}), cloud(2, {{0, 0, 0}, {1, 0, 0}})}).find("too close") != std::string::npos);
    CHECK(words({cloud(1, two), cloud(2, two)}, [](MergeChoice &c) { c.tabs[1] = c.tabs[0]; }).find("two different clouds") != std::string::npos);
    CHECK(words({cloud(1, two), cloud(2, two)}, [](MergeChoice &c) { c.spots[1] = c.spots[0]; }).find("different tie points") != std::string::npos);
    CHECK_FALSE(merge_blocked(1).empty());
    CHECK(merge_blocked(2).empty());
}

TEST_CASE("merge: two open results, their preview in a tab of its own, and the merged result in its place once saved")
{
    Desk desk("saved");
    REQUIRE(desk.frames_until([&] { return desk.merge.clouds().size() == 2; }));
    MergeChoice choice;
    const MergeReady ready = desk.choose(choice);
    REQUIRE(ready.ask);
    desk.merge.start(*ready.ask, choice.tabs);
    REQUIRE(desk.frames_until([&] { return desk.preview_there(); }));

    const Eigen::Affine3d found = desk.model.merger().state().fit.second_in_first;
    const Eigen::Vector3d middle = known_move().inverse() * Eigen::Vector3d::Zero();
    CHECK((found * middle).norm() < 0.03);
    CHECK(Eigen::AngleAxisd(found.rotation() * known_move().rotation().transpose()).angle() < 0.2 * DEG);

    desk.merge.show();
    int shown = 0;
    for (const Session &s : desk.view.scene().sessions)
        shown += s.shown && s.one_colour && s.points() > 0;
    CHECK(shown == 2);
    CHECK((desk.view.result_session(desk.results[1]).placement.cast<double>() * middle).norm() < 0.03);
    CHECK(desk.written().empty()); // nothing saved yet

    desk.merge.save();
    REQUIRE(desk.frames_until([&] { return !desk.preview_there(); }));
    REQUIRE(desk.written().size() == 1);
    CHECK(desk.tabs.find_folder("Results", desk.written()[0]) != nullptr);
    CHECK(desk.tabs.tabs().size() == 4); // the first one, the two results, the merged one
    CHECK(desk.tabs.front().type == "Results");
    desk.view.show_result(desk.tabs.front().id); // as the window does with the tab in front
    // as every result again: its own colours, in its own place
    desk.view.show_result(desk.results[1]);
    CHECK_FALSE(desk.view.front_session().one_colour);
    CHECK(desk.view.front_session().placement.isApprox(Eigen::Affine3f::Identity()));
    REQUIRE(desk.frames_until([&] { return desk.merge.clouds().size() == 3; })); // it can be merged again
    CHECK(desk.merge.clouds().back().spots.size() + desk.merge.clouds().front().spots.size() >= 4);
}

TEST_CASE("merge: discarded, or one of its results closed, the preview goes and nothing is written")
{
    Desk desk("discarded");
    REQUIRE(desk.frames_until([&] { return desk.merge.clouds().size() == 2; }));
    MergeChoice choice;
    const MergeReady ready = desk.choose(choice);
    REQUIRE(ready.ask);
    desk.merge.start(*ready.ask, choice.tabs);
    REQUIRE(desk.frames_until([&] { return desk.preview_there(); }));
    desk.merge.discard();
    CHECK_FALSE(desk.preview_there());

    desk.merge.start(*ready.ask, choice.tabs);
    REQUIRE(desk.frames_until([&] { return desk.preview_there(); }));
    desk.model.results().close(desk.results[1]);
    desk.view.close(desk.results[1]);
    desk.merge.update();
    CHECK_FALSE(desk.preview_there());
    CHECK(desk.model.merger().state().step == MergeState::Step::None);
    CHECK(desk.written().empty());
}

TEST_CASE("merge: another result loaded into one of the two tabs ends the preview")
{
    Desk desk("replaced");
    make_result(desk.folder.path / "three", 3, Eigen::Affine3d::Identity(), Eigen::Vector3d::Zero());
    REQUIRE(desk.frames_until([&] { return desk.merge.clouds().size() == 2; }));
    MergeChoice choice;
    const MergeReady ready = desk.choose(choice);
    REQUIRE(ready.ask);
    desk.merge.start(*ready.ask, choice.tabs);
    REQUIRE(desk.frames_until([&] { return desk.preview_there(); }));
    desk.model.results().ask(desk.results[1], (desk.folder.path / "three").string());
    CHECK(desk.frames_until([&] { return !desk.preview_there(); }));
    CHECK(desk.model.merger().state().step == MergeState::Step::None);
}

TEST_CASE("merge: marking a spot again after one was deleted gives it the free number")
{
    Session session;
    session.add_node({{0, 0, 0}, 0, 0.0f});
    session.add_node({{1, 0, 0}, 0, 1.0f});
    session.windows.resize(1);
    OpenedResults results([]() -> Logger & { static NullLogger none; return none; }(), [] {}, [] { return false; });
    PlaceMarks marks;
    PlaceRequest mark;
    mark.add_spot = SpotAt{{0.5f, 1.0f, 0.0f}, 0.2, true};
    for (int k = 0; k < 2; k++)
        marks.apply(mark, session, std::nullopt, results.front());
    REQUIRE(session.places.size() == 2);
    CHECK(session.places[1].title == "Tie point 2");
    PlaceRequest remove;
    remove.delete_place = 0;
    marks.apply(remove, session, std::nullopt, results.front());
    marks.apply(mark, session, std::nullopt, results.front());
    REQUIRE(session.places.size() == 2);
    CHECK(session.places[1].title == "Tie point 1");
    CHECK(session.places[1].merging());
}

TEST_CASE("merge: while a scan is processed it waits, and goes on afterwards; marks without points around them are refused")
{
    Desk desk("waits");
    REQUIRE(desk.frames_until([&] { return desk.merge.clouds().size() == 2; }));
    MergeChoice choice;
    const MergeReady ready = desk.choose(choice);
    REQUIRE(ready.ask);
    CloudMerger &merger = desk.model.merger();
    merger.hold();
    merger.fit(*ready.ask);
    CHECK(merger.state().waits);
    CHECK_FALSE(merger.working());
    merger.release();
    merger.hold(); // stopped while it reads, or fitted already
    merger.wait();
    merger.release();
    merger.wait();
    CHECK(merger.state().step == MergeState::Step::Fitted);

    MergeAsk elsewhere = *ready.ask; // cloud 2's marks above everything it saw
    const Eigen::Affine3d to_second = known_move().inverse();
    elsewhere.pairs[0].second = to_second * Eigen::Vector3d(-14.0, 1.5, 9.0);
    elsewhere.pairs[1].second = to_second * Eigen::Vector3d(-2.0, 1.5, 9.0);
    merger.fit(elsewhere);
    merger.wait();
    CHECK(merger.state().step == MergeState::Step::None);
    CHECK_FALSE(merger.state().error.empty());
}

TEST_CASE("merge: two clouds that do not lie on each other at the spots are refused, and nothing can be saved")
{
    Desk desk("strangers");
    REQUIRE(desk.frames_until([&] { return desk.merge.clouds().size() == 2; }));
    MergeChoice choice;
    const MergeReady ready = desk.choose(choice);
    REQUIRE(ready.ask);
    MergeAsk strangers = *ready.ask; // the marks agree, the clouds around them don't
    strangers.second = desk.folder.path / "strange";
    make_result(strangers.second, 5, known_move().inverse(), Eigen::Vector3d::Zero(), 1.0);
    CloudMerger &merger = desk.model.merger();
    merger.fit(strangers);
    merger.wait();
    CHECK(merger.state().step == MergeState::Step::None);
    CHECK(merger.state().error.find("the two clouds do not lie on each other at the tie points") != std::string::npos);
    merger.save();
    merger.wait();
    CHECK(desk.written().empty());
    merger.fit(*ready.ask); // the right ones afterwards
    merger.wait();
    CHECK(merger.state().step == MergeState::Step::Fitted);
    CHECK(merger.state().error.empty());
}

TEST_CASE("merge dialog: a direction the surfaces do not hold is warned of, by its name")
{
    cloud_merge::MergeFit fit;
    fit.share = 0.9;
    fit.median_distance_m = 0.005;
    fit.held_to_m = 0.001;
    CHECK(fit_words(fit).warning.empty());
    CHECK(fit_words(fit).found.find("90 %") == 0);
    fit.held_to_m = std::numeric_limits<double>::infinity();
    CHECK(fit_words(fit).warning.find("do not hold cloud 2 in one direction, usually along the passage") != std::string::npos);
    fit.weakest_direction = Eigen::Vector3d::UnitZ();
    CHECK(fit_words(fit).warning.find("do not hold cloud 2 in height") != std::string::npos);
}
