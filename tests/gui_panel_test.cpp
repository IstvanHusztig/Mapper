// The window's panels drawn by ImGui without a window or OpenGL, and clicked with a made-up mouse: what a button of the
// tab row (per-term-probes 10.6d) really asks for. A program of its own, as lidar_odometry_tests has no ImGui.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "panels/panels.h"

#include <imgui_internal.h> // where an open menu is

#include <functional>
#include <string>

namespace
{
    class PanelStage
    {
    public:
        PanelStage()
        {
            ImGui::CreateContext();
            ImGuiIO &io = ImGui::GetIO();
            io.IniFilename = nullptr;
            io.DisplaySize = ImVec2(1280.0f, 800.0f);
            io.DeltaTime = 0.02f;
            io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures; // no texture is ever made
            fonts_ = load_fonts();
            apply_style(theme(true), 1.0f);
        }
        ~PanelStage()
        {
            for (ImTextureData *texture : ImGui::GetPlatformIO().Textures)
                texture->SetStatus(ImTextureStatus_Destroyed);
            ImGui::DestroyContext();
        }
        PanelStage(const PanelStage &) = delete;
        PanelStage &operator=(const PanelStage &) = delete;

        Look look() const { return {theme(true), fonts_}; }
        // one frame of what `draw` draws; what it asked for
        Request frame(const std::function<void(const Look &, Request &)> &draw)
        {
            ImGui::NewFrame();
            Request request;
            draw(look(), request);
            ImGui::Render();
            for (ImTextureData *texture : ImGui::GetPlatformIO().Textures)
                if (texture->Status != ImTextureStatus_OK && texture->Status != ImTextureStatus_Destroyed)
                {
                    texture->SetTexID(ImTextureID(1));
                    texture->SetStatus(ImTextureStatus_OK);
                }
            return request;
        }

    private:
        Fonts fonts_;
    };

    // the row of tabs, driven as App does it: what a frame asks for is done after it
    class TabRow
    {
    public:
        TabBook book;

        Request click(float x, float y)
        {
            ImGuiIO &io = ImGui::GetIO();
            io.AddMousePosEvent(x, y);
            Request asked = draw();
            merge(asked, draw());
            for (const bool down : {true, false})
            {
                io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
                merge(asked, draw());
            }
            merge(asked, draw());
            return asked;
        }
        // scans the row for the places that ask for something, from the left; the row's empty end stops it
        float find(const std::function<bool(const Request &)> &wanted)
        {
            for (float x = 4.0f; x < row_end_ + 60.0f; x += 3.0f)
                if (wanted(click(x, middle)))
                    return x;
            return -1.0f;
        }
        static constexpr float middle = 72.0f;

    private:
        Request draw()
        {
            return stage_.frame([this](const Look &look, Request &request) {
                tab_type_dropdown(look, {0.0f, 0.0f, 170.0f, 54.0f}, book, request);
                row_end_ = tab_strip(look, {0.0f, 54.0f, 1280.0f, 32.0f}, book, request).x;
            });
        }
        static void merge(Request &into, const Request &from)
        {
            into.tab_add = into.tab_add || from.tab_add;
            into.tab_close = from.tab_close ? from.tab_close : into.tab_close;
            into.tab_front = from.tab_front ? from.tab_front : into.tab_front;
        }
        PanelStage stage_;
        float row_end_ = 0.0f;
    };
}

TEST_CASE("tab row: the x of a tab asks to close that tab, and not to bring it to the front")
{
    TabRow row;
    const std::uint64_t first = row.book.front().id;
    const std::uint64_t second = row.book.add();
    for (const std::uint64_t tab : {first, second})
    {
        const float x = row.find([&](const Request &r) { return r.tab_close == tab; });
        REQUIRE(x > 0.0f);
        CHECK_FALSE(row.click(x, TabRow::middle).tab_front);
    }
}

TEST_CASE("tab row: a click on a tab's name brings it to the front; a tab whose run goes has its x too")
{
    TabRow row;
    const std::uint64_t first = row.book.front().id;
    row.book.add();
    CHECK(row.find([&](const Request &r) { return r.tab_front == first; }) > 0.0f);
    row.book.set_busy(first, true);
    CHECK(row.find([&](const Request &r) { return r.tab_close == first; }) > 0.0f); // it closes after a countdown (TabClosing)
}

TEST_CASE("tab closing: the countdown's button keeps the tab; while the run stops there is none")
{
    PanelStage stage;
    TabClosing closing;
    const auto asked = [&](float x, float y) {
        ImGuiIO &io = ImGui::GetIO();
        bool keep = false;
        const auto frame = [&] {
            keep = stage.frame([&](const Look &look, Request &r) { tab_closing_box(look, {0.0f, 100.0f, 1280.0f, 600.0f}, closing, "Processing-a", 5, r); }).keep_tab || keep;
        };
        io.AddMousePosEvent(x, y);
        frame();
        frame();
        for (const bool down : {true, false})
        {
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
            frame();
        }
        frame();
        return keep;
    };
    const auto anywhere = [&] {
        for (float y = 110.0f; y < 260.0f; y += 12.0f)
            for (float x = 420.0f; x < 860.0f; x += 40.0f)
                if (asked(x, y))
                    return true;
        return false;
    };
    CHECK_FALSE(anywhere()); // no tab is being closed
    closing.ask(1, 0.0);
    CHECK(anywhere());
    closing.step(5.0, true);
    REQUIRE(closing.stopping());
    CHECK_FALSE(anywhere());
}

TEST_CASE("tab row: + asks for a new tab, with any number of tabs of any type open")
{
    TabRow row;
    for (const char *type : {"Processing", "Results", "Results", "Processing"})
    {
        row.book.choose_type(type);
        row.book.fill(row.book.front().id, std::string("C:/data/") + type, type);
        const float x = row.find([](const Request &r) { return r.tab_add; });
        REQUIRE(x > 0.0f);
        row.book.choose_type(type); // the scan clicked nothing into the book
        row.book.add();
        CHECK(row.book.front().type == type);
    }
    CHECK(row.book.tabs().size() == 5);
}

TEST_CASE("panels: a Processing tab's and a Results tab's left panel are drawn, also while a result waits to be read")
{
    PanelStage stage;
    GuiViewModel model;
    model.select_setup(1);
    model.results().select(2);
    model.results().ask(2, "C:/data/lio_result_1");
    Session session;
    PlacesView places;
    ResultViewOptions options;
    const Shortcuts shortcuts;
    const Request request = stage.frame([&](const Look &look, Request &r) {
        run_panel(look, {0.0f, 0.0f, 320.0f, 700.0f}, model, shortcuts, r);
        result_panel(look, {320.0f, 0.0f, 320.0f, 700.0f}, model, session, places, options, r);
    });
    CHECK_FALSE(request.start);
    CHECK_FALSE(request.open_saved_result);
}

namespace
{
    // clicks all over an area until a click asks for something wanted; false: none does
    bool click_for(PanelStage &stage, const ViewArea &area, const std::function<void(const Look &, Request &)> &draw, const std::function<bool(const Request &)> &wanted, float step = 40.0f)
    {
        ImGuiIO &io = ImGui::GetIO();
        for (float y = area.y + 6.0f; y < area.y + area.height; y += 12.0f)
            for (float x = area.x + 20.0f; x < area.x + area.width; x += step)
            {
                io.AddMousePosEvent(x, y);
                bool asked = wanted(stage.frame(draw)) || wanted(stage.frame(draw));
                for (const bool down : {true, false})
                {
                    io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
                    asked = wanted(stage.frame(draw)) || asked;
                }
                if (asked)
                    return true;
                io.AddKeyEvent(ImGuiKey_Escape, true); // a list opened by the click
                stage.frame(draw);
                io.AddKeyEvent(ImGuiKey_Escape, false);
                stage.frame(draw);
            }
        return false;
    }
}

TEST_CASE("merge dialog: Merge asks for the two results and pairs chosen; not while one is going or a spot is missing")
{
    std::vector<MergeCloud> clouds{{4, "one", "C:/data/one", {{"A1", "rock", {0, 0, 0}}, {"A2", "corner", {9, 0, 0}}}},
                                   {7, "two", "C:/data/two", {{"A1", "rock", {5, 5, 0}}, {"A2", "corner", {5, 14, 0}}}}};
    MergeState state;
    std::optional<MergeStart> asked;
    const auto merge_clicked = [&] {
        PanelStage stage;
        MergeChoice choice;
        ViewArea area;
        const auto draw = [&](const Look &look, Request &r) {
            bool open = true; // its close button does nothing here
            area = merge_dialog(look, open, choice, clouds, state, r);
        };
        stage.frame(draw);
        stage.frame(draw); // it has its size now
        return click_for(stage, area, draw, [&](const Request &r) {
            asked = r.merge ? r.merge : asked;
            return r.merge.has_value();
        });
    };
    REQUIRE(merge_clicked());
    CHECK(asked->tabs[0] + asked->tabs[1] == 11);
    CHECK(asked->ask.first != asked->ask.second);
    state.step = MergeState::Step::Fitting;
    CHECK_FALSE(merge_clicked());
    state.step = MergeState::Step::None;
    clouds[1].spots.pop_back();
    CHECK_FALSE(merge_clicked());
}

TEST_CASE("merge dialog: Cancel stands beside Merge, as high as it")
{
    const std::vector<MergeCloud> clouds;
    MergeState state;
    state.step = MergeState::Step::Fitting;
    MergeChoice choice;
    PanelStage stage;
    ViewArea area;
    const auto draw = [&](const Look &look, Request &r) {
        bool open = true;
        area = merge_dialog(look, open, choice, clouds, state, r);
    };
    stage.frame(draw);
    stage.frame(draw); // it has its size now
    REQUIRE(click_for(stage, area, draw, [](const Request &r) { return r.discard_merge; }));
    // what lies under the pointer, along the buttons' row and then down each of the two
    const ImVec2 cancel = ImGui::GetIO().MousePos;
    const auto item_at = [&](float x, float y) {
        ImGui::GetIO().AddMousePosEvent(x, y);
        stage.frame(draw);
        stage.frame(draw);
        return ImGui::GetHoveredID();
    };
    const auto top_and_bottom = [&](float x) {
        const ImGuiID item = item_at(x, cancel.y);
        float top = cancel.y, bottom = cancel.y;
        while (item_at(x, top - 1.0f) == item)
            top -= 1.0f;
        while (item_at(x, bottom + 1.0f) == item)
            bottom += 1.0f;
        return std::array<float, 2>{top, bottom};
    };
    const float merge_x = area.x + 20.0f;
    REQUIRE(item_at(merge_x, cancel.y) != 0);
    REQUIRE(item_at(merge_x, cancel.y) != item_at(cancel.x, cancel.y));
    CHECK(top_and_bottom(merge_x) == top_and_bottom(cancel.x));
}

TEST_CASE("places list: a spot to look into has its export and its eye, a merging spot neither; both can be deleted")
{
    const auto asks = [](bool merging, const std::function<bool(const PlaceRequest &)> &wanted) {
        PanelStage stage;
        Session session;
        ScenePlace spot;
        spot.id = "A1";
        spot.title = "rock";
        spot.added = spot.located = true;
        spot.time_s = 1.0;
        spot.spot = Eigen::Vector3f::Zero();
        if (!merging)
            spot.analysis.emplace();
        session.places = {spot};
        PlacesView places;
        const ViewArea area{0.0f, 0.0f, 320.0f, 200.0f};
        const auto draw = [&](const Look &look, Request &r) {
            ImGui::SetNextWindowPos(ImVec2(area.x, area.y));
            ImGui::SetNextWindowSize(ImVec2(area.width, area.height));
            ImGui::Begin("places", nullptr, ImGuiWindowFlags_NoDecoration);
            places_list(look, session, places, r.places);
            ImGui::End();
        };
        ImGuiIO &io = ImGui::GetIO();
        for (float y = 10.0f; y < 80.0f; y += 10.0f) // the box's header, icon by icon
            for (float x = 10.0f; x < area.width; x += 10.0f)
            {
                io.AddMousePosEvent(x, y);
                stage.frame(draw);
                bool asked = false;
                for (const bool down : {true, false})
                {
                    io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
                    asked = wanted(stage.frame(draw).places) || asked;
                }
                if (asked)
                    return true;
            }
        return false;
    };
    const auto exports = [](const PlaceRequest &r) { return r.export_place.has_value(); };
    const auto hides = [](const PlaceRequest &r) { return r.hide_place.has_value(); };
    const auto deletes = [](const PlaceRequest &r) { return r.delete_place.has_value(); };
    CHECK(asks(false, exports));
    CHECK(asks(false, hides));
    CHECK(asks(false, deletes));
    CHECK_FALSE(asks(true, exports));
    CHECK_FALSE(asks(true, hides));
    CHECK(asks(true, deletes));
}

TEST_CASE("toolbar: the Point cloud menu has Merge cloud..., which asks for the dialog; not while it is blocked")
{
    // the menu opened by its button, then every line of it clicked until one asks for the dialog
    const auto merge_from_menu = [](const std::string &blocked) {
        PanelStage stage;
        Camera camera;
        ViewOptions options;
        AnalysisOptions analysis;
        ToolbarState state;
        state.analysis = false; // the Point cloud menu is the only one before the right end
        state.merge_blocked = blocked;
        const auto draw = [&](const Look &look, Request &r) { toolbar(look, {0.0f, 0.0f, 1280.0f, 54.0f}, camera, options, analysis, Shortcuts{}, state, r); };
        const auto click = [&](float x, float y) {
            ImGuiIO &io = ImGui::GetIO();
            io.AddMousePosEvent(x, y);
            bool asked = stage.frame(draw).merge_dialog || stage.frame(draw).merge_dialog;
            for (const bool down : {true, false})
            {
                io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
                asked = stage.frame(draw).merge_dialog || asked;
            }
            return stage.frame(draw).merge_dialog || asked;
        };
        const auto &open = ImGui::GetCurrentContext()->OpenPopupStack;
        for (float x = 10.0f; x < 1100.0f && open.empty(); x += 20.0f)
            click(x, 27.0f);
        REQUIRE_FALSE(open.empty());
        const ImGuiWindow *const menu = open.back().Window;
        REQUIRE(menu);
        const float left = menu->Pos.x, top = menu->Pos.y, bottom = top + menu->Size.y;
        for (float y = top + 4.0f; y < bottom; y += 8.0f)
        {
            if (click(left + 40.0f, y))
                return true;
            options.folded = {}; // a heading clicked on folds its group: every line stays where it was
        }
        return false;
    };
    CHECK(merge_from_menu(""));
    CHECK_FALSE(merge_from_menu("Open the two results first"));
}

TEST_CASE("toolbar: a click on a group's heading in the Point cloud menu folds it, another one unfolds it")
{
    PanelStage stage;
    Camera camera;
    ViewOptions options;
    AnalysisOptions analysis;
    ToolbarState state;
    state.analysis = false;
    const auto draw = [&](const Look &look, Request &r) { toolbar(look, {0.0f, 0.0f, 1280.0f, 54.0f}, camera, options, analysis, Shortcuts{}, state, r); };
    const auto click = [&](float x, float y) {
        ImGuiIO &io = ImGui::GetIO();
        io.AddMousePosEvent(x, y);
        stage.frame(draw);
        for (const bool down : {true, false})
        {
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
            stage.frame(draw);
        }
        stage.frame(draw);
        stage.frame(draw); // the menu's height follows
    };
    const auto &open = ImGui::GetCurrentContext()->OpenPopupStack;
    for (float x = 10.0f; x < 1100.0f && open.empty(); x += 20.0f)
        click(x, 27.0f);
    REQUIRE_FALSE(open.empty());
    const ImGuiWindow *const menu = open.back().Window;
    REQUIRE(menu);
    const float x = menu->Pos.x + 40.0f, whole = menu->Size.y, first = menu->Pos.y + ImGui::GetStyle().WindowPadding.y + 6.0f;

    // the menu lies over the row of tabs, where a press moves the window: not through the menu
    CHECK(over_open_menu(x, first));
    CHECK_FALSE(over_open_menu(menu->Pos.x - 10.0f, first));
    click(x, first);
    CHECK(options.folded == FoldedGroups{true, false, false, false});
    CHECK(menu->Size.y < whole - 50.0f); // its entries are gone
    CHECK(options.colour_mode == ViewOptions{}.colour_mode);
    CHECK_FALSE(open.empty()); // the menu stays open
    click(x, first);
    CHECK(options.folded == FoldedGroups{});
    CHECK(menu->Size.y == whole);

    // every group has a heading of its own, one below the other, and its entries go with it
    float above = first;
    for (const FoldedGroups &one : {FoldedGroups{false, true, false, false}, FoldedGroups{false, false, true, false}, FoldedGroups{false, false, false, true}})
    {
        bool found = false;
        for (float y = first; y < menu->Pos.y + whole && !found; y += 8.0f)
        {
            const ViewOptions before;
            click(x, y);
            found = options.folded == one;
            if (found)
            {
                CHECK(menu->Size.y < whole);
                CHECK(y > above);
                above = y;
            }
            options = before;
            stage.frame(draw);
            stage.frame(draw);
        }
        CHECK(found);
    }
}

TEST_CASE("toolbar: a folded group of the Point cloud menu is unfolded with the keys too")
{
    PanelStage stage;
    ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard; // as in the window
    Camera camera;
    ViewOptions options;
    options.folded = {true, true, true, true};
    AnalysisOptions analysis;
    ToolbarState state;
    state.analysis = false;
    const auto draw = [&](const Look &look, Request &r) { toolbar(look, {0.0f, 0.0f, 1280.0f, 54.0f}, camera, options, analysis, Shortcuts{}, state, r); };
    ImGuiIO &io = ImGui::GetIO();
    const auto &open = ImGui::GetCurrentContext()->OpenPopupStack;
    for (float x = 10.0f; x < 1100.0f && open.empty(); x += 20.0f)
    {
        io.AddMousePosEvent(x, 27.0f);
        stage.frame(draw);
        for (const bool down : {true, false})
        {
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
            stage.frame(draw);
        }
        stage.frame(draw);
    }
    REQUIRE_FALSE(open.empty());
    const auto press = [&](ImGuiKey key) {
        for (const bool down : {true, false})
        {
            io.AddKeyEvent(key, down);
            stage.frame(draw);
            stage.frame(draw);
        }
    };
    press(ImGuiKey_DownArrow); // the menu opens on its first heading
    press(ImGuiKey_Space);
    CHECK(options.folded == FoldedGroups{true, false, true, true});
    press(ImGuiKey_Space);
    CHECK(options.folded == FoldedGroups{true, true, true, true});
    press(ImGuiKey_UpArrow);
    press(ImGuiKey_Space);
    CHECK(options.folded == FoldedGroups{false, true, true, true});
}

TEST_CASE("merge preview: Save, Discard and a pair to look at are asked for by their buttons; no Save while it is saved")
{
    MergeState state;
    state.step = MergeState::Step::Fitted;
    state.fit.share = 0.7;
    state.ask.pairs[0].first = {3, 0, 0};
    const ViewArea area{0.0f, 86.0f, 320.0f, 700.0f};
    const auto clicked = [&](const std::function<bool(const Request &)> &wanted) {
        PanelStage stage;
        return click_for(stage, area, [&](const Look &look, Request &r) { merge_preview_panel(look, area, state, {"one", "two"}, r); }, wanted);
    };
    CHECK(clicked([](const Request &r) { return r.save_merge; }));
    CHECK(clicked([](const Request &r) { return r.discard_merge; }));
    CHECK(clicked([](const Request &r) { return r.look_at && r.look_at->x() == 3.0f; }));
    state.step = MergeState::Step::Saving;
    CHECK_FALSE(clicked([](const Request &r) { return r.save_merge; }));
    CHECK(clicked([](const Request &r) { return r.discard_merge; }));
}

namespace
{
    DownloaderView connected_view()
    {
        DownloaderView view;
        view.state.link = DownloaderState::Link::Connected;
        view.state.host = "dlidar.local";
        view.state.destination = "C:/scans";
        for (const char *name : {"cave", "forest", "unfinished"})
        {
            DownloadRow row;
            row.scan.name = name;
            row.scan.files = {{"lidar0001.laz", 5000000}};
            view.state.rows.push_back(row);
        }
        view.state.rows[2].scan.problem = "It was interrupted";
        return view;
    }
}

TEST_CASE("downloader panel: the ticks, Start, the folder button and Disconnect ask for what they say; an unfinished scan can't be ticked")
{
    PanelStage stage;
    DownloaderForm form;
    DownloaderView view = connected_view();
    const ViewArea area{0.0f, 0.0f, 900.0f, 420.0f};
    const auto draw = [&](const Look &look, Request &r) { downloader_panel(look, area, form, view, r); };
    const auto asked = [&](const std::function<bool(const DownloadRequest &)> &wanted) {
        return click_for(stage, area, draw, [&](const Request &r) { return wanted(r.downloads); }, 15.0f);
    };
    for (const std::size_t row : {std::size_t(0), std::size_t(1)})
    {
        CHECK(asked([&](const DownloadRequest &d) { return d.download && d.download->row == row && d.download->on; }));
        CHECK(asked([&](const DownloadRequest &d) { return d.process && d.process->row == row && d.process->on; }));
    }
    CHECK_FALSE(asked([](const DownloadRequest &d) { return (d.download && d.download->row == 2) || (d.process && d.process->row == 2); }));
    CHECK_FALSE(asked([](const DownloadRequest &d) { return d.start; })); // nothing ticked
    view.state.rows[0].download = view.state.rows[0].process = true;
    CHECK(asked([](const DownloadRequest &d) { return d.start; }));
    CHECK_FALSE(asked([](const DownloadRequest &d) { return d.download && d.download->row == 0; })); // locked by Process
    CHECK(asked([](const DownloadRequest &d) { return d.pick_destination; }));
    CHECK(asked([](const DownloadRequest &d) { return d.disconnect; }));
    CHECK(asked([](const DownloadRequest &d) { return d.list_again; }));
}

TEST_CASE("downloader panel: while the scans are copied only Stop can be pressed")
{
    PanelStage stage;
    DownloaderForm form;
    DownloaderView view = connected_view();
    view.state.rows[0].download = true;
    view.state.copying = DownloaderState::Copying::Goes;
    view.state.scan = "cave";
    view.state.number = view.state.of = 1;
    view.state.bytes = 1000000;
    view.state.all = 5000000;
    view.state.bytes_per_s = 2e6;
    const ViewArea area{0.0f, 0.0f, 900.0f, 420.0f};
    const auto draw = [&](const Look &look, Request &r) { downloader_panel(look, area, form, view, r); };
    CHECK(click_for(stage, area, draw, [](const Request &r) { return r.downloads.stop; }));
    CHECK_FALSE(click_for(stage, area, draw, [](const Request &r) {
        const DownloadRequest &d = r.downloads;
        return d.start || d.download || d.process || d.disconnect || d.list_again || d.pick_destination;
    }));
}

TEST_CASE("downloader panel: the login asks to connect once host, user and password are there; another key has to be accepted")
{
    PanelStage stage;
    DownloaderForm form;
    DownloaderView view;
    view.found = {{"Station one", "one.local", "PointCloudDump"}};
    const ViewArea area{0.0f, 0.0f, 1000.0f, 420.0f};
    const auto draw = [&](const Look &look, Request &r) { downloader_panel(look, area, form, view, r); };
    const auto connect = [](const Request &r) { return r.downloads.connect; };
    CHECK_FALSE(click_for(stage, area, draw, connect));
    CHECK(click_for(stage, area, draw, [](const Request &r) { return r.downloads.pick && r.downloads.pick->host == "one.local"; }));
    form.host = "one.local";
    form.user = "pi";
    form.password = "secret";
    CHECK(click_for(stage, area, draw, connect));
    form.password.clear();
    CHECK_FALSE(click_for(stage, area, draw, connect));
    view.password_stored = true;
    CHECK(click_for(stage, area, draw, connect));
    CHECK(click_for(stage, area, draw, [](const Request &r) { return r.downloads.forget_password; }));
    view.state.link = DownloaderState::Link::Lost; // a copy that connects again by itself
    view.state.copying = DownloaderState::Copying::Goes;
    CHECK_FALSE(click_for(stage, area, draw, [](const Request &r) { return r.downloads.connect || r.downloads.pick || r.downloads.forget_password; }));
    view.state.copying = DownloaderState::Copying::No;

    view.state.link = DownloaderState::Link::OtherKey;
    view.state.host = "one.local";
    view.state.key = {"ecdsa-sha2-nistp256", "SHA256:x"};
    CHECK_FALSE(click_for(stage, area, draw, connect));
    CHECK(click_for(stage, area, draw, [](const Request &r) { return r.downloads.accept_key; }));
}
