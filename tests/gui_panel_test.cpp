// The window's panels drawn by ImGui without a window or OpenGL, and clicked with a made-up mouse: what a button of the
// tab row (per-term-probes 10.6d) really asks for. A program of its own, as lidar_odometry_tests has no ImGui.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "panels/panels.h"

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
