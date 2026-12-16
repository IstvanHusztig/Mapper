#include "panels.h"
#include "picking.h"
#include "view_cube.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace
{
    // text centred on a point and laid along two directions of the screen: right and down of the text, 1 being its own size
    void turned_text(ImDrawList *d, ImFont *font, float size, ImVec2 centre, Eigen::Vector2f right, Eigen::Vector2f down, ImU32 colour, const char *text)
    {
        const ImVec2 extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, text);
        const ImVec2 at(centre.x - extent.x * 0.5f, centre.y - extent.y * 0.5f);
        const int first = d->VtxBuffer.Size;
        d->AddText(font, size, at, colour, text);
        for (int k = first; k < d->VtxBuffer.Size; k++)
        {
            ImVec2 &p = d->VtxBuffer[k].pos;
            const Eigen::Vector2f moved = right * (p.x - centre.x) + down * (p.y - centre.y);
            p = ImVec2(centre.x + moved.x(), centre.y + moved.y());
        }
    }
}

namespace
{
    // a, with so much of b in it
    Colour mix(const Colour &a, const Colour &b, float share)
    {
        return {a.r + (b.r - a.r) * share, a.g + (b.g - a.g) * share, a.b + (b.b - a.b) * share, 1.0f};
    }
    ImU32 with_alpha(const Colour &c, float alpha) { return u32({c.r, c.g, c.b, alpha}); }
}

void view_cube(const Look &look, const ViewArea &area, Camera &camera)
{
    const Theme &t = look.theme;
    const float half = px(30.0f), size = px(156.0f); // half an edge; the corner it stays in
    const ViewArea corner{area.x + area.width - size - px(8.0f), area.y + px(8.0f), size, size};
    const ImVec2 centre(corner.x + size * 0.5f, corner.y + size * 0.5f);
    const Eigen::Matrix3f rotation = camera.rotation();
    const auto place = [&](const Eigen::Vector2f &p) { return ImVec2(centre.x + half * p.x(), centre.y - half * p.y()); };

    // only a face or a corner takes the mouse: beside the cube it still turns the map
    const ImVec2 mouse = ImGui::GetMousePos();
    const std::optional<CubePart> under = ImGui::IsMousePosValid(&mouse) ? part_at({(mouse.x - centre.x) / half, (centre.y - mouse.y) / half}, rotation) : std::nullopt;

    ImGui::SetNextWindowPos(ImVec2(corner.x, corner.y));
    ImGui::SetNextWindowSize(ImVec2(size, size));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin("View cube", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                           ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | (under ? 0 : ImGuiWindowFlags_NoInputs));
    ImGui::PopStyleVar();
    const bool pressed = ImGui::InvisibleButton("cube", ImVec2(size, size));
    const bool hovered = ImGui::IsItemHovered();
    if (pressed && under)
    {
        // a locked z axis would hold every view but the four from the side back
        if (under->direction.z() != 0.0f)
            camera.set_lock_z(false);
        if (under->view)
            camera.look(*under->view);
        else
            camera.look_from(under->direction);
    }

    // the map's axes along the cube's edges, from its cut corner at -x, -y, -z; faint, as through the cube, where both faces
    // at the edge are turned away
    ImDrawList *const d = ImGui::GetWindowDrawList();
    const auto axis_line = [&](int axis, bool faint) {
        const Eigen::Vector3f corner = -Eigen::Vector3f::Ones();
        const Eigen::Vector3f along = Eigen::Vector3f::Unit(axis);
        const ImU32 colour = with_alpha(t.axis[axis], faint ? 0.4f : 1.0f);
        d->AddLine(place(on_screen(corner + corner_cut * along, rotation)), place(on_screen(corner + 2.5f * along, rotation)), colour, px(2.0f));
        static const char *const names[3] = {"X", "Y", "Z"};
        const ImVec2 at = place(on_screen(corner + 2.8f * along, rotation));
        const float text = px(12.0f);
        const ImVec2 extent = look.fonts.strong->CalcTextSizeA(text, FLT_MAX, 0.0f, names[axis]);
        // darker than the line, for the white letter
        d->AddCircleFilled(at, px(8.0f), with_alpha(mix(t.axis[axis], {0.0f, 0.0f, 0.0f}, 0.45f), faint ? 0.4f : 1.0f));
        d->AddText(look.fonts.strong, text, ImVec2(at.x - extent.x * 0.5f, at.y - extent.y * 0.5f), with_alpha(t.on_button, faint ? 0.6f : 1.0f), names[axis]);
    };
    const auto axis_in_front = [&](int axis) {
        for (int other = 0; other < 3; other++)
            if (other != axis && -rotation(2, other) > 0.02f)
                return true;
        return false;
    };
    // a soft disc behind it, so that it stands out from the map's points
    d->AddCircleFilled(centre, half * (cube_radius + 0.35f), with_alpha(t.chrome, hovered ? 0.75f : 0.5f), 48);
    // a tile, lit from the upper left; the gaps between the tiles are its outline
    const auto draw_part = [&](const auto &outline, const Eigen::Vector3f &direction, bool active) {
        ImVec2 p[8];
        const int n = static_cast<int>(outline.size());
        for (int k = 0; k < n; k++)
            p[k] = place(outline[k]);
        const float light = std::max((rotation * direction.normalized()).dot(Eigen::Vector3f(-0.35f, 0.8f, 0.5f).normalized()), 0.0f);
        const Colour lit = mix(t.field, t.muted, 0.08f + 0.42f * light);
        d->AddConvexPolyFilled(p, n, u32(active ? mix(lit, t.accent, 0.55f) : lit));
        d->AddPolyline(p, n, u32(t.chrome), ImDrawFlags_Closed, px(2.0f));
    };
    for (const CubeFace &face : cube_faces())
    {
        if (!face_visible(face, rotation))
            continue;
        const bool active = hovered && under && under->direction == face.normal;
        draw_part(face_outline(face, rotation), face.normal, active);

        const Eigen::Vector2f right = on_screen(face.right(), rotation), up = on_screen(face.up, rotation); // of one half edge
        const ImVec2 middle = place(on_screen(face.normal, rotation));
        turned_text(d, look.fonts.strong, px(13.0f), middle, {right.x(), -right.y()}, {-up.x(), up.y()}, u32(t.text), face.name);
    }
    for (const Eigen::Vector3f &corner : cube_corners())
        if (corner_visible(corner, rotation))
            draw_part(corner_outline(corner, rotation), corner, hovered && under && under->direction == corner);
    for (int axis = 0; axis < 3; axis++)
        axis_line(axis, !axis_in_front(axis));
    ImGui::End();
}

void scale_bar(const Look &look, const ViewArea &area, const Camera &camera)
{
    const float metres_per_pixel = camera.metres_per_pixel(area.width);
    const float length_m = nice_length(px(160.0f) * metres_per_pixel);
    const float length_px = length_m / metres_per_pixel;
    char text[32];
    if (length_m >= 1000.0f)
        snprintf(text, sizeof(text), "%.0f km", length_m / 1000.0f);
    else if (length_m >= 1.0f)
        snprintf(text, sizeof(text), "%.0f m", length_m);
    else
        snprintf(text, sizeof(text), "%.0f cm", length_m * 100.0f);

    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    const float left = area.x + px(16.0f), bottom = area.y + area.height - px(16.0f), tick = px(6.0f);
    const ImVec2 bar[] = {ImVec2(left, bottom - tick), ImVec2(left, bottom), ImVec2(left + length_px, bottom), ImVec2(left + length_px, bottom - tick)};
    d->AddPolyline(bar, 4, u32(look.theme.overlay_text), 0, px(1.5f));
    d->AddText(ImVec2(left, bottom - tick - ImGui::GetFontSize() - px(4.0f)), u32(look.theme.overlay_text), text);
}

namespace
{
    constexpr float overlay_text_size = 13.0f, overlay_pad = 10.0f, overlay_margin = 16.0f, legend_width = 240.0f;

    // behind a text over the map
    void overlay_box(const Look &look, ImVec2 at, float width, float height)
    {
        const float pad = px(overlay_pad);
        ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(at.x - pad, at.y - pad), ImVec2(at.x + width + pad, at.y + height + pad), with_alpha(look.theme.chrome, 0.9f), px(8.0f));
    }
    // where a legend's content begins
    ImVec2 legend_corner(const ViewArea &area, float bottom, float height)
    {
        return ImVec2(area.x + area.width - px(legend_width + overlay_pad + overlay_margin), bottom - height - px(overlay_pad));
    }
}

float colour_legend(const Look &look, const ViewArea &area, float bottom, ColourMode mode, const ValueRange &range)
{
    char low[32], high[32];
    const char *title = "Height [m]";
    const auto number = [&](const char *format) {
        snprintf(low, sizeof(low), format, range.low);
        snprintf(high, sizeof(high), format, range.high);
    };
    switch (mode)
    {
    case ColourMode::Height:
        number("%.1f");
        break;
    case ColourMode::X:
        title = "X [m]";
        number("%.1f");
        break;
    case ColourMode::Y:
        title = "Y [m]";
        number("%.1f");
        break;
    case ColourMode::Distance:
        title = "Distance from the sensor [m]";
        number("%.1f");
        break;
    case ColourMode::Reflectivity:
        title = "Reflectivity, as recorded";
        number("%.0f");
        break;
    case ColourMode::Time:
        title = "Recording time [min:s]";
        snprintf(low, sizeof(low), "%s", clock_text(range.low).c_str());
        snprintf(high, sizeof(high), "%s", clock_text(range.high).c_str());
        break;
    }

    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    const float size = px(overlay_text_size), width = px(legend_width), bar = px(8.0f), height = 2.0f * size + bar + px(10.0f);
    ImFont *const font = look.fonts.text;
    const ImVec2 at = legend_corner(area, bottom, height);
    overlay_box(look, at, width, height);
    const ImU32 text = u32(look.theme.overlay_text);
    d->AddText(font, size, at, text, title);
    const float top = at.y + size + px(5.0f);
    constexpr int steps = 64;
    for (int k = 0; k < steps; k++)
    {
        const float from = std::floor(width * static_cast<float>(k) / steps), to = std::floor(width * static_cast<float>(k + 1) / steps);
        d->AddRectFilled(ImVec2(at.x + from, top), ImVec2(at.x + to, top + bar), u32(ramp_colour(mode, (static_cast<float>(k) + 0.5f) / steps)));
    }
    const float below = top + bar + px(3.0f);
    d->AddText(font, size, ImVec2(at.x, below), text, low);
    d->AddText(font, size, ImVec2(at.x + width - font->CalcTextSizeA(size, FLT_MAX, 0.0f, high).x, below), text, high);
    return at.y - px(overlay_pad);
}

Colour window_colour(const Theme &t, WindowState state)
{
    switch (state)
    {
    case WindowState::Good: return t.window_good;
    case WindowState::Warning: return t.window_warning;
    case WindowState::Bad: return t.window_bad;
    case WindowState::NotJudged: break;
    }
    return t.muted;
}

float window_legend(const Look &look, const ViewArea &area, float bottom, const Session &session)
{
    struct Row
    {
        WindowState state;
        const char *name;
        int windows = 0;
    };
    std::vector<Row> rows = {{WindowState::Good, "No flag"}, {WindowState::Warning, "Flag, or LiDAR lost the travel"}, {WindowState::Bad, "Bent severely"}, {WindowState::NotJudged, "Not judged"}};
    for (const SessionWindow &window : session.windows)
        for (Row &row : rows)
            if (row.state == window_state(window))
                row.windows++;
    const bool judged = !session.windows.empty(); // once the run has ended
    if (!judged)
        rows = {{WindowState::NotJudged, "Not judged before the run's end"}};
    else if (rows.back().windows == 0)
        rows.pop_back();

    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    ImFont *const font = look.fonts.text;
    const float size = px(overlay_text_size), line = size + px(6.0f), width = px(legend_width), height = line * static_cast<float>(rows.size()) + size;
    const ImVec2 at = legend_corner(area, bottom, height);
    overlay_box(look, at, width, height);
    const ImU32 text = u32(look.theme.overlay_text);
    d->AddText(font, size, at, text, judged ? "Trajectory, windows" : "Trajectory, by window");
    float y = at.y;
    for (const Row &row : rows)
    {
        y += line;
        d->AddCircleFilled(ImVec2(at.x + px(5.0f), y + size * 0.5f), px(5.0f), u32(window_colour(look.theme, row.state)));
        d->AddText(font, size, ImVec2(at.x + px(18.0f), y), text, row.name);
        if (judged)
        {
            const std::string count = std::to_string(row.windows);
            d->AddText(font, size, ImVec2(at.x + width - font->CalcTextSizeA(size, FLT_MAX, 0.0f, count.c_str()).x, y), text, count.c_str());
        }
    }
    return at.y - px(overlay_pad);
}

void node_marker(const Look &look, const ViewArea &area, const Eigen::Vector2f &at)
{
    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    const ImVec2 centre(area.x + at.x(), area.y + at.y());
    d->PushClipRect(ImVec2(area.x, area.y), ImVec2(area.x + area.width, area.y + area.height));
    d->AddCircle(centre, px(9.0f), u32(look.theme.view), 0, px(5.0f));
    d->AddCircle(centre, px(9.0f), u32(look.theme.overlay_text), 0, px(2.0f));
    d->PopClipRect();
}

void place_markers(const Look &look, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const Session &session,
                   std::optional<std::size_t> selected)
{
    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    d->PushClipRect(ImVec2(area.x, area.y), ImVec2(area.x + area.width, area.y + area.height));
    for (std::size_t k = 0; k < session.places.size(); k++)
    {
        const ScenePlace &p = session.places[k];
        if (!p.located)
            continue;
        const auto at = pixel_of(session.placement * p.centre, map_to_clip, area.width, area.height);
        if (!at)
            continue;
        const bool chosen = selected == k;
        const ImVec2 centre(area.x + at->x(), area.y + at->y());
        const float r = px(chosen ? 13.0f : 10.0f);
        d->AddCircle(centre, r, u32(look.theme.view), 0, px(5.0f));
        d->AddCircle(centre, r, u32(chosen ? look.theme.accent : look.theme.warning), 0, px(chosen ? 3.0f : 2.0f));
        const std::string number = std::to_string(k + 1);
        const ImVec2 size = ImGui::CalcTextSize(number.c_str());
        d->AddText(ImVec2(centre.x - size.x * 0.5f, centre.y - size.y * 0.5f), u32(look.theme.overlay_text), number.c_str());
    }
    d->PopClipRect();
}

void node_card(const Look &look, const ViewArea &area, const NodeFacts &facts)
{
    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    const float size = px(overlay_text_size), line = size + px(6.0f), width = px(legend_width);
    const ImVec2 at(area.x + px(overlay_pad + overlay_margin), area.y + px(overlay_pad + overlay_margin));
    overlay_box(look, at, width, line * static_cast<float>(facts.readings.size()) + size);
    float y = at.y;
    const auto row = [&](ImFont *font, const std::string &name, const std::string &value) {
        const ImU32 text = u32(look.theme.overlay_text);
        d->AddText(font, size, ImVec2(at.x, y), text, name.c_str());
        d->AddText(font, size, ImVec2(at.x + width - font->CalcTextSizeA(size, FLT_MAX, 0.0f, value.c_str()).x, y), text, value.c_str());
        y += line;
    };
    row(look.fonts.strong, facts.window, facts.time);
    for (const auto &[name, value] : facts.readings)
        row(look.fonts.text, name, value);
}

void scroll_hint()
{
    const ImVec2 mouse = ImGui::GetMousePos();
    ImGui::SetNextWindowPos(ImVec2(mouse.x + px(20.0f), mouse.y - px(40.0f)));
    ImGui::SetTooltip("Tip: hold Shift to scroll faster");
}

void loading_overlay(const Look &look, const ViewArea &view, const GuiViewModel::LoadingProgress &loading)
{
    const float width = std::min(px(420.0f), view.width - px(40.0f));
    ImGui::SetNextWindowPos(ImVec2(view.x + (view.width - width) * 0.5f, view.y + px(24.0f)));
    ImGui::SetNextWindowSize(ImVec2(width, 0.0f));
    ImGui::SetNextWindowBgAlpha(0.85f);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                   ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoInputs;
    if (ImGui::Begin("##loading", nullptr, flags))
    {
        char line[200];
        std::snprintf(line, sizeof(line), "Opening %s, %d s", std::filesystem::path(loading.folder).filename().string().c_str(),
                      static_cast<int>(loading.elapsed_s));
        ImGui::TextUnformatted(line);
        if (loading.counting_chunks)
            std::snprintf(line, sizeof(line), "%s: %zu of %zu", loading.step.c_str(), loading.chunks_done, loading.chunks);
        else
            std::snprintf(line, sizeof(line), "%s", loading.step.c_str());
        const float share = loading.counting_chunks && loading.chunks ? static_cast<float>(loading.chunks_done) / static_cast<float>(loading.chunks)
                                                                     : -1.0f * static_cast<float>(ImGui::GetTime());
        ImGui::ProgressBar(share, ImVec2(-1.0f, 0.0f), line);
        small_text(look.fonts, look.theme.muted, "A large result takes minutes the first time; its overview is saved for the next opening.");
    }
    ImGui::End();
}

void rotation_center_dialog(Camera &camera, bool open)
{
    static Eigen::Vector3f center = Eigen::Vector3f::Zero(); // as it is edited
    if (open)
    {
        center = camera.pose().rotation_center;
        ImGui::OpenPopup("Center of rotation");
    }
    if (!ImGui::BeginPopupModal("Center of rotation", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;

    ImGui::TextUnformatted("Select new center of rotation [m]:");
    ImGui::PushItemWidth(px(120.0f));
    ImGui::InputFloat("X", &center.x(), 0.0f, 0.0f, "%.3f");
    tooltip("Longitudinal (forward/backward)");
    ImGui::SameLine();
    ImGui::InputFloat("Y", &center.y(), 0.0f, 0.0f, "%.3f");
    tooltip("Lateral (left/right)");
    ImGui::SameLine();
    ImGui::InputFloat("Z", &center.z(), 0.0f, 0.0f, "%.3f");
    tooltip("Vertical (up/down)");
    ImGui::PopItemWidth();
    ImGui::Separator();
    if (ImGui::Button("Set"))
    {
        camera.set_rotation_center(center);
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel"))
        ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}
