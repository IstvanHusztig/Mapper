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
    case ColourMode::NormalizedReflectivity:
        title = "Reflectivity, normalized";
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

namespace
{
    // segments with round joints, not one polyline: a thick polyline's mitred joint shoots out as a spike where the line
    // turns sharply on the screen (the user, 2026-12-17: a star at some angles)
    void round_joined_line(ImDrawList *d, const std::vector<ImVec2> &line, ImU32 colour, float width)
    {
        for (std::size_t i = 1; i < line.size(); i++)
            d->AddLine(line[i - 1], line[i], colour, width);
        for (const ImVec2 &at : line)
            d->AddCircleFilled(at, 0.5f * width, colour, 8);
    }

    // a section the user marked (10.4, the user 2026-12-16): its part of the trajectory as a thicker line in the section
    // colour over a light outline, so that it reads on a cloud of the same colour; broken where a node is behind the eye
    void section_strokes(ImDrawList *d, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const Session &session,
                         const ScenePlace &p, ImU32 colour)
    {
        const std::vector<TrajectoryNode> &nodes = session.nodes();
        std::vector<ImVec2> line;
        const auto stroke = [&] {
            if (line.size() >= 2)
            {
                round_joined_line(d, line, IM_COL32(248, 246, 242, 255), px(7.0f));
                round_joined_line(d, line, colour, px(4.0f));
            }
            line.clear();
        };
        for (std::size_t n = p.first_node; n <= p.last_node && n < nodes.size(); n++)
        {
            const auto at = pixel_of(session.placement * nodes[n].position, map_to_clip, area.width, area.height);
            if (!at)
                stroke();
            else
                line.emplace_back(area.x + at->x(), area.y + at->y());
        }
        stroke();
    }
}

void place_markers(const Look &look, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const Session &session,
                   std::optional<std::size_t> selected, const PlaceMarkers &markers)
{
    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    d->PushClipRect(ImVec2(area.x, area.y), ImVec2(area.x + area.width, area.y + area.height));
    const auto u32_of = [](const std::array<float, 3> &c) {
        return IM_COL32(static_cast<int>(c[0] * 255.0f + 0.5f), static_cast<int>(c[1] * 255.0f + 0.5f), static_cast<int>(c[2] * 255.0f + 0.5f), 255);
    };
    for (const ScenePlace &p : session.places)
        if (markers.section_lines && p.end_time_s && p.located)
            section_strokes(d, area, map_to_clip, session, p, u32_of(markers.section_colour));
    for (std::size_t k = 0; k < session.places.size(); k++)
    {
        const ScenePlace &p = session.places[k];
        if (!p.located || (k < markers.hidden.size() && markers.hidden[k]))
            continue;
        const std::array<float, 3> &colour = p.end_time_s ? markers.section_colour : markers.place_colour;
        const auto at = pixel_of(session.placement * p.centre, map_to_clip, area.width, area.height);
        if (!at)
            continue;
        const bool chosen = selected == k;
        const ImVec2 centre(area.x + at->x(), area.y + at->y());
        // the ring and the number in the app setting's colour (dark red by default, the user 2026-12-16), on a light disc
        // so that a dark colour reads on any cloud; the chosen place with a ring in the accent colour around it
        const ImU32 marker = IM_COL32(static_cast<int>(colour[0] * 255.0f + 0.5f), static_cast<int>(colour[1] * 255.0f + 0.5f),
                                      static_cast<int>(colour[2] * 255.0f + 0.5f), 255);
        const float r = px(chosen ? 13.0f : 11.0f);
        d->AddCircleFilled(centre, r, IM_COL32(248, 246, 242, 235));
        d->AddCircle(centre, r, marker, 0, px(2.5f));
        if (chosen)
            d->AddCircle(centre, r + px(3.0f), u32(look.theme.accent), 0, px(2.5f));
        const std::string number = std::to_string(k + 1);
        ImFont *const font = look.fonts.strong;
        const float font_size = ImGui::GetFontSize();
        const ImVec2 size = font->CalcTextSizeA(font_size, FLT_MAX, 0.0f, number.c_str());
        d->AddText(font, font_size, ImVec2(centre.x - size.x * 0.5f, centre.y - size.y * 0.5f), marker, number.c_str());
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

namespace
{
    // a ring of this many pixels' radius lying in the surface, with its cross; drawn dark wide, then light over it
    void surface_ring(ImDrawList *d, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const SurfaceHit &hit, ImU32 light, ImU32 dark)
    {
        const Eigen::Vector3f n = hit.normal.normalized(), u = n.unitOrthogonal(), v = n.cross(u);
        const auto screen = [&](const Eigen::Vector3f &p) -> std::optional<ImVec2> {
            const auto at = pixel_of(p, map_to_clip, area.width, area.height);
            return at ? std::optional<ImVec2>(ImVec2(area.x + at->x(), area.y + at->y())) : std::nullopt;
        };
        const auto centre = screen(hit.position);
        if (!centre)
            return;
        // the radius in metres that is about 12 pixels across the surface, wherever it faces
        float pixels_per_metre = 0.0f;
        for (const Eigen::Vector3f &along : {u, v})
            if (const auto p = screen(hit.position + 0.01f * hit.distance_m * along))
                pixels_per_metre = std::max(pixels_per_metre, std::hypot(p->x - centre->x, p->y - centre->y) / (0.01f * hit.distance_m));
        if (pixels_per_metre <= 0.0f)
            return;
        const float r = px(12.0f) / pixels_per_metre;
        std::vector<ImVec2> ring;
        for (int k = 0; k <= 32; k++)
        {
            const float a = 2.0f * 3.14159265f * static_cast<float>(k) / 32.0f;
            if (const auto p = screen(hit.position + r * (std::cos(a) * u + std::sin(a) * v)))
                ring.push_back(*p);
        }
        const std::array<std::array<Eigen::Vector3f, 2>, 2> cross{{{hit.position - 1.6f * r * u, hit.position + 1.6f * r * u},
                                                                   {hit.position - 1.6f * r * v, hit.position + 1.6f * r * v}}};
        for (const auto &[colour, width] : {std::pair(dark, px(4.0f)), std::pair(light, px(1.8f))})
        {
            d->AddPolyline(ring.data(), static_cast<int>(ring.size()), colour, ImDrawFlags_None, width);
            for (const auto &line : cross)
                if (const auto a = screen(line[0]), b = screen(line[1]); a && b)
                    d->AddLine(*a, *b, colour, width);
        }
        d->AddCircleFilled(*centre, px(2.5f), dark);
    }

    void label_at(const Look &look, ImDrawList *d, ImVec2 at, const std::string &text)
    {
        const float size = ImGui::GetFontSize();
        const ImVec2 extent = look.fonts.text->CalcTextSizeA(size, FLT_MAX, 0.0f, text.c_str());
        const ImVec2 pad(px(5.0f), px(3.0f));
        d->AddRectFilled(ImVec2(at.x - pad.x, at.y - pad.y), ImVec2(at.x + extent.x + pad.x, at.y + extent.y + pad.y), (u32(look.theme.view) & 0x00FFFFFFu) | (217u << IM_COL32_A_SHIFT), px(4.0f));
        d->AddText(look.fonts.text, size, at, u32(look.theme.overlay_text), text.c_str());
    }
}

void placing_crosshair(const Look &look, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const SurfacePlacing &placing)
{
    const std::optional<Eigen::Vector2f> &cursor = placing.cursor();
    if (!placing.active() || !cursor)
        return;
    ImDrawList *const d = ImGui::GetBackgroundDrawList();
    d->PushClipRect(ImVec2(area.x, area.y), ImVec2(area.x + area.width, area.y + area.height));
    const ImVec2 at(area.x + cursor->x() + px(18.0f), area.y + cursor->y() + px(14.0f));
    const std::string what = placing.purpose() == PlacingFor::RotationPoint ? "Rotation point" : placing.purpose() == PlacingFor::MergingSpot ? "Merging spot" : "Spot";
    if (const std::optional<SurfaceHit> &hit = placing.shown())
    {
        surface_ring(d, area, map_to_clip, *hit, IM_COL32(248, 246, 242, 255), IM_COL32(30, 30, 34, 255));
        std::string text = what + " - click to place";
        if (placing.layer() > 0)
        {
            char behind[64];
            std::snprintf(behind, sizeof behind, " (surface %zu, %.1f m behind the first)", placing.layer() + 1, placing.behind_first_m());
            text += behind;
        }
        label_at(look, d, at, text + "\nTab: next surface behind, Shift+Tab: back, Esc: cancel");
    }
    else
        label_at(look, d, at, what + (placing.waiting() ? ": hold the view still" : ": no surface here") + "\nEsc: cancel");
    d->PopClipRect();
}
