#include "panels.h"
#include "view_cube.h"

#include <array>
#include <cfloat>
#include <cstdio>
#include <optional>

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

void view_cube(const Look &look, const ViewArea &area, Camera &camera)
{
    const Theme &t = look.theme;
    const float half = px(30.0f), size = px(140.0f); // half an edge; the corner it stays in
    const ViewArea corner{area.x + area.width - size - px(8.0f), area.y + px(8.0f), size, size};
    const ImVec2 centre(corner.x + size * 0.5f, corner.y + size * 0.5f);
    const Eigen::Matrix3f rotation = camera.rotation();
    const auto place = [&](const Eigen::Vector2f &p) { return ImVec2(centre.x + half * p.x(), centre.y - half * p.y()); };

    // only a face takes the mouse: beside the cube it still turns the map
    const ImVec2 mouse = ImGui::GetMousePos();
    const std::optional<CameraView> under = ImGui::IsMousePosValid(&mouse) ? face_at({(mouse.x - centre.x) / half, (centre.y - mouse.y) / half}, rotation) : std::nullopt;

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
        // a locked z axis would hold these two views back
        if (*under == CameraView::Top || *under == CameraView::Bottom)
            camera.set_lock_z(false);
        camera.look(*under);
    }

    // the map's axes along the cube's edges, from its corner at -x, -y, -z; faint, as through the cube, where both faces
    // at the edge are turned away
    ImDrawList *const d = ImGui::GetWindowDrawList();
    const auto axis_line = [&](int axis, bool faint) {
        const Eigen::Vector3f from = -Eigen::Vector3f::Ones();
        const Eigen::Vector3f along = Eigen::Vector3f::Unit(axis);
        const ImU32 colour = faint ? (u32(t.axis[axis]) & ~IM_COL32_A_MASK) | (110u << IM_COL32_A_SHIFT) : u32(t.axis[axis]);
        d->AddLine(place(on_screen(from, rotation)), place(on_screen(from + 2.5f * along, rotation)), colour, px(2.0f));
        static const char *const names[3] = {"X", "Y", "Z"};
        const ImVec2 at = place(on_screen(from + 2.8f * along, rotation));
        const float text = px(14.0f);
        const ImVec2 extent = look.fonts.strong->CalcTextSizeA(text, FLT_MAX, 0.0f, names[axis]);
        d->AddText(look.fonts.strong, text, ImVec2(at.x - extent.x * 0.5f, at.y - extent.y * 0.5f), colour, names[axis]);
    };
    const auto axis_in_front = [&](int axis) {
        for (int other = 0; other < 3; other++)
            if (other != axis && -rotation(2, other) > 0.02f)
                return true;
        return false;
    };
    for (const CubeFace &face : cube_faces())
    {
        if (!face_visible(face, rotation))
            continue;
        const std::array<Eigen::Vector2f, 4> c = face_corners(face, rotation);
        const ImVec2 p[4] = {place(c[0]), place(c[1]), place(c[2]), place(c[3])};
        const bool active = hovered && under == face.view;
        d->AddQuadFilled(p[0], p[1], p[2], p[3], u32(active ? t.accent_soft : t.field));
        d->AddQuad(p[0], p[1], p[2], p[3], u32(t.muted), px(1.2f));

        const Eigen::Vector2f right = (c[1] - c[0]) * 0.5f, up = (c[3] - c[0]) * 0.5f; // of one half edge
        const ImVec2 middle = place(on_screen(face.normal, rotation));
        turned_text(d, look.fonts.strong, px(13.0f), middle, {right.x(), -right.y()}, {-up.x(), up.y()}, u32(active ? t.accent : t.text), face.name);
    }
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
