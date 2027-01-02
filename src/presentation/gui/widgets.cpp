#include "widgets.h"

#include <imgui_internal.h> // ImGui::RenderTextEllipsis

// the fonts as compressed arrays (3rdparty/fonts, made with ImGui's binary_to_compressed_c)
#include <fonts/inter_regular.inl>
#include <fonts/inter_semibold.inl>
#include <fonts/jetbrains_mono_regular.inl>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <utility>

namespace fs = std::filesystem;

Fonts load_fonts()
{
    const auto add = [](const unsigned char *data, unsigned int size) { return ImGui::GetIO().Fonts->AddFontFromMemoryCompressedTTF(data, static_cast<int>(size)); };
    Fonts fonts;
    fonts.text = add(inter_regular_compressed_data, inter_regular_compressed_size); // the first one is ImGui's default
    fonts.strong = add(inter_semibold_compressed_data, inter_semibold_compressed_size);
    fonts.mono = add(jetbrains_mono_regular_compressed_data, jetbrains_mono_regular_compressed_size);
    return fonts;
}

void apply_style(const Theme &t, float scale)
{
    ImGuiStyle style;
    style.WindowPadding = ImVec2(16.0f, 14.0f);
    style.WindowRounding = 0.0f;
    style.WindowBorderSize = 0.0f;
    style.FramePadding = ImVec2(12.0f, 6.0f);
    style.FrameRounding = 6.0f;
    style.FrameBorderSize = 1.0f;
    style.PopupRounding = 8.0f;
    style.PopupBorderSize = 1.0f;
    style.ItemSpacing = ImVec2(6.0f, 8.0f);
    style.ScrollbarSize = 10.0f;
    style.GrabRounding = 6.0f;
    style.ScaleAllSizes(scale);
    style.FontSizeBase = text_size;
    style.FontScaleDpi = scale;

    ImVec4 *const c = style.Colors;
    const ImVec4 none(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_Text] = vec4(t.text);
    c[ImGuiCol_TextDisabled] = vec4(t.muted);
    c[ImGuiCol_WindowBg] = vec4(t.panel);
    c[ImGuiCol_ChildBg] = none;
    c[ImGuiCol_PopupBg] = vec4(t.panel);
    c[ImGuiCol_Border] = vec4(t.border);
    c[ImGuiCol_BorderShadow] = none;
    c[ImGuiCol_FrameBg] = vec4(t.field);
    c[ImGuiCol_FrameBgHovered] = vec4(t.border);
    c[ImGuiCol_FrameBgActive] = vec4(t.border);
    c[ImGuiCol_TitleBg] = c[ImGuiCol_TitleBgActive] = c[ImGuiCol_TitleBgCollapsed] = vec4(t.chrome);
    c[ImGuiCol_ScrollbarBg] = none;
    c[ImGuiCol_ScrollbarGrab] = vec4(t.border);
    c[ImGuiCol_ScrollbarGrabHovered] = c[ImGuiCol_ScrollbarGrabActive] = vec4(t.muted);
    c[ImGuiCol_CheckMark] = vec4(t.accent);
    c[ImGuiCol_SliderGrab] = c[ImGuiCol_SliderGrabActive] = vec4(t.accent);
    c[ImGuiCol_Button] = vec4(t.field);
    c[ImGuiCol_ButtonHovered] = vec4(t.border);
    c[ImGuiCol_ButtonActive] = vec4(t.border);
    c[ImGuiCol_Header] = c[ImGuiCol_HeaderHovered] = c[ImGuiCol_HeaderActive] = vec4(t.border);
    c[ImGuiCol_Separator] = c[ImGuiCol_SeparatorHovered] = c[ImGuiCol_SeparatorActive] = vec4(t.border);
    c[ImGuiCol_TableHeaderBg] = vec4(t.field);
    c[ImGuiCol_PlotHistogram] = vec4(t.accent);
    c[ImGuiCol_TextLink] = vec4(t.accent);
    c[ImGuiCol_TextSelectedBg] = vec4(t.accent_soft);
    c[ImGuiCol_NavCursor] = vec4(t.accent);
    ImGui::GetStyle() = style;
}

ImVec4 vec4(const Colour &c) { return ImVec4(c.r, c.g, c.b, c.a); }
ImU32 u32(const Colour &c) { return ImGui::ColorConvertFloat4ToU32(vec4(c)); }
float px(float design_pixels) { return design_pixels * ImGui::GetStyle().FontScaleDpi; }

namespace
{
    // every byte sequence a well-formed UTF-8 character (plain ASCII is)
    bool valid_utf8(const std::string &text)
    {
        for (std::size_t i = 0; i < text.size();)
        {
            const unsigned char c = static_cast<unsigned char>(text[i]);
            const std::size_t n = c < 0x80 ? 1 : (c >> 5) == 0x6 ? 2 : (c >> 4) == 0xE ? 3 : (c >> 3) == 0x1E ? 4 : 0;
            if (n == 0 || i + n > text.size())
                return false;
            for (std::size_t k = 1; k < n; k++)
                if ((static_cast<unsigned char>(text[i + k]) >> 6) != 0x2)
                    return false;
            i += n;
        }
        return true;
    }
}

std::string utf8(const std::string &text)
{
    // a path is UTF-8 (the programs' code page, src/presentation/utf8.manifest): as it is
    if (valid_utf8(text))
        return text;
    try
    {
        const std::u8string s = fs::path(text).u8string();
        return std::string(s.begin(), s.end());
    }
    catch (const std::exception &)
    {
        return text;
    }
}

std::string short_name(const std::string &path)
{
    const fs::path p(path);
    return p.has_filename() && p.has_parent_path() ? p.filename().string() : path;
}

namespace
{
    // an almond of two arcs, the pupil inside; shut: a slash across it (10.4d)
    void draw_eye(ImDrawList *d, ImVec2 at, float u, float thick, ImU32 colour, bool shut)
    {
        const auto p = [&](float x, float y) { return ImVec2(at.x + x * u, at.y + y * u); };
        d->PathArcTo(p(12, 20), 11.0f * u, -2.36f, -0.785f);
        d->PathStroke(colour, 0, thick);
        d->PathArcTo(p(12, 4), 11.0f * u, 0.785f, 2.36f);
        d->PathStroke(colour, 0, thick);
        if (shut)
            d->AddLine(p(4, 20), p(20, 4), colour, thick);
        else
            d->AddCircleFilled(p(12, 12), 2.6f * u, colour);
    }
    // the places list's icons: go to, delete, show or hide (10.3b, 10.4d)
    bool is_place_icon(Icon icon)
    {
        return icon == Icon::Target || icon == Icon::Trash || icon == Icon::Eye || icon == Icon::EyeShut || icon == Icon::Export;
    }
    void draw_place_icon(ImDrawList *d, Icon icon, ImVec2 at, float u, float thick, ImU32 colour)
    {
        const auto p = [&](float x, float y) { return ImVec2(at.x + x * u, at.y + y * u); };
        switch (icon)
        {
        case Icon::Eye:
        case Icon::EyeShut:
            draw_eye(d, at, u, thick, colour, icon == Icon::EyeShut);
            break;
        case Icon::Target:
            d->AddCircle(p(12, 12), 6.5f * u, colour, 0, thick);
            d->AddCircleFilled(p(12, 12), 1.8f * u, colour);
            for (const auto &[a, b] : {std::pair{p(12, 2), p(12, 6)}, std::pair{p(12, 18), p(12, 22)}, std::pair{p(2, 12), p(6, 12)}, std::pair{p(18, 12), p(22, 12)}})
                d->AddLine(a, b, colour, thick);
            break;
        case Icon::Export:
        {
            d->AddLine(p(12, 4), p(12, 15), colour, thick);
            const ImVec2 head[] = {p(7.5f, 8.5f), p(12, 4), p(16.5f, 8.5f)};
            d->AddPolyline(head, 3, colour, 0, thick);
            const ImVec2 tray[] = {p(4, 14), p(4, 20), p(20, 20), p(20, 14)};
            d->AddPolyline(tray, 4, colour, 0, thick);
            break;
        }
        case Icon::Trash:
        {
            d->AddLine(p(4, 6.5f), p(20, 6.5f), colour, thick);
            const ImVec2 handle[] = {p(9, 6.5f), p(9.5f, 3.5f), p(14.5f, 3.5f), p(15, 6.5f)};
            d->AddPolyline(handle, 4, colour, 0, thick);
            const ImVec2 bin[] = {p(6, 6.5f), p(7.2f, 20.5f), p(16.8f, 20.5f), p(18, 6.5f)};
            d->AddPolyline(bin, 4, colour, 0, thick);
            d->AddLine(p(10, 10), p(10.3f, 17), colour, thick);
            d->AddLine(p(14, 10), p(13.7f, 17), colour, thick);
            break;
        }
        default:
            break;
        }
    }
}

void draw_icon(Icon icon, ImVec2 at, float size, ImU32 colour)
{
    ImDrawList *const d = ImGui::GetWindowDrawList();
    const float u = size / 24.0f, thick = std::max(1.0f, 2.0f * u);
    const auto p = [&](float x, float y) { return ImVec2(at.x + x * u, at.y + y * u); };
    if (is_place_icon(icon))
        return draw_place_icon(d, icon, at, u, thick, colour);
    switch (icon)
    {
    case Icon::None:
        break;
    case Icon::Play:
        d->AddTriangleFilled(p(7, 4.5f), p(19, 12), p(7, 19.5f), colour);
        break;
    case Icon::Pause:
        d->AddRectFilled(p(7, 5), p(10.5f, 19), colour);
        d->AddRectFilled(p(13.5f, 5), p(17, 19), colour);
        break;
    case Icon::Folder:
    {
        const ImVec2 outline[] = {p(3, 5), p(9, 5), p(11, 7), p(21, 7), p(21, 19), p(3, 19)};
        d->AddPolyline(outline, 6, colour, ImDrawFlags_Closed, thick);
        break;
    }
    case Icon::File:
    {
        const ImVec2 outline[] = {p(5, 3), p(14, 3), p(19, 8), p(19, 21), p(5, 21)};
        d->AddPolyline(outline, 5, colour, ImDrawFlags_Closed, thick);
        const ImVec2 corner[] = {p(14, 3), p(14, 8), p(19, 8)};
        d->AddPolyline(corner, 3, colour, 0, thick);
        break;
    }
    case Icon::Pencil:
    {
        const ImVec2 outline[] = {p(4, 20), p(5, 15.5f), p(15.5f, 5), p(19, 8.5f), p(8.5f, 19)};
        d->AddPolyline(outline, 5, colour, ImDrawFlags_Closed, thick);
        d->AddLine(p(12.5f, 8), p(16, 11.5f), colour, thick);
        break;
    }
    case Icon::Sun:
        d->AddCircle(p(12, 12), 4.0f * u, colour, 0, thick);
        for (int k = 0; k < 8; k++)
        {
            const float x = std::cos(k * 0.785398f), y = std::sin(k * 0.785398f);
            d->AddLine(p(12 + 7.5f * x, 12 + 7.5f * y), p(12 + 10.5f * x, 12 + 10.5f * y), colour, thick);
        }
        break;
    case Icon::Moon:
        // a large arc and, back along it, a smaller one
        d->PathArcTo(p(12, 12), 9.0f * u, 0.1f, 4.6f);
        d->PathArcTo(p(16, 8), 7.2f * u, 3.6f, 1.1f);
        d->PathStroke(colour, ImDrawFlags_Closed, thick);
        break;
    case Icon::Menu:
        for (const float y : {6.0f, 12.0f, 18.0f})
            d->AddLine(p(4, y), p(20, y), colour, thick);
        break;
    default:
        break;
    }
}

void heading(const Theme &t, const Fonts &fonts, const char *text)
{
    ImGui::PushFont(fonts.strong, small_text_size - 1.0f);
    ImGui::TextColored(vec4(t.muted), "%s", text);
    ImGui::PopFont();
}

bool over_open_menu(float x, float y)
{
    for (const ImGuiPopupData &popup : ImGui::GetCurrentContext()->OpenPopupStack)
        if (popup.Window && popup.Window->WasActive && popup.Window->Rect().Contains(ImVec2(x, y)))
            return true;
    return false;
}

bool group_heading(const Theme &t, const Fonts &fonts, const char *text, bool &folded, const char *note)
{
    ImGui::PushFont(fonts.strong, small_text_size - 1.0f);
    const float arrow = ImGui::GetFontSize() * 0.6f, gap = px(6.0f), height = ImGui::GetFontSize() + px(8.0f);
    const float text_width = ImGui::CalcTextSize(text).x, width = arrow + text_width + ImGui::CalcTextSize(note).x + 2.0f * gap;
    const ImVec2 at = ImGui::GetCursorScreenPos();
    if (ImGui::InvisibleButton(text, ImVec2(std::max(px(220.0f), width), height), ImGuiButtonFlags_EnableNav)) // as wide as the menu's sliders
        folded = !folded;
    const ImU32 colour = u32(ImGui::IsItemHovered() ? t.text : t.muted);
    ImDrawList &draw = *ImGui::GetWindowDrawList();
    const float y = at.y + px(4.0f), middle = at.y + height * 0.5f, x = at.x;
    if (folded)
        draw.AddTriangleFilled(ImVec2(x, middle - arrow * 0.5f), ImVec2(x + arrow * 0.6f, middle), ImVec2(x, middle + arrow * 0.5f), colour);
    else
        draw.AddTriangleFilled(ImVec2(x, middle - arrow * 0.3f), ImVec2(x + arrow, middle - arrow * 0.3f), ImVec2(x + arrow * 0.5f, middle + arrow * 0.3f), colour);
    draw.AddText(ImVec2(x + arrow + gap, y), colour, text);
    if (folded)
        draw.AddText(ImVec2(x + arrow + text_width + 2.0f * gap, y), u32(t.text), note);
    ImGui::PopFont();
    return !folded;
}

void small_text(const Fonts &fonts, const Colour &colour, const std::string &text)
{
    ImGui::PushFont(fonts.text, small_text_size);
    ImGui::PushStyleColor(ImGuiCol_Text, vec4(colour));
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(text.c_str());
    ImGui::PopTextWrapPos();
    ImGui::PopStyleColor();
    ImGui::PopFont();
}

namespace
{
    // a ring with an i, a triangle with a !, a ring with an x
    void draw_note_sign(Note kind, ImVec2 at, float size, ImU32 colour)
    {
        ImDrawList *const d = ImGui::GetWindowDrawList();
        const float u = size / 24.0f, thick = std::max(1.0f, 2.2f * u);
        const auto p = [&](float x, float y) { return ImVec2(at.x + x * u, at.y + y * u); };
        switch (kind)
        {
        case Note::Info:
            d->AddCircle(p(12, 12), 10.0f * u, colour, 0, thick);
            d->AddCircleFilled(p(12, 7.5f), 1.6f * u, colour);
            d->AddLine(p(12, 11), p(12, 17.5f), colour, thick);
            break;
        case Note::Warning:
            d->AddTriangle(p(12, 2.5f), p(22.5f, 21), p(1.5f, 21), colour, thick);
            d->AddLine(p(12, 9), p(12, 14.5f), colour, thick);
            d->AddCircleFilled(p(12, 17.8f), 1.5f * u, colour);
            break;
        case Note::Error:
            d->AddCircle(p(12, 12), 10.0f * u, colour, 0, thick);
            d->AddLine(p(8, 8), p(16, 16), colour, thick);
            d->AddLine(p(16, 8), p(8, 16), colour, thick);
            break;
        }
    }
}

void note(const Theme &theme, const Fonts &fonts, Note kind, const std::string &text)
{
    const Colour &colour = kind == Note::Error ? theme.error : kind == Note::Warning ? theme.warning : theme.info;
    const float side = px(small_text_size);
    draw_note_sign(kind, ImGui::GetCursorScreenPos(), side, u32(colour));
    ImGui::Dummy(ImVec2(side, side));
    ImGui::SameLine(0.0f, px(6.0f));
    small_text(fonts, colour, text);
}

void progress_bar(float share, const char *text)
{
    if (share >= 0.0f)
    {
        ImGui::ProgressBar(share, ImVec2(-1.0f, 0.0f), text);
        return;
    }
    // half-second steps: a frame is asked for every 0.5 s while a result opens (app.cpp), so each one shows the other state
    const bool bright = static_cast<long long>(std::floor(ImGui::GetTime() / 0.5)) % 2 == 0;
    ImVec4 fill = ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram);
    fill.w *= bright ? 1.0f : 0.35f;
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, fill);
    ImGui::ProgressBar(1.0f, ImVec2(-1.0f, 0.0f), text);
    ImGui::PopStyleColor();
}

bool icon_only_button(const Theme &t, const char *id, Icon icon, bool danger)
{
    const float side = ImGui::GetFrameHeight();
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const bool pressed = ImGui::InvisibleButton(id, ImVec2(side, side));
    const bool hovered = ImGui::IsItemHovered();
    ImDrawList *const d = ImGui::GetWindowDrawList();
    if (hovered)
        d->AddRectFilled(at, ImVec2(at.x + side, at.y + side), ImGui::GetColorU32(ImGuiCol_ButtonHovered), ImGui::GetStyle().FrameRounding);
    const float size = ImGui::GetFontSize();
    draw_icon(icon, ImVec2(at.x + (side - size) * 0.5f, at.y + (side - size) * 0.5f), size,
              u32(hovered ? (danger ? t.error : t.text) : t.muted));
    return pressed;
}

namespace
{
    bool one_line_field(const char *id, std::string &text, float width, ImGuiInputTextFlags flags)
    {
        const auto resize = [](ImGuiInputTextCallbackData *data) {
            if (data->EventFlag == ImGuiInputTextFlags_CallbackResize)
            {
                auto *string = static_cast<std::string *>(data->UserData);
                string->resize(static_cast<std::size_t>(data->BufTextLen));
                data->Buf = string->data();
            }
            return 0;
        };
        ImGui::SetNextItemWidth(width > 0.0f ? width : -FLT_MIN);
        return ImGui::InputText(id, text.data(), text.capacity() + 1, flags | ImGuiInputTextFlags_CallbackResize, resize, &text);
    }
}

bool text_field(const char *id, std::string &text, float width)
{
    return one_line_field(id, text, width, 0);
}

bool password_field(const char *id, std::string &text, float width)
{
    return one_line_field(id, text, width, ImGuiInputTextFlags_Password | ImGuiInputTextFlags_EnterReturnsTrue);
}

bool text_field_multiline(const char *id, std::string &text, ImVec2 size)
{
    // ImGui edits a char buffer: the string grows when the text does
    const auto resize = [](ImGuiInputTextCallbackData *data) {
        if (data->EventFlag == ImGuiInputTextFlags_CallbackResize)
        {
            auto *string = static_cast<std::string *>(data->UserData);
            string->resize(static_cast<std::size_t>(data->BufTextLen));
            data->Buf = string->data();
        }
        return 0;
    };
    return ImGui::InputTextMultiline(id, text.data(), text.capacity() + 1, size,
                                     ImGuiInputTextFlags_WordWrap | ImGuiInputTextFlags_CallbackResize, resize, &text);
}

bool icon_button(const Theme &t, const char *label, Icon icon, float width, bool primary, bool enabled)
{
    const bool filled = primary && enabled;
    if (!enabled)
        ImGui::BeginDisabled();
    const float icon_size = icon == Icon::None ? 0.0f : ImGui::GetFontSize();
    const float gap = icon == Icon::None ? 0.0f : px(8.0f);
    const ImVec2 text = ImGui::CalcTextSize(label, nullptr, true);
    const float height = primary ? px(40.0f) : px(34.0f);
    if (width == 0.0f)
        width = text.x + icon_size + gap + 2.0f * ImGui::GetStyle().FramePadding.x;

    const ImVec2 at = ImGui::GetCursorScreenPos();
    if (filled)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, vec4(t.button));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, vec4(t.button_hovered));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, vec4(t.button_pressed));
        ImGui::PushStyleColor(ImGuiCol_Border, vec4(t.button));
    }
    ImGui::PushID(label);
    const bool pressed = ImGui::Button("##button", ImVec2(width, height));
    ImGui::PopID();
    if (filled)
        ImGui::PopStyleColor(4);

    const ImU32 colour = ImGui::GetColorU32(vec4(filled ? t.on_button : t.text)); // paler when disabled
    const float x = at.x + (ImGui::GetItemRectSize().x - text.x - icon_size - gap) * 0.5f;
    draw_icon(icon, ImVec2(x, at.y + (height - icon_size) * 0.5f), icon_size, colour);
    ImGui::GetWindowDrawList()->AddText(ImVec2(x + icon_size + gap, at.y + (height - text.y) * 0.5f), colour, label);
    if (!enabled)
        ImGui::EndDisabled();
    return pressed;
}

bool toggle_button(const Theme &t, const char *label, bool on)
{
    if (on)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, vec4(t.accent_soft));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, vec4(t.accent_soft));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, vec4(t.accent_soft));
        ImGui::PushStyleColor(ImGuiCol_Border, vec4(t.accent));
        ImGui::PushStyleColor(ImGuiCol_Text, vec4(t.text));
    }
    const bool pressed = ImGui::Button(label);
    if (on)
        ImGui::PopStyleColor(5);
    return pressed;
}

bool dropdown_button(const Theme &t, const char *label)
{
    const float arrow = px(9.0f), gap = px(8.0f), pad = ImGui::GetStyle().FramePadding.x;
    ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.0f, 0.5f)); // the arrow is at the right end
    const bool pressed = ImGui::Button(label, ImVec2(ImGui::CalcTextSize(label, nullptr, true).x + gap + arrow + 2.0f * pad, 0.0f));
    ImGui::PopStyleVar();
    const ImVec2 low = ImGui::GetItemRectMin(), high = ImGui::GetItemRectMax();
    const float x = high.x - pad - arrow, y = (low.y + high.y) * 0.5f - arrow * 0.25f;
    ImGui::GetWindowDrawList()->AddTriangleFilled(ImVec2(x, y), ImVec2(x + arrow, y), ImVec2(x + arrow * 0.5f, y + arrow * 0.6f), u32(t.text));
    return pressed;
}

bool switch_button(const Theme &t, const char *id, bool &on)
{
    const float height = ImGui::GetFrameHeight(), track = height * 0.66f, width = track * 1.8f, r = track * 0.5f;
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const bool turned = ImGui::InvisibleButton(id, ImVec2(width, height));
    if (turned)
        on = !on;
    const float top = at.y + (height - track) * 0.5f;
    ImDrawList *const d = ImGui::GetWindowDrawList();
    d->AddRectFilled(ImVec2(at.x, top), ImVec2(at.x + width, top + track), ImGui::GetColorU32(vec4(on ? t.button : t.border)), r);
    if (ImGui::IsItemHovered() || ImGui::IsItemFocused())
        d->AddRect(ImVec2(at.x, top), ImVec2(at.x + width, top + track), ImGui::GetColorU32(vec4(t.accent)), r);
    d->AddCircleFilled(ImVec2(on ? at.x + width - r : at.x + r, top + r), r - px(2.5f), ImGui::GetColorU32(vec4(on ? t.on_button : t.muted)));
    return turned;
}

bool path_field(const Theme &t, const Fonts &fonts, const char *id, Icon icon, const std::string &path, const char *none, const char *load_tooltip, bool *edit)
{
    ImGui::PushID(id);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float width = ImGui::GetContentRegionAvail().x, height = px(36.0f), pad = px(10.0f);
    ImDrawList *const d = ImGui::GetWindowDrawList();
    d->AddRectFilled(at, ImVec2(at.x + width, at.y + height), u32(t.field), px(8.0f));
    d->AddRect(at, ImVec2(at.x + width, at.y + height), u32(t.border), px(8.0f));

    const float icon_size = ImGui::GetFontSize();
    draw_icon(icon, ImVec2(at.x + pad, at.y + (height - icon_size) * 0.5f), icon_size, u32(t.muted));

    ImGui::PushFont(fonts.text, small_text_size);
    const char *const load = "Load\xE2\x80\xA6";
    const float load_width = ImGui::CalcTextSize(load).x + 2.0f * pad;
    ImGui::PopFont();

    const std::string shown = path.empty() ? none : utf8(short_name(path));
    const float edit_width = edit ? icon_size + pad : 0.0f;
    const float left = at.x + pad + icon_size + px(8.0f), right = at.x + width - load_width - edit_width;
    const float text_y = at.y + (height - ImGui::GetFontSize()) * 0.5f;
    ImGui::PushStyleColor(ImGuiCol_Text, vec4(path.empty() ? t.muted : t.text));
    ImGui::RenderTextEllipsis(d, ImVec2(left, text_y), ImVec2(right, at.y + height), right, shown.c_str(), nullptr, nullptr);
    ImGui::PopStyleColor();
    ImGui::SetCursorScreenPos(at);
    ImGui::Dummy(ImVec2(width - load_width - edit_width, height));
    if (!path.empty())
        tooltip(utf8(path).c_str());

    if (edit)
    {
        ImGui::SetCursorScreenPos(ImVec2(right, at.y));
        *edit = ImGui::InvisibleButton("edit", ImVec2(edit_width, height));
        const bool hovered = ImGui::IsItemHovered() || ImGui::IsItemFocused();
        tooltip("Edit the settings");
        draw_icon(Icon::Pencil, ImVec2(right + pad * 0.5f, at.y + (height - icon_size) * 0.5f), icon_size, ImGui::GetColorU32(vec4(hovered ? t.text : t.accent)));
    }

    ImGui::SetCursorScreenPos(ImVec2(at.x + width - load_width, at.y));
    ImGui::PushFont(fonts.text, small_text_size);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, vec4(t.border));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Text, vec4(t.accent));
    const bool pressed = ImGui::Button(load, ImVec2(load_width, height));
    ImGui::PopStyleColor(4);
    ImGui::PopFont();
    tooltip(load_tooltip);
    ImGui::PopID();
    return pressed;
}

void name_tooltip(const Fonts &fonts, const char *name, const char *text)
{
    if (!ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled) || !ImGui::BeginTooltip())
        return;
    ImGui::PushTextWrapPos(px(380.0f));
    ImGui::PushFont(fonts.strong, text_size);
    ImGui::TextUnformatted(name);
    ImGui::PopFont();
    ImGui::TextUnformatted(text);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
}

void tooltip(const char *text)
{
    if (!ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
        return;
    // a long text wraps at a readable width instead of running across the window
    ImGui::BeginTooltip();
    ImGui::PushTextWrapPos(px(380.0f));
    ImGui::TextUnformatted(text);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
}
