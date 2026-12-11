#include "settings_editor.h"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdio>
#include <string_view>
#include <variant>

namespace
{
    // the letters of both in either case
    bool contains(std::string_view text, std::string_view part)
    {
        const auto same = [](char a, char b) { return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b)); };
        return std::search(text.begin(), text.end(), part.begin(), part.end(), same) != text.end();
    }

    // the field for a setting's type: a switch, a whole number, a number or a text
    void field(const Theme &t, const Setting &setting)
    {
        ImGui::SetNextItemWidth(-1.0f);
        if (bool *const *on = std::get_if<bool *>(&setting.value))
            switch_button(t, "##value", **on);
        else if (int *const *whole = std::get_if<int *>(&setting.value))
            ImGui::InputInt("##value", *whole, 0, 0);
        else if (double *const *number = std::get_if<double *>(&setting.value))
            ImGui::InputDouble("##value", *number, 0.0, 0.0, "%.10g");
        else
        {
            std::string &text = *std::get<std::string *>(setting.value);
            char buffer[512];
            snprintf(buffer, sizeof(buffer), "%s", text.c_str());
            if (ImGui::InputText("##value", buffer, sizeof(buffer)))
                text = buffer;
        }
    }

    // the name, and what the setting is for
    void description(const Look &look, const std::string &name)
    {
        if (!ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled) || !ImGui::BeginTooltip())
            return;
        ImGui::PushTextWrapPos(px(380.0f));
        ImGui::PushFont(look.fonts.strong, text_size);
        ImGui::TextUnformatted(name.c_str());
        ImGui::PopFont();
        ImGui::TextUnformatted(setting_description(name).c_str());
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }

    bool differ(const Setting &a, const Setting &b)
    {
        return std::visit([](auto *x, auto *y) {
            if constexpr (std::is_same_v<decltype(x), decltype(y)>)
                return *x != *y;
            else
                return true; // never: the same setting
        }, a.value, b.value);
    }
}

void SettingsEditor::draw(const Look &look, GuiViewModel &view_model, bool open)
{
    const Theme &t = look.theme;
    if (open)
    {
        edited_ = loaded_ = view_model.config();
        settings_ = setting_list(edited_);
        before_ = setting_list(loaded_);
        filter_[0] = '\0';
        ImGui::OpenPopup("Settings");
    }
    const ImVec2 screen = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowSize(ImVec2(std::min(px(720.0f), screen.x * 0.9f), screen.y * 0.8f));
    ImGui::SetNextWindowPos(ImVec2(screen.x * 0.5f, screen.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    if (!ImGui::BeginPopupModal("Settings", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings))
        return;

    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputTextWithHint("##filter", "Search", filter_, sizeof(filter_));

    int changed = 0;
    ImGui::BeginChild("list", ImVec2(0.0f, -ImGui::GetFrameHeightWithSpacing() - px(4.0f)));
    for (std::size_t g = 0; g < settings_.size(); g++)
    {
        const std::vector<Setting> &group = settings_[g].settings;
        const auto shown = [&](const Setting &s) { return contains(s.name, filter_) || contains(settings_[g].name, filter_) || contains(setting_description(s.name), filter_); };
        const bool any = std::any_of(group.begin(), group.end(), shown);
        if (any)
        {
            ImGui::Dummy(ImVec2(0.0f, px(4.0f)));
            heading(t, look.fonts, settings_[g].name.c_str());
        }
        ImGui::PushID(static_cast<int>(g));
        // the names are cut at the fields, whose width is the same in every group
        const bool table = any && ImGui::BeginTable("group", 2);
        if (table)
        {
            ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthFixed, px(170.0f));
        }
        for (std::size_t k = 0; k < group.size(); k++)
        {
            const bool other = differ(group[k], before_[g].settings[k]);
            changed += other ? 1 : 0;
            if (!table || !shown(group[k]))
                continue;
            ImGui::PushID(static_cast<int>(k));
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(vec4(other ? t.warning : t.text), "%s", group[k].name.c_str());
            description(look, group[k].name);
            ImGui::TableNextColumn();
            field(t, group[k]);
            description(look, group[k].name);
            ImGui::PopID();
        }
        if (table)
            ImGui::EndTable();
        ImGui::PopID();
    }
    ImGui::EndChild();

    // not while a run reads the settings
    if (icon_button(t, "Apply", Icon::None, px(120.0f), false, (changed > 0 || view_model.settings_unsaved()) && !view_model.running()))
    {
        view_model.edit_settings(edited_);
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel", ImVec2(px(120.0f), px(34.0f))))
        ImGui::CloseCurrentPopup();
    ImGui::SameLine();
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(vec4(t.muted), "%d changed", changed);
    ImGui::EndPopup();
}
