// The Downloader's tab (change scan-downloader, D9): connecting to a dLidar, the table of its scans with the user's three
// columns, the destination under it, Start or Stop and the progress. It takes the view's place: there is no cloud to show.
#include "panels.h"

#include <algorithm>
#include <cstdio>
#include <string>

namespace
{
    using Link = DownloaderState::Link;
    using Copying = DownloaderState::Copying;

    std::string megabytes(std::uint64_t bytes)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%.0f MB", static_cast<double>(bytes) / 1e6);
        return text;
    }

    // the next one in the row of fields, each under its label; ImGui would set it lower than the first
    void begin_field(const Look &look, const char *label, float row)
    {
        ImGui::SetCursorPosY(row);
        ImGui::AlignTextToFramePadding(); // the later ones have it from the field before them
        ImGui::BeginGroup();
        small_text(look.fonts, look.theme.muted, label);
    }

    void labelled_field(const Look &look, const char *label, const char *id, std::string &text, float width, float row)
    {
        begin_field(look, label, row);
        text_field(id, text, width);
        ImGui::EndGroup();
        ImGui::SameLine();
    }

    // the dLidars that announce themselves, to be clicked
    void found_scanners(const Look &look, const std::string &host, const std::vector<FoundScanner> &found, Request &request)
    {
        if (found.empty())
        {
            small_text(look.fonts, look.theme.muted, "No dLidar has announced itself in this network yet. You can type its name or IP address.");
            return;
        }
        small_text(look.fonts, look.theme.muted, "Found in this network:");
        for (std::size_t k = 0; k < found.size(); k++)
        {
            ImGui::PushID(static_cast<int>(k));
            if (toggle_button(look.theme, utf8(found[k].name).c_str(), found[k].host == host))
                request.downloads.pick = found[k];
            tooltip((utf8(found[k].host) + "\nA click connects to it once its password is stored").c_str());
            ImGui::PopID();
            ImGui::SameLine();
        }
        ImGui::NewLine();
        for (const FoundScanner &one : found)
            if (one.newer)
                note(look.theme, look.fonts, Note::Warning, "\"" + utf8(one.name) + "\" needs a newer dMapper. Please update dMapper to download its scans.");
    }

    void login(const Look &look, DownloaderForm &form, const DownloaderView &view, Request &request)
    {
        const bool connecting = view.state.link == Link::Connecting;
        ImGui::BeginDisabled(connecting || view.state.copying != Copying::No); // a copy connects again by itself
        found_scanners(look, form.host, view.found, request);
        const float width = px(220.0f), row = ImGui::GetCursorPosY();
        labelled_field(look, "Host name or IP address", "##host", form.host, width, row);
        labelled_field(look, "User name", "##user", form.user, width, row);
        begin_field(look, view.password_stored ? "Password (stored by Windows)" : "Password", row);
        const bool entered = password_field("##password", form.password, width);
        ImGui::EndGroup();
        ImGui::SameLine();
        begin_field(look, " ", row);
        const bool ready = !form.host.empty() && !form.user.empty() && (view.password_stored || !form.password.empty());
        ImGui::BeginDisabled(!ready);
        const bool pressed = ImGui::Button(connecting ? "Connecting..." : "Connect");
        ImGui::EndDisabled();
        if (view.password_stored)
        {
            ImGui::SameLine();
            if (ImGui::Button("Forget"))
                request.downloads.forget_password = true;
            tooltip("Removes the stored password from Windows");
        }
        ImGui::EndGroup();
        ImGui::EndDisabled();
        if (ready && !connecting && (pressed || entered))
            request.downloads.connect = true;
    }

    void other_key(const Look &look, const DownloaderState &state, Request &request)
    {
        note(look.theme, look.fonts, Note::Warning,
             "\"" + utf8(state.host) + "\" identifies itself with another key than before. It is another dLidar, or its card was written anew. "
             "The password was not sent.");
        small_text(look.fonts, look.theme.muted, state.key.type + " " + state.key.fingerprint);
        if (ImGui::Button("It is my dLidar, connect"))
            request.downloads.accept_key = true;
        ImGui::SameLine();
        if (ImGui::Button("Cancel"))
            request.downloads.disconnect = true;
    }

    void connected_to(const Look &look, const DownloaderState &state, Request &request)
    {
        ImGui::PushFont(look.fonts.strong, text_size);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(("Connected to " + utf8(state.host)).c_str());
        ImGui::PopFont();
        ImGui::SameLine();
        ImGui::BeginDisabled(state.copying != Copying::No);
        if (ImGui::Button("List again"))
            request.downloads.list_again = true;
        ImGui::SameLine();
        if (ImGui::Button("Disconnect"))
            request.downloads.disconnect = true;
        ImGui::EndDisabled();
    }

    void scan_name(const Look &look, const DownloadRow &row)
    {
        const Theme &t = look.theme;
        const bool fetchable = row.scan.can_be_fetched();
        ImGui::AlignTextToFramePadding();
        ImGui::TextColored(vec4(fetchable ? t.text : t.muted), "%s", utf8(row.scan.name).c_str());
        if (!fetchable)
            tooltip(row.scan.problem.c_str());
        ImGui::SameLine();
        if (!row.error.empty())
            ImGui::TextColored(vec4(t.error), "%s", utf8(row.error).c_str());
        else if (row.on_pc)
            ImGui::TextColored(vec4(t.ok), "on this PC");
        else
            ImGui::TextColored(vec4(t.muted), "%s", fetchable ? megabytes(row.scan.bytes()).c_str() : "not finished");
        if (row.on_pc)
            tooltip(utf8(row.on_pc->string()).c_str());
    }

    // a checkbox in the middle of its column; true when it was clicked
    bool tick(const char *id, bool &on, bool enabled)
    {
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.0f, (ImGui::GetContentRegionAvail().x - ImGui::GetFrameHeight()) * 0.5f));
        ImGui::BeginDisabled(!enabled);
        const bool clicked = ImGui::Checkbox(id, &on);
        ImGui::EndDisabled();
        return clicked;
    }

    void scan_table(const Look &look, const DownloaderState &state, float height, Request &request)
    {
        constexpr ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersOuter | ImGuiTableFlags_BordersInnerV;
        if (!ImGui::BeginTable("##scans", 3, flags, ImVec2(0.0f, height)))
            return;
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Download", ImGuiTableColumnFlags_WidthFixed, px(90.0f));
        ImGui::TableSetupColumn("Process", ImGuiTableColumnFlags_WidthFixed, px(90.0f));
        ImGui::TableSetupColumn("Recording name", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableHeadersRow();
        for (std::size_t k = 0; k < state.rows.size(); k++)
        {
            const DownloadRow &row = state.rows[k];
            const bool free = row.scan.can_be_fetched() && state.copying == Copying::No;
            bool download = row.download, process = row.process;
            ImGui::PushID(static_cast<int>(k));
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            if (tick("##download", download, free && !row.process))
                request.downloads.download = ScanTick{k, download};
            ImGui::TableNextColumn();
            if (tick("##process", process, free))
                request.downloads.process = ScanTick{k, process};
            ImGui::TableNextColumn();
            scan_name(look, row);
            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    void progress(const Look &look, const DownloaderState &state)
    {
        const std::string scan = std::to_string(state.number) + " of " + std::to_string(state.of) + ": " + utf8(state.scan);
        std::string amount = megabytes(state.bytes) + " of " + megabytes(state.all);
        if (state.copying == Copying::Goes && state.bytes_per_s > 0.0)
        {
            char speed[48];
            std::snprintf(speed, sizeof(speed), ", %.1f MB/s, ", state.bytes_per_s / 1e6);
            amount += speed + clock_text(static_cast<double>(state.all - std::min(state.bytes, state.all)) / state.bytes_per_s) + " left";
        }
        if (!state.scan.empty())
            small_text(look.fonts, look.theme.text, scan);
        progress_bar(state.all > 0 ? static_cast<float>(static_cast<double>(state.bytes) / static_cast<double>(state.all)) : 0.0f, amount.c_str());
        if (state.copying == Copying::DlidarRecords)
            note(look.theme, look.fonts, Note::Info, "Waits: dLidar is recording or saving a scan.");
        else if (state.copying == Copying::ScanIsProcessed)
            note(look.theme, look.fonts, Note::Info, "Waits for scan processing.");
    }

    void destination_and_start(const Look &look, DownloaderForm &form, const DownloaderState &state, Request &request)
    {
        const bool copies = state.copying != Copying::No;
        small_text(look.fonts, look.theme.muted, "Destination");
        ImGui::BeginDisabled(copies);
        const float button = ImGui::GetFrameHeight(), gap = ImGui::GetStyle().ItemSpacing.x;
        text_field("##destination", form.destination, ImGui::GetContentRegionAvail().x - button - gap);
        ImGui::SameLine();
        if (icon_only_button(look.theme, "##pick_destination", Icon::Folder))
            request.downloads.pick_destination = true;
        tooltip("Pick the folder the scans are copied into, each in a folder of its own");
        ImGui::EndDisabled();

        const std::string blocked = start_blocked(state);
        const float width = px(260.0f);
        if (copies)
        {
            if (icon_button(look.theme, "Stop", Icon::None, width, true))
                request.downloads.stop = true;
            tooltip("What is copied so far stays: the next Start goes on with it. Nothing is processed");
            progress(look, state);
            return;
        }
        if (icon_button(look.theme, "Start", Icon::Play, width, true, blocked.empty()))
            request.downloads.start = true;
        tooltip(blocked.empty() ? "Copies the ticked scans; when all are copied, those ticked for processing are processed one after the other" : blocked.c_str());
    }
}

void downloader_panel(const Look &look, const ViewArea &area, DownloaderForm &form, const DownloaderView &view, Request &request)
{
    begin_panel("Downloader", area, look.theme.panel);
    const DownloaderState &state = view.state;
    if (state.link == Link::Connected)
        connected_to(look, state, request);
    else if (state.link == Link::OtherKey)
        other_key(look, state, request);
    else
        login(look, form, view, request);
    if (!state.error.empty())
        note(look.theme, look.fonts, Note::Error, utf8(state.error));
    if (state.link == Link::Lost)
        note(look.theme, look.fonts, Note::Info, "The connection is lost. Start or Connect goes on where the copying stopped.");
    const float below = px(state.copying != Copying::No ? 190.0f : 120.0f);
    scan_table(look, state, std::max(ImGui::GetContentRegionAvail().y - below, px(120.0f)), request);
    destination_and_start(look, form, state, request);
    ImGui::End();
}
