#include "panels.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>

namespace
{
    // the time of day in so many seconds
    std::string time_of_day_in(double seconds)
    {
        const auto then = std::chrono::system_clock::now() + std::chrono::seconds(static_cast<long long>(seconds));
        const std::time_t time = std::chrono::system_clock::to_time_t(then);
        std::tm local;
#ifdef _WIN32
        localtime_s(&local, &time);
#else
        localtime_r(&time, &local);
#endif
        char text[32];
        strftime(text, sizeof(text), "%H:%M", &local);
        return text;
    }

    void right_aligned(const Look &look, const std::string &text)
    {
        ImGui::PushFont(look.fonts.mono, small_text_size);
        ImGui::SameLine();
        const float space = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(text.c_str()).x;
        if (space > 0.0f)
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + space);
        ImGui::TextColored(vec4(look.theme.muted), "%s", text.c_str());
        ImGui::PopFont();
    }

    void progress_of(const Look &look, const StageEntry &stage)
    {
        if (stage.total == 0)
            return;
        const float fraction = std::min(1.0f, static_cast<float>(stage.done) / static_cast<float>(stage.total));
        ImGui::PushStyleColor(ImGuiCol_FrameBg, vec4(look.theme.border));
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
        ImGui::ProgressBar(fraction, ImVec2(-1.0f, px(6.0f)), "");
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();

        char text[96];
        if (stage.stage == RunStage::Odometry)
        {
            // an estimate for the odometry only, from its own pace
            snprintf(text, sizeof(text), "%zu / %zu windows", stage.done, stage.total);
            std::string line = text;
            if (fraction > 0.01f && fraction < 1.0f)
                line += ", finishes about " + time_of_day_in(stage.seconds / fraction - stage.seconds);
            small_text(look.fonts, look.theme.muted, line);
        }
        else
        {
            snprintf(text, sizeof(text), "%zu / %zu", stage.done, stage.total);
            small_text(look.fonts, look.theme.muted, text);
        }
    }

    void pause_button(const Theme &t, GuiViewModel &view_model)
    {
        const bool paused = view_model.progress().paused();
        const char *label = view_model.resuming() ? "Resuming..." : paused ? "Resume" : "Pause";
        ImGui::BeginDisabled(view_model.resuming());
        if (icon_button(t, label, paused ? Icon::Play : Icon::Pause, ImGui::GetContentRegionAvail().x))
            paused ? view_model.resume_run() : view_model.pause_run();
        ImGui::EndDisabled();
        tooltip("The run pauses after the window or step it is at. While it is paused, results, marked places and exports that wait for it are read and written; Resume stops them again. Pausing keeps no intermediate state: a paused run can't be resumed after dMapper is closed.");
    }
}

void stage_list(const Look &look, GuiViewModel &view_model)
{
    const Theme &t = look.theme;
    using State = StageEntry::State;

    heading(t, look.fonts, "STAGES");
    if (view_model.running())
        right_aligned(look, clock_text(view_model.elapsed_seconds()) + " elapsed");

    for (const StageEntry &stage : view_model.progress().stages())
    {
        const Colour dot = stage.state == State::Done ? t.ok : stage.state == State::Running ? t.accent : stage.state == State::Stopped ? t.error : t.muted;
        const ImVec2 at = ImGui::GetCursorScreenPos();
        const ImVec2 centre(at.x + px(5.0f), at.y + ImGui::GetTextLineHeight() * 0.5f);
        if (stage.state == State::ToCome)
            ImGui::GetWindowDrawList()->AddCircle(centre, px(4.0f), u32(dot), 0, px(1.5f));
        else
            ImGui::GetWindowDrawList()->AddCircleFilled(centre, px(5.0f), u32(dot));

        ImGui::Indent(px(20.0f));
        ImGui::PushFont(stage.state == State::Running ? look.fonts.strong : look.fonts.text, text_size);
        ImGui::TextColored(vec4(stage.state == State::ToCome ? t.muted : t.text), "%s", run_stage_name(stage.stage));
        ImGui::PopFont();
        if (stage.state != State::ToCome)
            right_aligned(look, clock_text(stage.seconds));
        if (stage.state == State::Running)
            progress_of(look, stage);
        ImGui::Unindent(px(20.0f));
    }

    if (!view_model.running())
        return;
    ImGui::Dummy(ImVec2(0.0f, px(2.0f)));
    pause_button(t, view_model);
    if (view_model.progress().paused() && !view_model.progress().parked())
        note(t, look.fonts, Note::Info, "Pausing after the step the run is at; what waits for it goes on then.");
}
