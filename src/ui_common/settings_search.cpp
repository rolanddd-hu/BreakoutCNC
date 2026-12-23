#include "ui_common/settings_search.h"
#include "ui_common/settings_match.h"
#include "ui_common/theme.h"
#include "imgui.h"
#include <algorithm>

namespace rnr::ui {

void SettingsSearch::renderField() {
    const float h       = std::max(28.0f, ImGui::GetFrameHeight());
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    const float clear_w = ImGui::CalcTextSize("Clear").x + 32.0f;
    const bool  has_text = buf_[0] != '\0';

    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                        ImVec2(ImGui::GetStyle().FramePadding.x, (h - ImGui::GetFontSize()) * 0.5f));
    ImGui::SetNextItemWidth(has_text ? ImGui::GetContentRegionAvail().x - clear_w - spacing : -1.0f);
    ImGui::InputTextWithHint("##SettingsSearch", "Search settings", buf_, sizeof(buf_));
    ImGui::PopStyleVar();
    if (!has_text && ImGui::IsItemHovered()) {
        ImGui::SetTooltip("Shows only the sections with a matching setting, for example: baud, steps, homing, G54");
    }
    if (has_text) {
        ImGui::SameLine();
        if (ImGui::Button("Clear##SettingsSearch", ImVec2(clear_w, h))) buf_[0] = '\0';
    }
    ImGui::Spacing();

    if (last_text_ != buf_) {
        last_text_  = buf_;
        words_      = searchWords(last_text_);
        open_frame_ = 2;
    } else if (open_frame_ > 0) {
        --open_frame_;
    }
    shown_last_ = shown_;
    shown_      = 0;
}

void SettingsSearch::renderNoMatches() const {
    if (!active() || shown_ > 0) return;
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("No settings found for \"%s\". Try another word, or clear the search to see every section.",
                        last_text_.c_str());
    ImGui::PopTextWrapPos();
}

bool SettingsSearch::matches(std::string_view text) const {
    return matchesSearch(words_, text);
}

bool SettingsSearch::header(const char* title, const char* keywords, bool& saved_open,
                            const std::function<void()>& on_changed, bool extra_match) {
    if (active()) {
        if (!extra_match && !matches(std::string(title) + " " + keywords)) return false;
        ++shown_;
        ImGui::PushID("##Search");
        if (open_frame_ == 1) ImGui::SetNextItemOpen(shown_last_ <= kOpenAllUpTo, ImGuiCond_Always);
        const bool open = ImGui::CollapsingHeader(title);
        ImGui::PopID();
        return open;
    }
    ImGui::SetNextItemOpen(saved_open, ImGuiCond_Once);
    const bool open = ImGui::CollapsingHeader(title);
    if (open != saved_open) {
        saved_open = open;
        if (on_changed) on_changed();
    }
    return open;
}

} // namespace rnr::ui
