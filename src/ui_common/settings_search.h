#pragma once
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace rnr::ui {

// Search field above the settings column of both applications, and the collapsing headers it filters.
//
// While there is a search text, only the sections whose title or keywords match are shown, as headers of their own (a
// different ImGui ID): the saved open / closed state of a section and its header in the normal view stay as they were,
// and come back when the search is cleared. Up to kOpenAllUpTo matches open at once; more stay a list of titles.
class SettingsSearch {
public:
    static constexpr int kOpenAllUpTo = 3;

    // The field with its clear button. Call once per frame, before the sections.
    void renderField();
    // After the last section: a note when nothing matched
    void renderNoMatches() const;

    bool active() const noexcept { return !words_.empty(); }
    // For contents that filter themselves (Board Settings). True when there is no search.
    bool matches(std::string_view text) const;

    // A section header. Returns true when its contents must be drawn. `saved_open` is only changed by the user in the
    // normal view (on_changed is called then). `extra_match`: a match the keywords cannot know about.
    bool header(const char* title, const char* keywords, bool& saved_open, const std::function<void()>& on_changed = {},
                bool extra_match = false);

private:
    char  buf_[64]{};
    std::string last_text_;
    std::vector<std::string> words_;
    int   shown_       = 0;     // Sections that matched so far in this frame
    int   shown_last_  = 0;     // In the frame before
    int   open_frame_  = 0;     // After the text changed: 2 = count the matches, 1 = open or close them
};

} // namespace rnr::ui
