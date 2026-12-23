#pragma once
#include "ui_common/manual_doc.h"
#include <imgui.h>
#include <cstdint>
#include <string>
#include <vector>

namespace rnr::ui {

// The user manual (F1 or the ? button in the title bar): a tree of pages, a search over all of them, and screenshots
// with labels pointing at their parts. A normal window, so the machine can be operated beside it.
class ManualWindow {
public:
    void toggle();
    bool isOpen() const noexcept { return open_; }
    // Every frame, after all other windows
    void render();

    // The manual has the keyboard: its keys must not jog the machine or go to the MDI field
    static bool hasKeyboard() noexcept { return s_focused_; }
    // ESC at rest closes the manual instead of raising an E-stop
    static void requestClose() noexcept { s_close_ = true; }

private:
    using Page = manual::Page;

    void open();
    void showPage(int page);
    void showHit(const manual::Hit& hit);
    void renderSidebar();
    void renderTree(const manual::Node& node);
    void renderHits();
    void renderPage();
    void renderFigure(const Page& page, float width);
    void renderBlocks(const Page& page, size_t from, size_t to, float width);
    void renderFooter(const Page& page, float width);
    void releaseTexture();
    void loadTexture(const Page& page);

    bool open_ = false;
    bool focus_search_ = false;
    bool fit_window_   = false;
    manual::Manual manual_;
    int  page_ = 0;

    char search_[96]{};
    std::string searched_;                  // The text the hits belong to
    std::vector<std::string> words_;        // Marked in the page
    std::vector<manual::Hit> hits_;

    int      scroll_frames_ = 0;            // The height of a new page is known after a few frames
    int      scroll_block_  = -1;           // Block to scroll to, -1 = the top of the page
    double   flash_until_   = 0.0;          // The block found by the search is marked for a moment
    int      hovered_callout_ = -1;         // Of the last frame
    int      pinned_callout_  = -1;         // Chosen in the search results
    float    spotlight_       = 0.0f;       // 0..1, animated
    int      spotlight_on_    = -1;         // The callout it is on (kept while fading out)

    uint32_t    texture_ = 0;
    std::string texture_file_;
    int         texture_w_ = 0, texture_h_ = 0;

    static inline bool s_focused_ = false;
    static inline bool s_close_   = false;
};

} // namespace rnr::ui
