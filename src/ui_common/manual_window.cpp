#include "ui_common/manual_window.h"
#include "ui_common/app_window.h"
#include "ui_common/settings_match.h"
#include "ui_common/theme.h"
#include "core/util/png_decode.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string_view>

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

namespace rnr::ui {
namespace {

constexpr float kTextSize     = 16.0f;
constexpr float kLabelSize    = 15.0f;
constexpr float kLineHeight   = 1.36f;
constexpr float kPageMaxWidth = 1420.0f;
constexpr float kTitleBarH    = 32.0f;

ImU32 u32(const ImVec4& c) { return ImGui::ColorConvertFloat4ToU32(c); }
ImU32 fade(ImU32 c, float k) {
    return theme::withAlpha(c, static_cast<int>(static_cast<float>((c >> IM_COL32_A_SHIFT) & 0xFF) * k));
}
ImFont* textFont() { return AppWindow::getTextFont() ? AppWindow::getTextFont() : ImGui::GetFont(); }

// Text with **bold**, *name* (a section or page) and `key` marks, wrapped at a width. Draws nothing without a draw list; returns the height.
struct RichText {
    float size  = kTextSize;
    ImU32 color = 0;
    ImU32 bold  = 0;
    float alpha = 1.0f;
    const std::vector<std::string>* mark = nullptr; // Words to mark (search)

    float draw(ImDrawList* dl, ImVec2 pos, float width, std::string_view text) const {
        const auto& pal = theme::pal();
        ImFont* const regular = textFont();
        ImFont* const strong  = ImGui::GetFont();
        const float line_h = std::floor(size * kLineHeight);
        const float space  = regular->CalcTextSizeA(size, FLT_MAX, 0.0f, " ").x;
        float x = 0.0f, y = 0.0f;
        bool is_bold = false, is_name = false, gap = false;
        size_t i = 0;
        while (i < text.size()) {
            if (text[i] == ' ') { gap = true; ++i; continue; }
            if (text.compare(i, 2, "**") == 0) { is_bold = !is_bold; i += 2; continue; }
            if (manual::isNameMark(text, i, is_name)) { is_name = !is_name; ++i; continue; }
            const bool key = text[i] == '`';
            size_t from = i, to = 0;
            if (key) {
                from = i + 1;
                to = std::min(text.find('`', from), text.size());
                i = std::min(to + 1, text.size());
            } else {
                to = i;
                while (to < text.size() && text[to] != ' ' && text[to] != '`' && text.compare(to, 2, "**") != 0 &&
                       !manual::isNameMark(text, to, is_name)) ++to;
                i = to;
            }
            const char* b = text.data() + from;
            const char* e = text.data() + to;
            ImFont* const font = is_bold || key ? strong : regular;
            const float font_size = key ? size - 2.0f : size;
            const float pad = key ? 6.0f : 0.0f;
            const float w = font->CalcTextSizeA(font_size, FLT_MAX, 0.0f, b, e).x + pad * 2.0f;
            if (gap && x > 0.0f) x += space;
            if (x > 0.0f && x + w > width) {
                x = 0.0f;
                y += line_h;
            }
            gap = false;
            if (dl) {
                const ImVec2 p(std::floor(pos.x + x), std::floor(pos.y + y));
                if (key) {
                    const ImVec2 p0(p.x, p.y + 0.0f), p1(p.x + w, p.y + size + 4.0f);
                    dl->AddRectFilled(p0, p1, fade(u32(pal.btn_neutral), alpha), 4.0f);
                    dl->AddRect(p0, p1, fade(u32(pal.card_border), alpha), 4.0f);
                    dl->AddText(font, font_size, ImVec2(p.x + pad, p.y + 1.0f), fade(bold, alpha), b, e);
                } else {
                    if (mark && isMarked(std::string_view(b, static_cast<size_t>(e - b)))) {
                        dl->AddRectFilled(ImVec2(p.x - 1.0f, p.y), ImVec2(p.x + w + 1.0f, p.y + size + 3.0f),
                                          fade(theme::withAlpha(u32(pal.text_warn), 70), alpha), 3.0f);
                    }
                    dl->AddText(font, font_size, p, fade(is_bold ? bold : is_name ? u32(pal.text_info) : color, alpha), b, e);
                }
            }
            x += w;
        }
        return y + line_h;
    }

    bool isMarked(std::string_view word) const {
        if (mark->empty()) return false;
        for (const auto& w : searchWords(word)) {
            for (const auto& q : *mark) {
                if (w.compare(0, q.size(), q) == 0) return true;
            }
        }
        return false;
    }
};

RichText bodyText(const std::vector<std::string>* mark) {
    const auto& style = ImGui::GetStyle();
    RichText t;
    t.bold  = u32(style.Colors[ImGuiCol_Text]);
    t.color = theme::lerp(t.bold, u32(theme::pal().text_muted), 0.25f);
    t.mark  = mark;
    return t;
}

// A line of text cut off with "..." at the width
void textEllipsis(ImDrawList* dl, ImFont* font, float size, ImVec2 pos, float width, ImU32 col, const std::string& s) {
    if (font->CalcTextSizeA(size, FLT_MAX, 0.0f, s.c_str()).x <= width) {
        dl->AddText(font, size, pos, col, s.c_str());
        return;
    }
    const float dots = font->CalcTextSizeA(size, FLT_MAX, 0.0f, "...").x;
    const char* end = nullptr;
    font->CalcTextSizeA(size, std::max(1.0f, width - dots), 0.0f, s.c_str(), nullptr, &end);
    const std::string cut = std::string(s.c_str(), end) + "...";
    dl->AddText(font, size, pos, col, cut.c_str());
}

float easeOut(float t) { return 1.0f - (1.0f - t) * (1.0f - t); }

} // namespace

void ManualWindow::releaseTexture() {
    if (texture_) {
        const GLuint t = texture_;
        glDeleteTextures(1, &t);
    }
    texture_ = 0;
    texture_w_ = texture_h_ = 0;
    texture_file_.clear();
}

void ManualWindow::loadTexture(const Page& page) {
    if (page.image == texture_file_) return;
    releaseTexture();
    texture_file_ = page.image;
    util::RgbaImage img;
    if (page.image.empty() || !util::loadPngFile(manual_.dir + "/images/" + page.image, img)) return;
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, img.width, img.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.pixels.data());
    glBindTexture(GL_TEXTURE_2D, 0);
    texture_   = t;
    texture_w_ = img.width;
    texture_h_ = img.height;
}

void ManualWindow::toggle() {
    if (open_) open_ = false;
    else open();
}

void ManualWindow::open() {
    // Read again each time: the files can be edited while the application runs
    const std::string current = page_ < static_cast<int>(manual_.pages.size()) ? manual_.pages[static_cast<size_t>(page_)].id : "";
    manual_ = manual::Manual::load("resources/manual");
    releaseTexture();
    showPage(std::max(0, manual_.find(current)));
    searched_.clear();
    words_.clear();
    hits_.clear();
    s_close_      = false;
    open_         = true;
    focus_search_ = true;
    fit_window_   = true;
}

void ManualWindow::showPage(int page) {
    page_           = page;
    scroll_block_   = -1;
    scroll_frames_  = 3;
    flash_until_    = 0.0;
    pinned_callout_ = hovered_callout_ = spotlight_on_ = -1;
    spotlight_      = 0.0f;
}

void ManualWindow::showHit(const manual::Hit& hit) {
    showPage(hit.page);
    if (hit.part == manual::Hit::Part::Callout) {
        pinned_callout_ = static_cast<int>(hit.index);
    } else if (hit.part == manual::Hit::Part::Block) {
        scroll_block_ = static_cast<int>(hit.index);
        flash_until_  = ImGui::GetTime() + 2.5;
    }
}

void ManualWindow::render() {
    if (s_close_) {
        s_close_ = false;
        open_ = false;
    }
    if (!open_) {
        s_focused_ = false;
        if (texture_) releaseTexture();
        return;
    }
    // Inside the application window, below its title bar
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    const ImVec2 area_pos(vp->Pos.x, vp->Pos.y + kTitleBarH);
    const ImVec2 area(vp->Size.x, vp->Size.y - kTitleBarH);
    ImGui::SetNextWindowSizeConstraints(ImVec2(std::min(680.0f, area.x), std::min(420.0f, area.y)), area);
    const ImVec2 size(std::min(1780.0f, area.x - 40.0f), std::min(1010.0f, area.y - 24.0f));
    ImGui::SetNextWindowSize(size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(ImVec2(area_pos.x + (area.x - size.x) * 0.5f, area_pos.y + (area.y - size.y) * 0.5f),
                            ImGuiCond_FirstUseEver);
    if (fit_window_) ImGui::SetNextWindowFocus();

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f);
    const bool visible = ImGui::Begin("User Manual###Manual", &open_,
                                      ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoDocking |
                                          ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar(2);
    if (visible) {
        // The main window can be smaller than when the manual was placed
        const ImVec2 p = ImGui::GetWindowPos(), s = ImGui::GetWindowSize();
        const ImVec2 q(std::clamp(p.x, area_pos.x, std::max(area_pos.x, area_pos.x + area.x - s.x)),
                       std::clamp(p.y, area_pos.y, std::max(area_pos.y, area_pos.y + area.y - s.y)));
        if (fit_window_ && (q.x != p.x || q.y != p.y)) ImGui::SetWindowPos(q);
        fit_window_ = false;

        if (manual_.pages.empty()) {
            ImGui::SetCursorPos(ImVec2(24.0f, 48.0f));
            ImGui::PushTextWrapPos(ImGui::GetWindowWidth() - 24.0f);
            ImGui::TextUnformatted("The files of the manual were not found. They belong in resources/manual next to the "
                                   "application: unpack the whole download again.");
            ImGui::PopTextWrapPos();
        } else {
            const float side_w = std::clamp(ImGui::GetContentRegionAvail().x * 0.22f, 210.0f, 290.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 0.0f);
            ImGui::PushStyleColor(ImGuiCol_ChildBg, theme::pal().surface_inset);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f, 12.0f));
            ImGui::BeginChild("##ManualSide", ImVec2(side_w, 0.0f), ImGuiChildFlags_AlwaysUseWindowPadding);
            ImGui::PopStyleVar(3);
            ImGui::PopStyleColor();
            renderSidebar();
            ImGui::EndChild();
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(26.0f, 20.0f));
            ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 0.0f);
            ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_WindowBg));
            // One scroll position per page
            ImGui::BeginChild(ImGui::GetID(manual_.pages[static_cast<size_t>(page_)].id.c_str()), ImVec2(0.0f, 0.0f),
                              ImGuiChildFlags_AlwaysUseWindowPadding);
            ImGui::PopStyleColor();
            ImGui::PopStyleVar(2);
            renderPage();
            ImGui::EndChild();
        }
    }
    s_focused_ = open_ && ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);
    ImGui::End();
}

void ManualWindow::renderSidebar() {
    const auto& pal = theme::pal();
    if (focus_search_ || (s_focused_ && ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false))) {
        ImGui::SetKeyboardFocusHere();
        focus_search_ = false;
    }
    const bool has_text = search_[0] != '\0';
    const float clear_w = has_text ? 34.0f : 0.0f;
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - clear_w);
    const bool enter = ImGui::InputTextWithHint("##ManualSearch", "Search the manual", search_, sizeof(search_),
                                                ImGuiInputTextFlags_EnterReturnsTrue);
    if (has_text) {
        ImGui::SameLine(0.0f, 6.0f);
        if (ImGui::Button("X##ManualClear", ImVec2(28.0f, ImGui::GetItemRectSize().y))) {
            search_[0] = '\0';
            focus_search_ = true;
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Clear the search");
    }
    if (searched_ != search_) {
        searched_ = search_;
        words_ = searchWords(searched_);
        hits_ = manual::search(manual_, searched_);
    }
    if (enter && !hits_.empty()) showHit(hits_.front());
    ImGui::Dummy(ImVec2(0.0f, 6.0f));

    const float note_h = 44.0f;
    ImGui::BeginChild("##ManualList", ImVec2(0.0f, -note_h));
    if (words_.empty()) {
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6.0f, 5.0f));
        ImGui::PushStyleVar(ImGuiStyleVar_IndentSpacing, 14.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6.0f, 2.0f));
        for (const auto& child : manual_.root.children) renderTree(child);
        ImGui::PopStyleVar(3);
    } else {
        renderHits();
    }
    ImGui::EndChild();

    ImGui::Dummy(ImVec2(0.0f, 4.0f));
    RichText t = bodyText(nullptr);
    t.size  = 13.0f;
    t.color = u32(pal.text_muted);
    t.draw(ImGui::GetWindowDrawList(), ImGui::GetCursorScreenPos(), ImGui::GetContentRegionAvail().x,
           "`Esc` closes the manual. While the machine moves it is still the E-stop.");
}

void ManualWindow::renderTree(const manual::Node& node) {
    if (node.page >= 0) {
        const Page& page = manual_.pages[static_cast<size_t>(node.page)];
        ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen |
                                   ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_FramePadding;
        if (node.page == page_) flags |= ImGuiTreeNodeFlags_Selected;
        ImGui::PushFont(textFont(), 0.0f);
        ImGui::TreeNodeEx(page.id.c_str(), flags, "%s", "");
        ImGui::PopFont();
        const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        const float size = ImGui::GetFontSize();
        const float label_x = a.x + ImGui::GetTreeNodeToLabelSpacing();
        const float label_w = b.x - label_x - 4.0f;
        textEllipsis(ImGui::GetWindowDrawList(), textFont(), size, ImVec2(label_x, std::floor((a.y + b.y - size) * 0.5f)),
                     label_w, ImGui::GetColorU32(ImGuiCol_Text), page.title);
        if (textFont()->CalcTextSizeA(size, FLT_MAX, 0.0f, page.title.c_str()).x > label_w) {
            ImGui::SetItemTooltip("%s", page.title.c_str());
        }
        if (node.page == page_) {
            ImGui::GetWindowDrawList()->AddRectFilled(a, ImVec2(a.x + 3.0f, b.y), u32(theme::pal().border_accent), 1.5f);
        }
        if (ImGui::IsItemClicked()) showPage(node.page);
        return;
    }
    if (ImGui::TreeNodeEx(node.title.c_str(), ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth |
                                                  ImGuiTreeNodeFlags_FramePadding)) {
        for (const auto& child : node.children) renderTree(child);
        ImGui::TreePop();
    }
}

void ManualWindow::renderHits() {
    const auto& pal = theme::pal();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float w = ImGui::GetContentRegionAvail().x;
    if (hits_.empty()) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(pal.text_muted, "Nothing found. Try fewer or shorter words.");
        ImGui::PopTextWrapPos();
        return;
    }
    const ImU32 text = u32(ImGui::GetStyleColorVec4(ImGuiCol_Text));
    const ImU32 muted = u32(pal.text_muted);
    int page = -1, shown = 0;
    const manual::Hit* chosen = nullptr;
    for (size_t i = 0; i < hits_.size(); ++i) {
        const auto& hit = hits_[i];
        const Page& pg = manual_.pages[static_cast<size_t>(hit.page)];
        ImGui::PushID(static_cast<int>(i));
        if (hit.page != page) {
            page = hit.page;
            shown = 0;
            if (i > 0) ImGui::Dummy(ImVec2(0.0f, 6.0f));
            // Header of the page: opens it
            const ImVec2 p = ImGui::GetCursorScreenPos();
            manual::Hit top;
            top.page = hit.page;
            if (ImGui::Selectable("##page", hit.page == page_, 0, ImVec2(w, 40.0f))) {
                if (hit.part == manual::Hit::Part::Page) chosen = &hit;
                else showPage(hit.page);
            }
            std::string path;
            for (const auto& g : pg.path) path += (path.empty() ? "" : " > ") + g;
            textEllipsis(dl, textFont(), 13.0f, ImVec2(p.x + 6.0f, p.y + 3.0f), w - 12.0f, muted, path);
            textEllipsis(dl, ImGui::GetFont(), 16.0f, ImVec2(p.x + 6.0f, p.y + 18.0f), w - 12.0f, text, pg.title);
        }
        if (hit.part != manual::Hit::Part::Page && shown < 6) {
            ++shown;
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const float h = hit.snippet.empty() ? 26.0f : 42.0f;
            if (ImGui::Selectable("##hit", false, 0, ImVec2(w, h))) chosen = &hit;
            dl->AddRectFilled(ImVec2(p.x + 8.0f, p.y + 4.0f), ImVec2(p.x + 10.0f, p.y + h - 4.0f),
                              theme::withAlpha(u32(pal.border_accent), 140));
            textEllipsis(dl, ImGui::GetFont(), 15.0f, ImVec2(p.x + 18.0f, p.y + 4.0f), w - 24.0f, u32(pal.text_info), hit.title);
            if (!hit.snippet.empty()) {
                textEllipsis(dl, textFont(), 14.0f, ImVec2(p.x + 18.0f, p.y + 22.0f), w - 24.0f, muted, hit.snippet);
            }
        }
        ImGui::PopID();
    }
    if (chosen) showHit(*chosen);
}

void ManualWindow::renderPage() {
    const Page& page = manual_.pages[static_cast<size_t>(page_)];
    const auto& pal = theme::pal();
    loadTexture(page);

    // Page Up / Down and the arrow keys scroll while the manual has the keyboard (they do not jog then)
    if (s_focused_) {
        const float step = ImGui::GetWindowHeight() * 0.85f;
        const float line = 52.0f;
        float by = 0.0f;
        if (ImGui::IsKeyPressed(ImGuiKey_PageDown)) by += step;
        if (ImGui::IsKeyPressed(ImGuiKey_PageUp)) by -= step;
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) by += line;
        if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) by -= line;
        if (by != 0.0f) ImGui::SetScrollY(std::clamp(ImGui::GetScrollY() + by, 0.0f, ImGui::GetScrollMaxY()));
    }
    if (scroll_frames_ > 0 && scroll_block_ < 0) ImGui::SetScrollY(0.0f);

    // Centered on a wide window
    const float avail = ImGui::GetContentRegionAvail().x;
    const float width = std::min(avail, kPageMaxWidth);
    const float indent = std::floor((avail - width) * 0.5f);
    if (indent > 0.0f) ImGui::Indent(indent);

    std::string path;
    for (const auto& g : page.path) path += (path.empty() ? "" : "   >   ") + g;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 p = ImGui::GetCursorScreenPos();
    textEllipsis(dl, textFont(), 14.0f, p, width, u32(pal.text_muted), path);
    dl->AddText(ImGui::GetFont(), 28.0f, ImVec2(p.x, p.y + 20.0f), u32(ImGui::GetStyleColorVec4(ImGuiCol_Text)), page.title.c_str());
    ImGui::Dummy(ImVec2(width, 64.0f));

    renderBlocks(page, 0, page.figure_at, width);
    if (texture_) renderFigure(page, width);
    renderBlocks(page, page.figure_at, page.blocks.size(), width);
    renderFooter(page, width);
    if (indent > 0.0f) ImGui::Unindent(indent);
    if (scroll_frames_ > 0) --scroll_frames_;
}

void ManualWindow::renderBlocks(const Page& page, size_t from, size_t to, float width) {
    using Kind = manual::Block::Kind;
    const auto& pal = theme::pal();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const RichText body = bodyText(&words_);
    const float text_w = std::min(width, 860.0f); // Longer lines are hard to read
    float term_w = 0.0f;
    bool  odd = false;

    for (size_t i = from; i < to; ++i) {
        const auto& b = page.blocks[i];
        const bool target = scroll_block_ == static_cast<int>(i);
        if (target && scroll_frames_ > 0) ImGui::SetScrollHereY(0.25f);
        ImVec2 p = ImGui::GetCursorScreenPos();
        float h = 0.0f, w = text_w, after = 0.0f;
        // More air between a list and what follows it (a heading brings its own)
        const bool list_ends = i + 1 < to && page.blocks[i + 1].kind != b.kind && page.blocks[i + 1].kind != Kind::Heading;
        dl->ChannelsSplit(2);
        dl->ChannelsSetCurrent(1);
        switch (b.kind) {
            case Kind::Heading: {
                const float top = i == from && from == 0 ? 0.0f : 16.0f;
                p.y += top;
                RichText t = body;
                t.size  = 19.0f;
                t.color = t.bold;
                // Headings in the semibold font
                h = t.draw(dl, p, width, "**" + b.text + "**");
                dl->AddLine(ImVec2(p.x, p.y + h + 3.0f), ImVec2(p.x + width, p.y + h + 3.0f), u32(pal.card_border));
                w = width;
                ImGui::Dummy(ImVec2(0.0f, top));
                after = 12.0f;
                break;
            }
            case Kind::Text:
                h = body.draw(dl, p, text_w, b.text);
                after = 10.0f;
                break;
            case Kind::Bullet:
                dl->AddCircleFilled(ImVec2(p.x + 9.0f, p.y + 11.0f), 2.5f, u32(pal.border_accent));
                h = body.draw(dl, ImVec2(p.x + 22.0f, p.y), text_w - 22.0f, b.text);
                after = list_ends ? 12.0f : 5.0f;
                break;
            case Kind::Step: {
                char n[8];
                std::snprintf(n, sizeof(n), "%d", b.number);
                const ImVec2 c(p.x + 13.0f, p.y + 12.0f);
                dl->AddCircleFilled(c, 12.0f, u32(pal.btn_primary));
                const ImVec2 ns = ImGui::GetFont()->CalcTextSizeA(14.0f, FLT_MAX, 0.0f, n);
                dl->AddText(ImGui::GetFont(), 14.0f, ImVec2(c.x - ns.x * 0.5f, c.y - ns.y * 0.5f), u32(theme::contrastText(pal.btn_primary)), n);
                h = std::max(26.0f, body.draw(dl, ImVec2(p.x + 36.0f, p.y + 1.0f), text_w - 36.0f, b.text));
                after = list_ends ? 12.0f : 8.0f;
                break;
            }
            case Kind::Definition: {
                // Term | description, as wide as the longest term of the list
                if (i == from || page.blocks[i - 1].kind != Kind::Definition) {
                    term_w = 0.0f;
                    odd = false;
                    for (size_t k = i; k < to && page.blocks[k].kind == Kind::Definition; ++k) {
                        RichText t = body;
                        // The width of one line: measured by the plain text, keys are padded
                        const std::string s = manual::plainText(page.blocks[k].title);
                        const float keys = static_cast<float>(std::count(page.blocks[k].title.begin(), page.blocks[k].title.end(), '`')) * 6.0f;
                        term_w = std::max(term_w, ImGui::GetFont()->CalcTextSizeA(t.size, FLT_MAX, 0.0f, s.c_str()).x + keys + 2.0f);
                    }
                    term_w = std::min(term_w, width * 0.34f);
                }
                const float pad = 10.0f, gap = 22.0f;
                w = width;
                const std::string term = b.title.find('`') == std::string::npos ? "**" + b.title + "**" : b.title;
                const float h1 = body.draw(dl, ImVec2(p.x + pad, p.y + 6.0f), term_w, term);
                const float h2 = body.draw(dl, ImVec2(p.x + pad + term_w + gap, p.y + 6.0f),
                                           std::min(width - pad * 2.0f - term_w - gap, 760.0f), b.text);
                h = std::max(h1, h2) + 10.0f;
                dl->ChannelsSetCurrent(0);
                if (odd) dl->AddRectFilled(p, ImVec2(p.x + width, p.y + h), theme::withAlpha(u32(pal.text_muted), 18), 4.0f);
                odd = !odd;
                if (i + 1 == to || page.blocks[i + 1].kind != Kind::Definition) after = 10.0f;
                break;
            }
            case Kind::Note:
            case Kind::Tip:
            case Kind::Warning: {
                const ImVec4 col = b.kind == Kind::Warning ? pal.text_warn : b.kind == Kind::Tip ? pal.text_ok : pal.text_info;
                const char* name = b.kind == Kind::Warning ? "Careful" : b.kind == Kind::Tip ? "Tip" : "Note";
                w = std::min(width, 900.0f);
                RichText t = body;
                dl->AddText(ImGui::GetFont(), 14.0f, ImVec2(p.x + 18.0f, p.y + 9.0f), u32(col), name);
                h = 28.0f + t.draw(dl, ImVec2(p.x + 18.0f, p.y + 28.0f), w - 34.0f, b.text) + 9.0f;
                dl->ChannelsSetCurrent(0);
                dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), theme::withAlpha(u32(col), 24), 6.0f);
                dl->AddRectFilled(p, ImVec2(p.x + 4.0f, p.y + h), u32(col), 6.0f, ImDrawFlags_RoundCornersLeft);
                after = 12.0f;
                break;
            }
        }
        if (target && ImGui::GetTime() < flash_until_) {
            const float k = std::min(1.0f, static_cast<float>(flash_until_ - ImGui::GetTime()));
            dl->ChannelsSetCurrent(0);
            dl->AddRectFilled(ImVec2(p.x - 6.0f, p.y - 3.0f), ImVec2(p.x + w + 6.0f, p.y + h + 3.0f),
                              theme::withAlpha(u32(pal.text_warn), static_cast<int>(46.0f * k)), 5.0f);
        }
        dl->ChannelsMerge();
        ImGui::Dummy(ImVec2(w, h + after - ImGui::GetStyle().ItemSpacing.y));
    }
}

void ManualWindow::renderFigure(const Page& page, float width) {
    const auto& pal = theme::pal();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const size_t n = page.callouts.size();
    const float dt = ImGui::GetIO().DeltaTime;
    const auto tw = static_cast<float>(texture_w_), th = static_cast<float>(texture_h_);

    // Labels on both sides of the screenshot; in a narrow window numbers on it and the labels as a list below
    constexpr float kGutter = 46.0f, kMinLabel = 176.0f, kMaxLabel = 300.0f;
    float scale = 1.0f;
    float label_w = (width - tw - kGutter * 2.0f) * 0.5f;
    if (label_w < kMinLabel) {
        scale = std::clamp((width - (kMinLabel + kGutter) * 2.0f) / tw, 0.8f, 1.0f);
        label_w = (width - tw * scale - kGutter * 2.0f) * 0.5f;
    }
    const bool beside = n > 0 && label_w >= kMinLabel - 1.0f;
    if (!beside) scale = std::min(1.0f, width / tw);
    label_w = std::min(label_w, kMaxLabel);
    const float img_w = std::floor(tw * scale), img_h = std::floor(th * scale);

    RichText text = bodyText(&words_);
    text.size = kLabelSize;
    constexpr float kPad = 11.0f, kGap = 10.0f;
    struct Label { ImVec2 pos, size; float run_y = 0.0f; };
    std::vector<Label> labels(n);
    const auto textHeight = [&](const manual::Callout& c, float w) {
        const float t = text.draw(nullptr, {}, w, "**" + c.title + "**");
        return t + (c.text.empty() ? 0.0f : text.draw(nullptr, {}, w, c.text) + 1.0f) + kPad * 2.0f - 4.0f;
    };

    float height = img_h;
    if (beside) {
        for (int side = 0; side < 2; ++side) {
            float sum = -kGap;
            for (size_t i = 0; i < n; ++i) {
                if (page.callouts[i].left != (side == 0)) continue;
                labels[i].size = ImVec2(label_w, textHeight(page.callouts[i], label_w - kPad * 2.0f - 3.0f));
                sum += labels[i].size.y + kGap;
            }
            height = std::max(height, sum);
        }
    }

    ImGui::Dummy(ImVec2(0.0f, 2.0f));
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 img(std::floor(origin.x + (width - img_w) * 0.5f), std::floor(origin.y + (height - img_h) * 0.5f));
    const ImVec2 img_end(img.x + img_w, img.y + img_h);
    const auto rectOf = [&](const manual::Callout& c) {
        return ImVec4(img.x + c.x * scale, img.y + c.y * scale, img.x + (c.x + c.w) * scale, img.y + (c.y + c.h) * scale);
    };

    if (beside) {
        // Each label as near to the height of its line as the others allow
        for (int side = 0; side < 2; ++side) {
            std::vector<size_t> order;
            for (size_t i = 0; i < n; ++i) {
                const auto& c = page.callouts[i];
                if (c.left != (side == 0)) continue;
                const ImVec4 r = rectOf(c);
                labels[i].run_y = c.anchor == manual::Callout::Anchor::Top      ? r.y - c.run * scale
                                  : c.anchor == manual::Callout::Anchor::Bottom ? r.w + c.run * scale
                                                                                : (r.y + r.w) * 0.5f;
                order.push_back(i);
            }
            std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return labels[a].run_y < labels[b].run_y; });
            float y = origin.y;
            for (size_t i : order) {
                y = std::max(y, labels[i].run_y - labels[i].size.y * 0.5f);
                labels[i].pos = ImVec2(side == 0 ? img.x - kGutter - label_w : img_end.x + kGutter, y);
                y += labels[i].size.y + kGap;
            }
            float bottom = origin.y + height;
            for (auto it = order.rbegin(); it != order.rend(); ++it) {
                labels[*it].pos.y = std::floor(std::min(labels[*it].pos.y, bottom - labels[*it].size.y));
                bottom = labels[*it].pos.y - kGap;
            }
        }
    }

    // The label or part under the mouse; of overlapping parts the smallest
    int hovered = -1;
    if (ImGui::IsWindowHovered()) {
        float best = FLT_MAX;
        for (size_t i = 0; i < n; ++i) {
            const ImVec4 r = rectOf(page.callouts[i]);
            const float area = (r.z - r.x) * (r.w - r.y);
            if (area < best && ImGui::IsMouseHoveringRect(ImVec2(r.x, r.y), ImVec2(r.z, r.w))) {
                best = area;
                hovered = static_cast<int>(i);
            }
            if (beside && ImGui::IsMouseHoveringRect(labels[i].pos, ImVec2(labels[i].pos.x + labels[i].size.x,
                                                                          labels[i].pos.y + labels[i].size.y))) {
                best = 0.0f;
                hovered = static_cast<int>(i);
            }
        }
    }
    if (!beside && hovered < 0) hovered = hovered_callout_; // The list below sets it
    hovered_callout_ = -1;
    if (hovered >= 0) pinned_callout_ = -1;
    const int active = hovered >= 0 ? hovered : pinned_callout_;
    if (active >= 0) spotlight_on_ = active;
    spotlight_ = std::clamp(spotlight_ + (active >= 0 ? dt : -dt) / 0.14f, 0.0f, 1.0f);
    const float light = easeOut(spotlight_);

    // Screenshot: shadow, rounded picture, frame
    for (int s = 3; s >= 1; --s) {
        const float o = static_cast<float>(s) * 4.0f;
        dl->AddRectFilled(ImVec2(img.x - o, img.y - o + 5.0f), ImVec2(img_end.x + o, img_end.y + o + 5.0f), IM_COL32(0, 0, 0, theme::isLight() ? 9 : 22), 8.0f + o);
    }
    dl->AddImageRounded(ImTextureRef(static_cast<ImTextureID>(texture_)), img, img_end, ImVec2(0, 0), ImVec2(1, 1), IM_COL32_WHITE, 8.0f);

    const ImU32 accent = u32(pal.border_accent);
    const ImU32 bright = IM_COL32(255, 196, 77, 255); // The chosen label: readable on both the picture and the page

    // The rest of the picture steps back while a part is chosen
    if (light > 0.0f && spotlight_on_ >= 0 && spotlight_on_ < static_cast<int>(n)) {
        const ImVec4 r = rectOf(page.callouts[static_cast<size_t>(spotlight_on_)]);
        const ImU32 dim = IM_COL32(6, 8, 12, static_cast<int>(150.0f * light));
        const float x0 = std::max(img.x, r.x - 3.0f), y0 = std::max(img.y, r.y - 3.0f);
        const float x1 = std::min(img_end.x, r.z + 3.0f), y1 = std::min(img_end.y, r.w + 3.0f);
        dl->AddRectFilled(img, ImVec2(img_end.x, y0), dim, 8.0f, ImDrawFlags_RoundCornersTop);
        dl->AddRectFilled(ImVec2(img.x, y1), img_end, dim, 8.0f, ImDrawFlags_RoundCornersBottom);
        dl->AddRectFilled(ImVec2(img.x, y0), ImVec2(x0, y1), dim);
        dl->AddRectFilled(ImVec2(x1, y0), ImVec2(img_end.x, y1), dim);
    }
    dl->AddRect(img, img_end, u32(pal.card_border), 8.0f, 0, 1.0f);

    // Lines and frames, the chosen one last (on top)
    std::vector<int> order;
    for (size_t i = 0; i < n; ++i) if (static_cast<int>(i) != spotlight_on_) order.push_back(static_cast<int>(i));
    if (spotlight_on_ >= 0 && spotlight_on_ < static_cast<int>(n)) order.push_back(spotlight_on_);
    for (const int i : order) {
        const auto& c = page.callouts[static_cast<size_t>(i)];
        const Label& l = labels[static_cast<size_t>(i)];
        const bool on = i == spotlight_on_ && spotlight_ > 0.0f;
        const float alpha = on ? 1.0f : 1.0f - 0.72f * light;
        const ImU32 col = fade(on ? theme::lerp(accent, bright, light) : accent, alpha);
        const ImU32 under = fade(IM_COL32(0, 0, 0, theme::isLight() ? 30 : 120), alpha);
        const float thick = on ? 1.6f + 0.6f * light : 1.6f;
        const ImVec4 r = rectOf(c);
        const float grow = c.framed ? 1.5f : 0.0f;
        const ImVec2 f0(r.x - grow, r.y - grow), f1(r.z + grow, r.w + grow);
        if (c.framed) {
            dl->AddRect(f0, f1, under, 5.0f, 0, thick + 2.0f);
            dl->AddRect(f0, f1, col, 5.0f, 0, thick);
        }

        if (!beside) {
            char num[8];
            std::snprintf(num, sizeof(num), "%d", i + 1);
            const ImVec2 at(c.left ? f0.x : f1.x, f0.y);
            const ImVec2 ns = ImGui::GetFont()->CalcTextSizeA(13.0f, FLT_MAX, 0.0f, num);
            dl->AddCircleFilled(at, 10.0f, col);
            dl->AddText(ImGui::GetFont(), 13.0f, ImVec2(at.x - ns.x * 0.5f, at.y - ns.y * 0.5f), IM_COL32(10, 14, 20, 255), num);
            continue;
        }

        // From the label an S through the gutter, then straight along the picture to the part
        const float dir = c.left ? 1.0f : -1.0f;
        const float label_x = c.left ? l.pos.x + l.size.x : l.pos.x;
        const float edge_x  = c.left ? img.x : img_end.x;
        const float label_y = std::clamp(l.run_y, l.pos.y + 16.0f, l.pos.y + l.size.y - 16.0f);
        const bool side = c.anchor == manual::Callout::Anchor::Side;
        const ImVec2 end = side ? ImVec2(c.left ? f0.x : f1.x, l.run_y)
                                : ImVec2((r.x + r.z) * 0.5f, c.anchor == manual::Callout::Anchor::Top ? f0.y : f1.y);
        const auto path = [&] {
            dl->PathLineTo(ImVec2(label_x, label_y));
            const float mid = (label_x + edge_x) * 0.5f;
            dl->PathBezierCubicCurveTo(ImVec2(mid, label_y), ImVec2(mid, l.run_y), ImVec2(edge_x, l.run_y));
            if (side) {
                dl->PathLineTo(end);
            } else {
                dl->PathLineTo(ImVec2(end.x - dir * 6.0f, l.run_y));
                dl->PathBezierQuadraticCurveTo(ImVec2(end.x, l.run_y), end);
            }
        };
        path();
        dl->PathStroke(under, 0, thick + 2.0f);
        path();
        dl->PathStroke(col, 0, thick);
        dl->AddCircleFilled(end, 4.6f, under);
        dl->AddCircleFilled(end, 3.4f, col);

        // Label
        const ImVec2 l1(l.pos.x + l.size.x, l.pos.y + l.size.y);
        dl->AddRectFilled(l.pos, l1, u32(pal.card_bg), 6.0f);
        if (on) dl->AddRectFilled(l.pos, l1, theme::withAlpha(bright, static_cast<int>(22.0f * light)), 6.0f);
        dl->AddRect(l.pos, l1, on ? fade(col, 0.8f) : fade(u32(pal.card_border), alpha), 6.0f);
        const float bar_x = c.left ? l1.x - 3.0f : l.pos.x;
        dl->AddRectFilled(ImVec2(bar_x, l.pos.y), ImVec2(bar_x + 3.0f, l1.y), col, 3.0f,
                          c.left ? ImDrawFlags_RoundCornersRight : ImDrawFlags_RoundCornersLeft);
        RichText t = text;
        t.alpha = on ? 1.0f : 1.0f - 0.5f * light;
        const ImVec2 at(l.pos.x + kPad + (c.left ? 0.0f : 3.0f), l.pos.y + kPad - 2.0f);
        const float w = label_w - kPad * 2.0f - 3.0f;
        const float used = t.draw(dl, at, w, "**" + c.title + "**");
        if (!c.text.empty()) t.draw(dl, ImVec2(at.x, at.y + used + 1.0f), w, c.text);
    }
    ImGui::Dummy(ImVec2(width, height + 14.0f));

    if (!beside) {
        for (size_t i = 0; i < n; ++i) {
            const auto& c = page.callouts[i];
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const float h = std::max(30.0f, textHeight(c, width - 48.0f));
            const bool on = static_cast<int>(i) == active;
            if (ImGui::IsWindowHovered() && ImGui::IsMouseHoveringRect(p, ImVec2(p.x + width, p.y + h))) {
                hovered_callout_ = static_cast<int>(i);
            }
            if (on) dl->AddRectFilled(p, ImVec2(p.x + width, p.y + h), theme::withAlpha(bright, 26), 6.0f);
            char num[8];
            std::snprintf(num, sizeof(num), "%zu", i + 1);
            const ImVec2 at(p.x + 18.0f, p.y + 20.0f);
            const ImVec2 ns = ImGui::GetFont()->CalcTextSizeA(14.0f, FLT_MAX, 0.0f, num);
            dl->AddCircleFilled(at, 11.0f, on ? bright : accent);
            dl->AddText(ImGui::GetFont(), 14.0f, ImVec2(at.x - ns.x * 0.5f, at.y - ns.y * 0.5f), IM_COL32(10, 14, 20, 255), num);
            const float used = text.draw(dl, ImVec2(p.x + 40.0f, p.y + kPad - 2.0f), width - 48.0f, "**" + c.title + "**");
            if (!c.text.empty()) text.draw(dl, ImVec2(p.x + 40.0f, p.y + kPad - 1.0f + used), width - 48.0f, c.text);
            ImGui::Dummy(ImVec2(width, h - ImGui::GetStyle().ItemSpacing.y));
        }
        ImGui::Dummy(ImVec2(0.0f, 8.0f));
    }
}

void ManualWindow::renderFooter(const Page& page, float width) {
    const auto& pal = theme::pal();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    int go = -1;
    if (!page.see.empty()) {
        ImGui::Dummy(ImVec2(0.0f, 10.0f));
        ImGui::TextColored(pal.text_muted, "See also");
        const float right = ImGui::GetCursorScreenPos().x + width;
        for (size_t i = 0; i < page.see.size(); ++i) {
            const int to = manual_.find(page.see[i]);
            if (to < 0) continue;
            const Page& other = manual_.pages[static_cast<size_t>(to)];
            const std::string label = (other.path.empty() ? "" : other.path.back() + ": ") + other.title;
            const float w = ImGui::CalcTextSize(label.c_str()).x + 32.0f;
            if (i > 0 && ImGui::GetItemRectMax().x + 8.0f + w <= right) ImGui::SameLine(0.0f, 8.0f);
            ImGui::PushID(static_cast<int>(i));
            if (ImGui::Button(label.c_str(), ImVec2(w, 30.0f))) go = to;
            ImGui::PopID();
        }
    }
    ImGui::Dummy(ImVec2(0.0f, 14.0f));
    const float w = (width - 12.0f) * 0.5f;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    for (int side = 0; side < 2; ++side) {
        const int to = page_ + (side == 0 ? -1 : 1);
        if (to < 0 || to >= static_cast<int>(manual_.pages.size())) continue;
        const Page& other = manual_.pages[static_cast<size_t>(to)];
        const ImVec2 p(origin.x + (side == 0 ? 0.0f : w + 12.0f), origin.y);
        ImGui::SetCursorScreenPos(p);
        if (ImGui::InvisibleButton(side == 0 ? "##ManualPrev" : "##ManualNext", ImVec2(w, 56.0f))) go = to;
        const bool hot = ImGui::IsItemHovered();
        const ImVec2 q(p.x + w, p.y + 56.0f);
        dl->AddRectFilled(p, q, u32(pal.card_bg), 6.0f);
        dl->AddRect(p, q, u32(hot ? pal.border_accent : pal.card_border), 6.0f);
        const char* head = side == 0 ? "Previous" : "Next";
        const auto place = [&](ImFont* f, float size, const char* s) {
            const float tw = f->CalcTextSizeA(size, FLT_MAX, 0.0f, s).x;
            return side == 0 ? p.x + 34.0f : q.x - 34.0f - tw;
        };
        dl->AddText(textFont(), 13.0f, ImVec2(place(textFont(), 13.0f, head), p.y + 9.0f), u32(pal.text_muted), head);
        dl->AddText(ImGui::GetFont(), 16.0f, ImVec2(place(ImGui::GetFont(), 16.0f, other.title.c_str()), p.y + 26.0f),
                    u32(ImGui::GetStyleColorVec4(ImGuiCol_Text)), other.title.c_str());
        const float ax = side == 0 ? p.x + 18.0f : q.x - 18.0f, ay = p.y + 28.0f, d = side == 0 ? 4.0f : -4.0f;
        const ImVec2 arrow[3] = {ImVec2(ax + d, ay - 7.0f), ImVec2(ax - d, ay), ImVec2(ax + d, ay + 7.0f)};
        dl->AddPolyline(arrow, 3, u32(pal.border_accent), 0, 2.0f);
    }
    ImGui::SetCursorScreenPos(ImVec2(origin.x, origin.y + 60.0f));
    ImGui::Dummy(ImVec2(width, 12.0f));
    if (go >= 0) showPage(go);
}

} // namespace rnr::ui
