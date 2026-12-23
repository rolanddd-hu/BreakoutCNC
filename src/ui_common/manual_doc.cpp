#include "ui_common/manual_doc.h"
#include "ui_common/settings_match.h"
#include "core/util/utf8_path.h"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>

namespace rnr::ui::manual {
namespace {

std::string trim(std::string_view s) {
    const auto a = s.find_first_not_of(" \t\r");
    if (a == std::string_view::npos) return {};
    return std::string(s.substr(a, s.find_last_not_of(" \t\r") - a + 1));
}

bool startsWith(std::string_view s, std::string_view prefix) { return s.substr(0, prefix.size()) == prefix; }

std::vector<std::string> split(std::string_view s, char sep, size_t max_parts) {
    std::vector<std::string> parts;
    while (parts.size() + 1 < max_parts) {
        const auto at = s.find(sep);
        if (at == std::string_view::npos) break;
        parts.push_back(trim(s.substr(0, at)));
        s.remove_prefix(at + 1);
    }
    parts.push_back(trim(s));
    return parts;
}

// "x,y,w,h | left|right [dot] [top|bottom [distance]] | title | text"
bool parseCallout(std::string_view s, Callout& c) {
    const auto parts = split(s, '|', 4);
    if (parts.size() != 4 || parts[2].empty()) return false;
    if (std::sscanf(parts[0].c_str(), "%f,%f,%f,%f", &c.x, &c.y, &c.w, &c.h) != 4) return false;
    auto where = searchWords(parts[1]);
    if (where.empty() || (where[0] != "left" && where[0] != "right")) return false;
    c.left = where[0] == "left";
    if (where.size() > 1 && where[1] == "dot") {
        c.framed = false;
        where.erase(where.begin() + 1);
    }
    if (where.size() > 1) {
        if (where[1] == "top") c.anchor = Callout::Anchor::Top;
        else if (where[1] == "bottom") c.anchor = Callout::Anchor::Bottom;
        else return false;
        if (where.size() > 2) c.run = static_cast<float>(std::atof(where[2].c_str()));
    }
    c.title = parts[2];
    c.text  = parts[3];
    return true;
}

bool loadPage(const std::string& file, Page& page, std::vector<std::string>& errors) {
    std::ifstream ifs(util::pathFromUtf8(file));
    if (!ifs) {
        errors.push_back(file + ": cannot be opened");
        return false;
    }
    std::string line;
    int line_no = 0, step = 0;
    std::string* open_text = nullptr; // A following line of plain text continues this one
    const auto add = [&](Block::Kind kind, std::string text, std::string title = {}) {
        step = kind == Block::Kind::Step ? step + 1 : 0;
        page.blocks.push_back({kind, std::move(title), std::move(text), step});
        open_text = kind == Block::Kind::Heading ? nullptr : &page.blocks.back().text;
    };
    while (std::getline(ifs, line)) {
        ++line_no;
        if (line_no == 1 && startsWith(line, "\xEF\xBB\xBF")) line.erase(0, 3);
        const std::string t = trim(line);
        const auto bad = [&](const char* what) {
            errors.push_back(file + ":" + std::to_string(line_no) + ": " + what);
            open_text = nullptr;
        };
        if (t.empty()) {
            open_text = nullptr;
        } else if (startsWith(t, "## ")) {
            add(Block::Kind::Heading, trim(t.substr(3)));
        } else if (startsWith(t, "# ")) {
            page.title = trim(t.substr(2));
            open_text = nullptr;
        } else if (startsWith(t, "keywords:")) {
            page.keywords = trim(t.substr(9));
            open_text = &page.keywords;
        } else if (startsWith(t, "see:")) {
            for (auto& id : split(t.substr(4), ',', 100)) {
                if (!id.empty()) page.see.push_back(std::move(id));
            }
            open_text = nullptr;
        } else if (startsWith(t, "image:")) {
            if (!page.image.empty()) bad("a page has one image");
            page.image = trim(t.substr(6));
            page.figure_at = page.blocks.size();
            open_text = nullptr;
        } else if (startsWith(t, "@ ")) {
            Callout c;
            if (page.image.empty()) {
                bad("a label before the image");
            } else if (!parseCallout(t.substr(2), c)) {
                bad("label is not: @ x,y,w,h | left or right [dot] [top or bottom] | title | text");
            } else {
                page.callouts.push_back(std::move(c));
                open_text = &page.callouts.back().text;
            }
        } else if (startsWith(t, "- ")) {
            add(Block::Kind::Bullet, trim(t.substr(2)));
        } else if (startsWith(t, "+ ")) {
            add(Block::Kind::Step, trim(t.substr(2)));
        } else if (startsWith(t, "= ")) {
            const auto parts = split(std::string_view(t).substr(2), '|', 2);
            if (parts.size() != 2) bad("entry is not: = term | description");
            else add(Block::Kind::Definition, parts[1], parts[0]);
        } else if (startsWith(t, "note:")) {
            add(Block::Kind::Note, trim(t.substr(5)));
        } else if (startsWith(t, "tip:")) {
            add(Block::Kind::Tip, trim(t.substr(4)));
        } else if (startsWith(t, "warning:")) {
            add(Block::Kind::Warning, trim(t.substr(8)));
        } else if (open_text) {
            *open_text += (open_text->empty() ? "" : " ") + t;
        } else {
            add(Block::Kind::Text, t);
        }
    }
    if (page.title.empty()) errors.push_back(file + ": no title (# ...)");
    return true;
}

std::string shorten(const std::string& s, size_t n) {
    if (s.size() <= n) return s;
    size_t cut = s.rfind(' ', n);
    if (cut == std::string::npos) cut = n;
    return s.substr(0, cut) + "...";
}

} // namespace

Manual Manual::load(const std::string& dir) {
    Manual m;
    m.dir = dir;
    const std::string index = dir + "/index.txt";
    std::ifstream ifs(util::pathFromUtf8(index));
    if (!ifs) {
        m.errors.push_back(index + ": cannot be opened");
        return m;
    }
    // Indented two spaces per level. "> Title" is a group, any other line a page
    std::string line;
    std::vector<std::string> groups;
    while (std::getline(ifs, line)) {
        const std::string t = trim(line);
        if (t.empty() || t[0] == '#') continue;
        size_t depth = line.find_first_not_of(' ') / 2;
        if (depth > groups.size()) {
            m.errors.push_back(index + ": \"" + t + "\" is indented too far");
            depth = groups.size();
        }
        groups.resize(depth);
        Node* parent = &m.root; // The last group on each level
        for (size_t i = 0; i < depth; ++i) {
            for (auto it = parent->children.rbegin(); it != parent->children.rend(); ++it) {
                if (it->page < 0) { parent = &*it; break; }
            }
        }
        Node node;
        if (startsWith(t, "> ")) {
            node.title = trim(t.substr(2));
            groups.push_back(node.title);
        } else {
            Page page;
            page.id = t;
            page.path = groups;
            if (!loadPage(dir + "/" + t + ".txt", page, m.errors)) continue;
            node.page = static_cast<int>(m.pages.size());
            m.pages.push_back(std::move(page));
        }
        parent->children.push_back(std::move(node));
    }
    std::error_code ec;
    for (const auto& p : m.pages) {
        if (!p.image.empty() && !std::filesystem::exists(util::pathFromUtf8(dir + "/images/" + p.image), ec)) {
            m.errors.push_back(p.id + ": image " + p.image + " is missing");
        }
        for (const auto& id : p.see) {
            if (m.find(id) < 0) m.errors.push_back(p.id + ": see: " + id + " does not exist");
        }
    }
    return m;
}

int Manual::find(std::string_view id) const {
    for (size_t i = 0; i < pages.size(); ++i) {
        if (pages[i].id == id) return static_cast<int>(i);
    }
    return -1;
}

bool isNameMark(std::string_view text, size_t i, bool open) {
    if (text[i] != '*') return false;
    if (open) return i > 0 && text[i - 1] != ' ';
    return i + 1 < text.size() && text[i + 1] != ' ' && (i == 0 || std::isalnum(static_cast<unsigned char>(text[i - 1])) == 0);
}

std::string plainText(std::string_view text) {
    std::string s;
    s.reserve(text.size());
    bool key = false, name = false;
    for (size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '`') { key = !key; continue; }
        if (key) { s += text[i]; continue; }
        if (text[i] == '*' && i + 1 < text.size() && text[i + 1] == '*') { ++i; continue; }
        if (isNameMark(text, i, name)) { name = !name; continue; }
        s += text[i];
    }
    return s;
}

std::vector<Hit> search(const Manual& manual, std::string_view query) {
    const auto words = searchWords(query);
    std::vector<Hit> hits;
    if (words.empty()) return hits;
    std::map<int, int> best; // Page -> its best score
    for (size_t p = 0; p < manual.pages.size(); ++p) {
        const Page& page = manual.pages[p];
        std::string around = page.title;
        for (const auto& g : page.path) around += " " + g;

        // Score: how well the entry's own title and text match; 0 = not at all
        const auto score = [&](const std::string& title, const std::string& text, int title_points, int text_points) {
            const std::string own = title + " " + text;
            if (matchesSearch(words, title)) return title_points;
            if (matchesSearch(words, own)) return text_points;
            if (!matchesSearch(words, own + " " + around)) return 0;
            for (const auto& w : words) {
                if (matchesSearch({w}, own)) return text_points / 2;
            }
            return 0;
        };
        const auto add = [&](Hit::Part part, size_t index, int points, std::string title, std::string snippet) {
            if (points <= 0) return;
            hits.push_back({static_cast<int>(p), part, index, points, std::move(title), std::move(snippet)});
            int& b = best[static_cast<int>(p)];
            b = std::max(b, points);
        };

        add(Hit::Part::Page, 0, score(page.title, page.keywords, 100, 50), page.title, {});
        for (size_t i = 0; i < page.callouts.size(); ++i) {
            const auto& c = page.callouts[i];
            const std::string text = plainText(c.text);
            add(Hit::Part::Callout, i, score(c.title, text, 80, 30), c.title, shorten(text, 90));
        }
        std::string heading = page.title;
        for (size_t i = 0; i < page.blocks.size(); ++i) {
            const auto& b = page.blocks[i];
            const std::string text = plainText(b.text);
            if (b.kind == Block::Kind::Heading) {
                heading = text;
                add(Hit::Part::Block, i, score(text, "", 60, 0), text, {});
            } else if (b.kind == Block::Kind::Definition) {
                const std::string term = plainText(b.title);
                add(Hit::Part::Block, i, score(term, text, 70, 25), term, shorten(text, 90));
            } else {
                add(Hit::Part::Block, i, score("", text, 0, 20), heading, shorten(text, 90));
            }
        }
    }
    std::stable_sort(hits.begin(), hits.end(), [&](const Hit& a, const Hit& b) {
        if (a.page != b.page) {
            const int sa = best[a.page], sb = best[b.page];
            return sa != sb ? sa > sb : a.page < b.page;
        }
        if ((a.part == Hit::Part::Page) != (b.part == Hit::Part::Page)) return a.part == Hit::Part::Page;
        return a.score > b.score;
    });
    return hits;
}

} // namespace rnr::ui::manual
