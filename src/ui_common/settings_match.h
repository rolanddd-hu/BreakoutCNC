#pragma once
#include <cctype>
#include <string>
#include <string_view>
#include <vector>

namespace rnr::ui {

// Lower-case words of a text: runs of letters and digits ("Steps/mm" -> "steps", "mm"; "$110" -> "110")
inline std::vector<std::string> searchWords(std::string_view text) {
    std::vector<std::string> words;
    std::string w;
    for (const char ch : text) {
        const unsigned char c = static_cast<unsigned char>(ch);
        if (std::isalnum(c) || c >= 0x80) {
            w += static_cast<char>(c < 0x80 ? std::tolower(c) : c);
        } else if (!w.empty()) {
            words.push_back(std::move(w));
            w.clear();
        }
    }
    if (!w.empty()) words.push_back(std::move(w));
    return words;
}

// True when every word of the query begins a word of the text ("accel" finds "Acceleration"), in any order. A plural
// also finds the singular ("limits" -> "limit"). An empty query matches everything.
inline bool matchesSearch(const std::vector<std::string>& query, std::string_view text) {
    if (query.empty()) return true;
    const auto words = searchWords(text);
    for (const auto& q : query) {
        bool found = false;
        for (const auto& w : words) {
            if (w.compare(0, q.size(), q) == 0 ||
                (w.size() >= 3 && q.size() == w.size() + 1 && q.back() == 's' && q.compare(0, w.size(), w) == 0)) {
                found = true;
                break;
            }
        }
        if (!found) return false;
    }
    return true;
}

} // namespace rnr::ui
