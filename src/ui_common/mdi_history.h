#pragma once
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace rnr::ui {

// Commands entered in the MDI field, for the Up / Down keys. Kept until the application is closed.
class MdiHistory {
public:
    static constexpr size_t kMaxEntries = 100;

    // A command was sent (also a refused one: it can be recalled and corrected). Ends browsing.
    void add(const std::string& command) {
        const size_t b = command.find_first_not_of(" \t");
        pos_.reset();
        draft_.clear();
        if (b == std::string::npos) return;
        const std::string text = command.substr(b, command.find_last_not_of(" \t") - b + 1);
        if (!entries_.empty() && entries_.back() == text) return;
        entries_.push_back(text);
        if (entries_.size() > kMaxEntries) entries_.erase(entries_.begin());
    }

    // Up: one command back. `current` is the text in the field; the first step keeps it for the way back.
    std::optional<std::string> previous(const std::string& current) {
        size_t pos = pos_.value_or(entries_.size());
        if (!pos_) {
            // A refused command is still in the field: do not offer the same text again
            if (pos > 0 && entries_[pos - 1] == current) --pos;
        }
        if (pos == 0) return std::nullopt;
        if (!pos_) draft_ = current;
        pos_ = pos - 1;
        return entries_[*pos_];
    }

    // Down: one command forward, and past the newest one the text that was being typed
    std::optional<std::string> next() {
        if (!pos_) return std::nullopt;
        if (*pos_ + 1 < entries_.size()) {
            pos_ = *pos_ + 1;
            return entries_[*pos_];
        }
        pos_.reset();
        return std::move(draft_);
    }

    size_t size() const noexcept { return entries_.size(); }

private:
    std::vector<std::string> entries_; // Oldest first
    std::optional<size_t>    pos_;     // Entry shown in the field, empty while typing a new command
    std::string              draft_;
};

} // namespace rnr::ui
