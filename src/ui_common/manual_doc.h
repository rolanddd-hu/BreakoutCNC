#pragma once
#include <string>
#include <string_view>
#include <vector>

// Contents of the user manual (F1): plain text files in resources/manual, described in resources/manual/README.md.
// No ImGui in here, so the files and the search can be tested.
namespace rnr::ui::manual {

// A label beside the screenshot with a line to a part of it
struct Callout {
    enum class Anchor { Side, Top, Bottom }; // Where the line meets the part
    float  x = 0, y = 0, w = 0, h = 0;       // The part, in pixels of the screenshot
    bool   left = true;                      // Label on the left or the right of the screenshot
    Anchor anchor = Anchor::Side;
    float run = 7.0f;                        // Top, Bottom: distance at which the line runs
    bool  framed = true;                     // false: only the end of the line, for parts a frame would cover
    std::string title;
    std::string text;
};

struct Block {
    enum class Kind { Text, Heading, Bullet, Step, Definition, Note, Tip, Warning };
    Kind kind = Kind::Text;
    std::string title; // Definition: the term
    std::string text;
    int number = 0;    // Step
};

struct Page {
    std::string id;                 // File name without .txt, for example "dro/position"
    std::string title;
    std::string keywords;           // Only for the search
    std::vector<std::string> path;  // Titles of the groups it is in
    std::string image;              // File in resources/manual/images, "" = none
    size_t figure_at = 0;           // The screenshot is drawn before this block
    std::vector<Callout> callouts;
    std::vector<Block> blocks;
    std::vector<std::string> see;   // Related pages
};

struct Node {
    std::string title; // Group
    int page = -1;     // Index in Manual::pages, -1 = group
    std::vector<Node> children;
};

struct Manual {
    std::string dir;
    std::vector<Page> pages; // In reading order
    Node root;
    std::vector<std::string> errors; // Mistakes in the files

    static Manual load(const std::string& dir);
    int find(std::string_view id) const;
};

struct Hit {
    enum class Part { Page, Callout, Block };
    int page = 0;
    Part part = Part::Page;
    size_t index = 0; // In Page::callouts or Page::blocks
    int score = 0;
    std::string title;
    std::string snippet;
};

// Is the `*` at i the start or the end of a *name* (a section or page)? `open`: already inside a name
bool isNameMark(std::string_view text, size_t i, bool open);
// Text without the **, * and ` marks
std::string plainText(std::string_view text);

// Every word must begin a word of the entry, its page title or the groups it is in; at least one must be in the entry
// itself. Best pages first, the hits of a page together.
std::vector<Hit> search(const Manual& manual, std::string_view query);

} // namespace rnr::ui::manual
