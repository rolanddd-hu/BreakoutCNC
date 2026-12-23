#pragma once
#include <cstdint>
#include <string>
#include <functional>
#include "core/diagnostics.h"
#include "core/update/version_check.h"

struct GLFWwindow;
struct ImFont;

#include <memory>

namespace rnr::core {
enum class OperationMode : uint8_t;
}

namespace rnr::ui {

class UiRemote;
class ManualWindow;

class AppWindow {
public:
    AppWindow(const std::string& title, int width = 1440, int height = 900);
    ~AppWindow();

    AppWindow(const AppWindow&) = delete;
    AppWindow& operator=(const AppWindow&) = delete;

    bool isValid() const noexcept { return window_ != nullptr; }

    // Test-only: operate the UI from a command file (see ui_remote.h). Call before runLoop().
    void enableUiRemote(const std::string& dir);

    // Runs the 60Hz main UI render loop until the window is closed
    int runLoop(const std::function<void()>& render_callback);

    // Get or restore window geometry for persistent settings
    void setWindowGeometry(int x, int y, int width, int height, bool maximized);
    void getWindowGeometry(int& out_x, int& out_y, int& out_width, int& out_height, bool& out_maximized) const;

    // Fullscreen / Windowed mode toggling
    bool isFullscreen() const noexcept { return is_fullscreen_; }
    void setFullscreen(bool fullscreen);
    void toggleFullscreen();

    // Layout mode (Full / Minimal) selector for title bar
    void setMinimalLayout(bool* minimal_layout, std::function<void(bool)> on_changed = nullptr) {
        minimal_layout_ptr_ = minimal_layout;
        on_minimal_layout_changed_ = std::move(on_changed);
    }

    // Dark / light theme button in the title bar; called with true when the light theme was selected
    void setOnThemeChanged(std::function<void(bool)> on_changed) { on_theme_changed_ = std::move(on_changed); }
    // True while nothing on screen changes by itself (machine at rest, no camera): after a second without input the
    // window then draws ~15 frames per second instead of 60, and wakes at once on any input
    void setIdlePredicate(std::function<bool()> may_idle) { may_idle_ = std::move(may_idle); }

    // Operation mode (Plasma / Laser) selector for title bar
    void setOperationMode(core::OperationMode* operation_mode, std::function<void(core::OperationMode)> on_changed = nullptr) {
        operation_mode_ptr_ = operation_mode;
        on_operation_mode_changed_ = std::move(on_changed);
    }

    // Window close interception (e.g. prompt if cycle is currently running)
    void setCloseInterceptor(std::function<bool()> can_close_predicate,
                             std::function<void()> on_close_blocked);
    void setOnCloseCallback(std::function<void()> on_close) { on_close_callback_ = std::move(on_close); }
    void closeWindow() noexcept;

    // A file dropped onto the window (UTF-8 path, see core/util/utf8_path.h)
    void setOnFileDropped(std::function<void(const std::string&)> on_drop) { on_file_dropped_ = std::move(on_drop); }

    const std::string& getTitle() const noexcept { return title_; }
    void setTitle(const std::string& title);

    // Monospace fonts for the G-code list and the DRO
    static ImFont* getGCodeFont() noexcept { return s_gcode_font_; }
    static ImFont* getDroFont() noexcept { return s_dro_font_; }
    // Regular weight for longer texts (user manual); null = use the UI font
    static ImFont* getTextFont() noexcept { return s_text_font_; }

private:
    void renderCustomTitleBar();
    void renderPerfOverlay(); // F12: frame time breakdown

    // F12 performance overlay statistics
    int    perf_frames_in_second_ = 0;
    double perf_second_start_s_   = 0.0;
    int    perf_fps_              = 0;
    bool   perf_overlay_visible_  = false;
    core::diag::Counter::Snapshot perf_read_wait_{}, perf_tick_hold_{}, perf_usb_write_{}; // last completed second

    GLFWwindow* window_ = nullptr;
    std::shared_ptr<UiRemote> ui_remote_;
    std::shared_ptr<ManualWindow> manual_; // F1
    std::function<bool()>     may_idle_;
    std::string title_;
    std::function<bool()> can_close_predicate_;
    std::function<void()> on_close_blocked_;
    std::function<void()> on_close_callback_;
    std::function<void(const std::string&)> on_file_dropped_;
    static ImFont* s_gcode_font_;
    static ImFont* s_dro_font_;
    static ImFont* s_text_font_;

    // Layout mode (Full / Minimal) selector in title bar
    bool* minimal_layout_ptr_ = nullptr;
    std::function<void(bool)> on_minimal_layout_changed_;

    std::function<void(bool)> on_theme_changed_;

    // Operation mode (Plasma / Laser) selector in title bar
    core::OperationMode* operation_mode_ptr_ = nullptr;
    std::function<void(core::OperationMode)> on_operation_mode_changed_;

    core::UpdateChecker update_checker_; // Newer release on GitHub, shown in the title bar

    // Fullscreen and window geometry tracking
    bool is_fullscreen_ = false;
    int saved_window_x_ = 100;
    int saved_window_y_ = 100;
    int saved_window_w_ = 1440;
    int saved_window_h_ = 900;
    bool saved_was_maximized_ = false;
};

} // namespace rnr::ui
