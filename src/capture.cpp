#include "slam/capture.h"
#include <algorithm>
#include <cmath>
#include <cwctype>

namespace slam {

Capture::Capture()
    : source_(Source::Video), start_time_(std::chrono::steady_clock::now()) {}
Capture::~Capture() = default;

bool Capture::postprocess(cv::Mat& frame) {
    if (frame.empty()) return false;
    if (!target_.empty() && (target_.width > 0 && target_.height > 0) &&
        (frame.cols != target_.width || frame.rows != target_.height)) {
        cv::resize(frame, frame, target_, 0, 0, cv::INTER_AREA);
    }
    size_ = cv::Size(frame.cols, frame.rows);
    return true;
}

bool Capture::readFrame(VideoFrame& frame) {
    frame = VideoFrame{};
    if (!read(frame.image)) return false;
    frame.frame_index = frame_index_;
    frame.timestamp = frameTimestamp(frame.frame_index);
    ++frame_index_;
    return true;
}

double Capture::frameTimestamp(int) const {
    const auto elapsed =
        std::chrono::steady_clock::now() - start_time_;
    return std::chrono::duration<double>(elapsed).count();
}

// ---------------------------------------------------------------------------
// VideoFileCapture
// ---------------------------------------------------------------------------
VideoFileCapture::VideoFileCapture(const std::string& path) : path_(path) {
    source_ = Source::Video;
}

bool VideoFileCapture::init() {
    cap_.open(path_);
    if (!cap_.isOpened()) return false;
    fps_ = cap_.get(cv::CAP_PROP_FPS);
    frame_count_ = (int)cap_.get(cv::CAP_PROP_FRAME_COUNT);
    return true;
}

void VideoFileCapture::release() {
    cap_.release();
    frame_count_ = 0;
    fps_ = 0.0;
    last_timestamp_ = 0.0;
    frame_index_ = 0;
}

bool VideoFileCapture::read(cv::Mat& frame) {
    if (!cap_.isOpened()) return false;
    if (!cap_.read(frame)) return false;
    const double pos_ms = cap_.get(cv::CAP_PROP_POS_MSEC);
    if (std::isfinite(pos_ms) && pos_ms > 0.0) {
        last_timestamp_ = pos_ms / 1000.0;
    } else if (fps_ > 0.0) {
        last_timestamp_ = (double)frame_index_ / fps_;
    } else {
        last_timestamp_ = 0.0;
    }
    return postprocess(frame);
}

bool VideoFileCapture::seek(int frame_index) {
    if (!cap_.isOpened() || frame_index < 0) return false;
    if (!cap_.set(cv::CAP_PROP_POS_FRAMES, (double)frame_index)) return false;
    frame_index_ = frame_index;
    last_timestamp_ = fps_ > 0.0 ? (double)frame_index / fps_ : 0.0;
    return true;
}

double VideoFileCapture::frameTimestamp(int frame_index) const {
    if (last_timestamp_ > 0.0) return last_timestamp_;
    if (fps_ > 0.0) return (double)frame_index / fps_;
    return Capture::frameTimestamp(frame_index);
}

#ifdef _WIN32
// ---------------------------------------------------------------------------
// BitbltCapture
// ---------------------------------------------------------------------------
namespace {

std::wstring lowerCase(std::wstring s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](wchar_t c) { return (wchar_t)std::towlower(c); });
    return s;
}

struct WindowSearch {
    const std::wstring& needle;
    HWND hwnd = nullptr;
};

BOOL CALLBACK findWindowProc(HWND hwnd, LPARAM lparam) {
    auto* search = reinterpret_cast<WindowSearch*>(lparam);
    if (!IsWindowVisible(hwnd)) return TRUE;

    const int len = GetWindowTextLengthW(hwnd);
    if (len <= 0) return TRUE;

    std::wstring title((size_t)len + 1, L'\0');
    const int got = GetWindowTextW(hwnd, title.data(), len + 1);
    if (got <= 0) return TRUE;
    title.resize((size_t)got);

    if (lowerCase(title).find(lowerCase(search->needle)) != std::wstring::npos) {
        search->hwnd = hwnd;
        return FALSE;
    }
    return TRUE;
}

void enableDpiAwareness() {
    static bool attempted = false;
    if (attempted) return;
    attempted = true;

    using SetDpiAwarenessContextFn = BOOL(WINAPI*)(HANDLE);
    HMODULE user32 = GetModuleHandleW(L"user32.dll");
    auto set_context = reinterpret_cast<SetDpiAwarenessContextFn>(
        GetProcAddress(user32, "SetProcessDpiAwarenessContext"));

    // DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2
    HANDLE per_monitor_v2 =
        reinterpret_cast<HANDLE>(static_cast<LONG_PTR>(-4));
    if (set_context && set_context(per_monitor_v2)) return;

    SetProcessDPIAware();
}

} // namespace

BitbltCapture::BitbltCapture(const std::wstring& title, int max_w, int max_h)
    : title_(title), max_w_(max_w), max_h_(max_h) {
    source_ = Source::Bitblt;
}

BitbltCapture::~BitbltCapture() {
    release();
}

bool BitbltCapture::findWindow() {
    if (title_.empty()) {
        hwnd_ = GetForegroundWindow();
        return hwnd_ != nullptr;
    }

    hwnd_ = FindWindowW(nullptr, title_.c_str());
    if (hwnd_) return true;

    WindowSearch search{title_};
    EnumWindows(findWindowProc, reinterpret_cast<LPARAM>(&search));
    hwnd_ = search.hwnd;
    return hwnd_ != nullptr;
}

bool BitbltCapture::init() {
    enableDpiAwareness();
    if (!findWindow()) return false;
    return true;
}

void BitbltCapture::release() {
    if (bmp_) { DeleteObject(bmp_); bmp_ = nullptr; }
    if (mem_dc_) { DeleteDC(mem_dc_); mem_dc_ = nullptr; }
    hwnd_ = nullptr;
    bmp_width_ = 0;
    bmp_height_ = 0;
    dib_.release();
}

bool BitbltCapture::read(cv::Mat& frame) {
    if (!hwnd_ || !IsWindow(hwnd_)) {
        // Never silently switch away from a captured foreground window.
        if (title_.empty() || !findWindow()) return false;
    }

    if (IsIconic(hwnd_)) return false;

    RECT rc;
    if (!GetClientRect(hwnd_, &rc)) return false;
    const int cw = rc.right - rc.left;
    const int ch = rc.bottom - rc.top;
    if (cw <= 0 || ch <= 0) return false;

    POINT origin{0, 0};
    if (!ClientToScreen(hwnd_, &origin)) return false;

    HDC screen = GetDC(nullptr);
    if (!screen) return false;

    if (!bmp_ || !mem_dc_ || cw != bmp_width_ || ch != bmp_height_) {
        if (bmp_) { DeleteObject(bmp_); bmp_ = nullptr; }
        if (mem_dc_) { DeleteDC(mem_dc_); mem_dc_ = nullptr; }

        bmp_ = CreateCompatibleBitmap(screen, cw, ch);
        mem_dc_ = CreateCompatibleDC(screen);
        if (!bmp_ || !mem_dc_) {
            if (bmp_) { DeleteObject(bmp_); bmp_ = nullptr; }
            if (mem_dc_) { DeleteDC(mem_dc_); mem_dc_ = nullptr; }
            ReleaseDC(nullptr, screen);
            return false;
        }
        bmp_width_ = cw;
        bmp_height_ = ch;
        dib_.create(ch, cw, CV_8UC4);
    }

    HGDIOBJ old = SelectObject(mem_dc_, bmp_);
    const BOOL copied = BitBlt(mem_dc_, 0, 0, cw, ch, screen,
                               origin.x, origin.y, SRCCOPY | CAPTUREBLT);
    SelectObject(mem_dc_, old);
    if (!copied) {
        ReleaseDC(nullptr, screen);
        return false;
    }

    BITMAPINFO bmi{};
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = cw;
    bmi.bmiHeader.biHeight = -ch;
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;

    const int rows = GetDIBits(screen, bmp_, 0, (UINT)ch, dib_.data,
                               &bmi, DIB_RGB_COLORS);
    ReleaseDC(nullptr, screen);
    if (rows != ch) return false;

    cv::cvtColor(dib_, frame, cv::COLOR_BGRA2BGR);

    if (max_w_ > 0 && max_h_ > 0) {
        double s = std::min((double)max_w_ / frame.cols, (double)max_h_ / frame.rows);
        if (s < 1.0) cv::resize(frame, frame, cv::Size(), s, s, cv::INTER_AREA);
    }
    return postprocess(frame);
}
#endif // _WIN32

} // namespace slam
