#include "viewer/viewer_window.h"
#include <algorithm>
#include <cctype>
#include <deque>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace slam {

struct ViewerWindow::Impl {
#ifdef _WIN32
    HWND hwnd = nullptr;
    cv::Mat frame;
    std::deque<char> keys;
    bool close_requested = false;
    int width = 0;
    int height = 0;
#else
    bool close_requested = true;
#endif
};

namespace {

#ifdef _WIN32

constexpr wchar_t kWindowClassName[] = L"GSLAMViewerWindow";

LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wparam,
                            LPARAM lparam);

std::string lastErrorMessage(DWORD code) {
    LPSTR buffer = nullptr;
    const DWORD size = FormatMessageA(
        FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM |
            FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr, code, 0, reinterpret_cast<LPSTR>(&buffer), 0, nullptr);
    std::string message;
    if (size > 0 && buffer) {
        message.assign(buffer, size);
        while (!message.empty() &&
               (message.back() == '\r' || message.back() == '\n')) {
            message.pop_back();
        }
    } else {
        message = "Win32 error " + std::to_string(code);
    }
    if (buffer) LocalFree(buffer);
    return message;
}

bool ensureWindowClass() {
    static bool registered = false;
    if (registered) return true;

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = windowProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hIcon = LoadIconW(nullptr, reinterpret_cast<LPCWSTR>(IDI_APPLICATION));
    wc.hCursor = LoadCursorW(nullptr, reinterpret_cast<LPCWSTR>(IDC_ARROW));
    wc.hbrBackground = reinterpret_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    wc.lpszClassName = kWindowClassName;
    if (RegisterClassExW(&wc) != 0) {
        registered = true;
        return true;
    }
    registered = GetLastError() == ERROR_CLASS_ALREADY_EXISTS;
    return registered;
}

void paintWindow(ViewerWindow::Impl* impl) {
    PAINTSTRUCT ps{};
    HDC hdc = BeginPaint(impl->hwnd, &ps);
    RECT client{};
    GetClientRect(impl->hwnd, &client);
    const int client_w = std::max(1, static_cast<int>(client.right - client.left));
    const int client_h = std::max(1, static_cast<int>(client.bottom - client.top));

    HDC mem_dc = CreateCompatibleDC(hdc);
    HBITMAP mem_bitmap = CreateCompatibleBitmap(hdc, client_w, client_h);
    HGDIOBJ old_bitmap = SelectObject(mem_dc, mem_bitmap);
    HBRUSH background = static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    FillRect(mem_dc, &client, background);

    if (!impl->frame.empty() && impl->frame.type() == CV_8UC3) {
        const cv::Mat frame =
            impl->frame.isContinuous() ? impl->frame : impl->frame.clone();
        const double scale = std::min(
            static_cast<double>(client_w) / frame.cols,
            static_cast<double>(client_h) / frame.rows);
        const int dst_w = std::max(1, static_cast<int>(frame.cols * scale));
        const int dst_h = std::max(1, static_cast<int>(frame.rows * scale));
        const int dst_x = (client_w - dst_w) / 2;
        const int dst_y = (client_h - dst_h) / 2;

        BITMAPINFO bmi{};
        bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bmi.bmiHeader.biWidth = frame.cols;
        bmi.bmiHeader.biHeight = -frame.rows;
        bmi.bmiHeader.biPlanes = 1;
        bmi.bmiHeader.biBitCount = 24;
        bmi.bmiHeader.biCompression = BI_RGB;

        SetStretchBltMode(mem_dc, HALFTONE);
        SetBrushOrgEx(mem_dc, 0, 0, nullptr);
        StretchDIBits(mem_dc, dst_x, dst_y, dst_w, dst_h, 0, 0, frame.cols,
                      frame.rows, frame.data, &bmi, DIB_RGB_COLORS, SRCCOPY);
    } else {
        RECT text_rect = client;
        SetBkMode(mem_dc, TRANSPARENT);
        SetTextColor(mem_dc, RGB(180, 186, 198));
        DrawTextW(mem_dc, L"WAITING FOR SLAM DATA", -1, &text_rect,
                  DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }

    BitBlt(hdc, 0, 0, client_w, client_h, mem_dc, 0, 0, SRCCOPY);
    SelectObject(mem_dc, old_bitmap);
    DeleteObject(mem_bitmap);
    DeleteDC(mem_dc);
    EndPaint(impl->hwnd, &ps);
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wparam,
                            LPARAM lparam) {
    ViewerWindow::Impl* impl = reinterpret_cast<ViewerWindow::Impl*>(
        GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (message == WM_NCCREATE) {
        const auto* create = reinterpret_cast<CREATESTRUCTW*>(lparam);
        impl = static_cast<ViewerWindow::Impl*>(create->lpCreateParams);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA,
                          reinterpret_cast<LONG_PTR>(impl));
        if (impl) impl->hwnd = hwnd;
        return TRUE;
    }
    if (impl) {
        switch (message) {
        case WM_ERASEBKGND:
            return 1;
        case WM_SIZE:
            if (impl->hwnd) InvalidateRect(impl->hwnd, nullptr, FALSE);
            return 0;
        case WM_PAINT:
            paintWindow(impl);
            return 0;
        case WM_KEYDOWN:
            switch (wparam) {
            case VK_SPACE:
                impl->keys.push_back(' ');
                break;
            case VK_ESCAPE:
                impl->keys.push_back('q');
                break;
            case 'P':
            case 'R':
            case 'C':
            case 'Q':
                impl->keys.push_back(
                    static_cast<char>(std::tolower(static_cast<int>(wparam))));
                break;
            default:
                break;
            }
            return 0;
        case WM_CLOSE:
            impl->close_requested = true;
            return 0;
        case WM_DESTROY:
            impl->hwnd = nullptr;
            impl->close_requested = true;
            return 0;
        default:
            break;
        }
    }
    return DefWindowProcW(hwnd, message, wparam, lparam);
}

#endif // _WIN32

} // namespace

ViewerWindow::ViewerWindow() = default;

ViewerWindow::~ViewerWindow() {
    close();
}

bool ViewerWindow::create(const std::string& title, int width, int height,
                          std::string* error) {
#ifdef _WIN32
    if (impl_ && impl_->hwnd) return true;
    if (impl_) {
        delete impl_;
        impl_ = nullptr;
    }
    if (!ensureWindowClass()) {
        if (error) *error = "failed to register viewer window class";
        return false;
    }
    width = std::clamp(width, 320, 4096);
    height = std::clamp(height, 240, 4096);
    const int title_size = MultiByteToWideChar(
        CP_UTF8, 0, title.c_str(), static_cast<int>(title.size()), nullptr, 0);
    std::wstring wide_title;
    if (title_size > 0) {
        wide_title.resize(static_cast<size_t>(title_size));
        MultiByteToWideChar(CP_UTF8, 0, title.c_str(), static_cast<int>(title.size()),
                            wide_title.data(), title_size);
    } else {
        wide_title = L"GSLAM Viewer";
    }

    impl_ = new Impl();
    impl_->width = width;
    impl_->height = height;
    const DWORD style = WS_OVERLAPPEDWINDOW;
    RECT rect{0, 0, width, height};
    AdjustWindowRectEx(&rect, style, FALSE, 0);
    impl_->hwnd = CreateWindowExW(
        0, kWindowClassName, wide_title.c_str(), style, CW_USEDEFAULT,
        CW_USEDEFAULT, rect.right - rect.left, rect.bottom - rect.top, nullptr,
        nullptr, GetModuleHandleW(nullptr), impl_);
    if (!impl_->hwnd) {
        const DWORD code = GetLastError();
        const std::string message = lastErrorMessage(code);
        delete impl_;
        impl_ = nullptr;
        if (error) *error = "CreateWindowExW failed: " + message;
        return false;
    }
    ShowWindow(impl_->hwnd, SW_SHOWNORMAL);
    UpdateWindow(impl_->hwnd);
    return true;
#else
    (void)title;
    (void)width;
    (void)height;
    if (error) *error = "native viewer window is only supported on Windows";
    return false;
#endif
}

void ViewerWindow::close() {
    if (!impl_) return;
#ifdef _WIN32
    if (impl_->hwnd) {
        HWND hwnd = impl_->hwnd;
        impl_->close_requested = true;
        DestroyWindow(hwnd);
    }
#endif
    delete impl_;
    impl_ = nullptr;
}

bool ViewerWindow::isOpen() const {
#ifdef _WIN32
    return impl_ && impl_->hwnd != nullptr && !impl_->close_requested;
#else
    return false;
#endif
}

bool ViewerWindow::pumpEvents() {
    if (!impl_) return false;
#ifdef _WIN32
    MSG message{};
    while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
        if (message.message == WM_QUIT) {
            impl_->close_requested = true;
            continue;
        }
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    return impl_->hwnd != nullptr && !impl_->close_requested;
#else
    return false;
#endif
}

void ViewerWindow::present(const cv::Mat& frame) {
    if (!impl_ || frame.empty()) return;
#ifdef _WIN32
    if (!impl_->hwnd || impl_->close_requested) return;
    impl_->frame = frame;
    InvalidateRect(impl_->hwnd, nullptr, FALSE);
    UpdateWindow(impl_->hwnd);
#else
    (void)frame;
#endif
}

bool ViewerWindow::pollKey(char& key) {
    if (!impl_) return false;
#ifdef _WIN32
    if (impl_->keys.empty()) return false;
    key = impl_->keys.front();
    impl_->keys.pop_front();
    return true;
#else
    (void)key;
    return false;
#endif
}

bool ViewerWindow::closeRequested() const {
    return !impl_ || impl_->close_requested;
}

} // namespace slam
