#include "CounterSnapshot.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <cwchar>
#include <iostream>
#include <string>
#include <thread>

#ifdef _WIN32
#include <shellapi.h>
#include <stdio.h>
#endif

namespace {

constexpr uint64_t kStaleMs = 300;

struct ReaderState {
    CounterMapping mapping;
    bool haveSample = false;
    bool live = false;
    CounterView view{};
    uint64_t ageMs = 0;

    void poll()
    {
        if (!mapping)
            mapping = CounterMapping::open();

        CounterView sample;
        if (!mapping || !readCounter(mapping.get(), sample)) {
            live = false;
            return;
        }

        view = sample;
        haveSample = true;
        const uint64_t now = counterMonoNs();
        ageMs = now >= view.monoNs ? (now - view.monoNs) / 1000000ull : 0;
        live = ageMs <= kStaleMs;
    }
};

int sampleOnce()
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    ReaderState state;
    while (std::chrono::steady_clock::now() < deadline) {
        state.poll();
        if (state.haveSample) {
            std::cout << "A=" << state.view.valueA
                      << " wraps=" << state.view.wraps
                      << " seq=" << state.view.seq
                      << " ageMs=" << state.ageMs << std::endl;
            return 0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::cerr << "累计进程未运行" << std::endl;
    return 1;
}

#ifdef _WIN32

struct ReaderWindow : ReaderState {
    HFONT titleFont = nullptr;
    HFONT valueFont = nullptr;
    HFONT textFont = nullptr;

    ReaderWindow()
    {
        titleFont = CreateFontW(-18, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
            DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
            DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei");
        valueFont = CreateFontW(-64, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE,
            DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
            DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei");
        textFont = CreateFontW(-16, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
            DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
            DEFAULT_PITCH | FF_DONTCARE, L"Microsoft YaHei");
    }

    ~ReaderWindow()
    {
        DeleteObject(titleFont);
        DeleteObject(valueFont);
        DeleteObject(textFont);
    }

    void paint(HDC hdc, RECT rect) const
    {
        FillRect(hdc, &rect, reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1));
        SetBkMode(hdc, TRANSPARENT);
        SetTextColor(hdc, GetSysColor(COLOR_WINDOWTEXT));

        RECT line = rect;
        line.left += 28;
        line.right -= 28;
        line.top += 24;

        SelectObject(hdc, titleFont);
        DrawTextW(hdc, L"数据 A", -1, &line, DT_LEFT | DT_SINGLELINE);
        line.top += 28;

        SelectObject(hdc, valueFont);
        const std::wstring number = haveSample ? std::to_wstring(view.valueA) : L"--";
        DrawTextW(hdc, number.c_str(), -1, &line, DT_LEFT | DT_SINGLELINE);
        line.top += 78;

        SelectObject(hdc, textFont);
        std::wstring meta = L"还没有读到共享内存";
        if (haveSample) {
            meta = L"已重新累加 " + std::to_wstring(view.wraps)
                + L" 次    序号 " + std::to_wstring(view.seq / 2)
                + L"    " + std::to_wstring(ageMs) + L" ms 前";
        }
        DrawTextW(hdc, meta.c_str(), -1, &line, DT_LEFT | DT_SINGLELINE | DT_END_ELLIPSIS);
        line.top += 32;

        const wchar_t* status = L"先启动 counter_writer。本窗口只读取，关闭它不会停止累计。";
        if (haveSample && live) {
            status = L"显示的是最新一拍。关闭本窗口只解除映射，counter_writer 继续累加。";
        } else if (haveSample) {
            status = L"累计进程已经没有新数据。上面保留最后一次读到的 A。";
        }
        RECT statusRect = line;
        statusRect.bottom = rect.bottom - 20;
        DrawTextW(hdc, status, -1, &statusRect, DT_LEFT | DT_WORDBREAK);
    }
};

ReaderWindow* windowState(HWND hwnd)
{
    return reinterpret_cast<ReaderWindow*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
}

LRESULT CALLBACK readerProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    switch (msg) {
    case WM_CREATE: {
        auto* state = new ReaderWindow();
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(state));
        SetTimer(hwnd, 1, 20, nullptr);
        return 0;
    }
    case WM_TIMER:
        if (ReaderWindow* state = windowState(hwnd)) {
            state->poll();
            InvalidateRect(hwnd, nullptr, FALSE);
        }
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(hwnd, &ps);
        RECT rect;
        GetClientRect(hwnd, &rect);
        if (ReaderWindow* state = windowState(hwnd))
            state->paint(hdc, rect);
        EndPaint(hwnd, &ps);
        return 0;
    }
    case WM_DESTROY:
        KillTimer(hwnd, 1);
        delete windowState(hwnd);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProcW(hwnd, msg, wParam, lParam);
    }
}

void attachParentConsole()
{
    if (!AttachConsole(ATTACH_PARENT_PROCESS))
        return;
    FILE* stream = nullptr;
#ifdef _MSC_VER
    freopen_s(&stream, "CONOUT$", "w", stdout);
    freopen_s(&stream, "CONOUT$", "w", stderr);
#else
    stream = freopen("CONOUT$", "w", stdout);
    stream = freopen("CONOUT$", "w", stderr);
#endif
    (void)stream;
}

int runWindow()
{
    const HINSTANCE instance = GetModuleHandleW(nullptr);
    WNDCLASSW windowClass{};
    windowClass.lpfnWndProc = readerProc;
    windowClass.hInstance = instance;
    windowClass.lpszClassName = L"WeldCellCounterReader";
    windowClass.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    windowClass.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
    RegisterClassW(&windowClass);

    HWND hwnd = CreateWindowExW(
        0,
        windowClass.lpszClassName,
        L"数据 A",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        440,
        280,
        nullptr,
        nullptr,
        instance,
        nullptr);
    if (!hwnd)
        return 1;

    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    MSG message;
    while (GetMessageW(&message, nullptr, 0, 0) > 0) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    return static_cast<int>(message.wParam);
}

#else

std::atomic<bool> gRun{true};

void onSignal(int)
{
    gRun.store(false, std::memory_order_relaxed);
}

int runConsole()
{
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    std::cout << "上位机只读取共享内存 " << counterMappingName()
              << "。Ctrl+C 关闭本程序，不会停止累计进程。" << std::endl;

    ReaderState state;
    while (gRun.load(std::memory_order_relaxed)) {
        state.poll();
        if (!state.haveSample) {
            std::cout << "\r等待累计进程...          " << std::flush;
        } else {
            std::cout << "\rA=" << state.view.valueA
                      << "  wraps=" << state.view.wraps
                      << "  seq=" << (state.view.seq / 2)
                      << "  ageMs=" << state.ageMs
                      << (state.live ? "  累计中" : "  已停止")
                      << "          " << std::flush;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::cout << std::endl;
    return 0;
}

#endif

}

#ifdef _WIN32

int WINAPI wWinMain(HINSTANCE, HINSTANCE, PWSTR, int)
{
    int argc = 0;
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    const bool once = argv != nullptr && argc > 1 && std::wcscmp(argv[1], L"--once") == 0;
    if (argv)
        LocalFree(argv);
    if (once) {
        attachParentConsole();
        return sampleOnce();
    }
    return runWindow();
}

#else

int main(int argc, char* argv[])
{
    if (argc > 1 && std::strcmp(argv[1], "--once") == 0)
        return sampleOnce();
    return runConsole();
}

#endif
