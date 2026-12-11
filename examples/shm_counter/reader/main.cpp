#include "MainWindow.h"

#include <QApplication>

#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>

namespace {

int sampleOnce()
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    CounterMapping mapping;
    CounterView view;
    while (std::chrono::steady_clock::now() < deadline) {
        if (!mapping)
            mapping = CounterMapping::open();
        if (mapping && readCounter(mapping.get(), view)) {
            const uint64_t now = counterMonoNs();
            const uint64_t ageMs = now >= view.monoNs ? (now - view.monoNs) / 1000000ull : 0;
            std::cout << "A=" << view.valueA
                      << " wraps=" << view.wraps
                      << " seq=" << view.seq
                      << " ageMs=" << ageMs << std::endl;
            return 0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::cerr << "累计进程未运行" << std::endl;
    return 1;
}

}

int main(int argc, char* argv[])
{
    if (argc > 1 && std::strcmp(argv[1], "--once") == 0)
        return sampleOnce();

    QApplication app(argc, argv);
    MainWindow window;
    window.show();
    return app.exec();
}
