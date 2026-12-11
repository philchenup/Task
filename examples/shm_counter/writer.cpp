#include "CounterSnapshot.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

namespace {
std::atomic<bool> gRun{true};

void onSignal(int)
{
    gRun.store(false, std::memory_order_relaxed);
}
}

int main()
{
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    CounterMapping mapping = CounterMapping::create();
    if (!mapping) {
        std::cerr << "无法创建共享内存 " << counterMappingName() << std::endl;
        return 1;
    }

    std::cout << "累计进程已启动，共享内存 " << counterMappingName() << std::endl;
    std::cout << "A 每 10 ms 加 1，到 1000 后回到 0。关闭上位机不会停止本进程。" << std::endl;

    uint32_t value = 0;
    uint32_t wraps = 0;
    while (gRun.load(std::memory_order_relaxed)) {
        if (value >= 1000) {
            value = 0;
            ++wraps;
        } else {
            ++value;
        }
        publishCounter(mapping.get(), value, wraps);
        if (value == 1000) {
            std::cout << "A=1000，下一拍回到 0，这是第 " << (wraps + 1) << " 轮" << std::endl;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::cout << "累计进程退出。A=" << value << " 已重新累加 " << wraps << " 次" << std::endl;
    return 0;
}
