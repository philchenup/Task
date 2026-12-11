#pragma once

// 累计进程写入、Qt 上位机读取的那一块共享内存。
// 上位机只映射这块内存，不参与累加。关闭上位机时解除映射，不删除这块内存。

#include <atomic>
#include <cstdint>
#include <new>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#endif

// seq 为偶数表示 valueA / wraps / monoNs 是同一拍写完的。
// 写的时候先把 seq 改成奇数，写完三个字段，再改成下一个偶数。
// 读的时候两头看见的 seq 相同，这一拍才采用。
struct CounterSnapshot {
    std::atomic<uint64_t> seq;
    std::atomic<uint64_t> monoNs;
    std::atomic<uint32_t> valueA;
    std::atomic<uint32_t> wraps;
};

static_assert(std::atomic<uint64_t>::is_always_lock_free);
static_assert(std::atomic<uint32_t>::is_always_lock_free);

struct CounterView {
    uint64_t seq = 0;
    uint64_t monoNs = 0;
    uint32_t valueA = 0;
    uint32_t wraps = 0;
};

inline uint64_t counterMonoNs()
{
#ifdef _WIN32
    LARGE_INTEGER counter;
    LARGE_INTEGER freq;
    QueryPerformanceCounter(&counter);
    QueryPerformanceFrequency(&freq);
    const uint64_t ticks = static_cast<uint64_t>(counter.QuadPart);
    const uint64_t hz = static_cast<uint64_t>(freq.QuadPart);
    return (ticks / hz) * 1000000000ull + (ticks % hz) * 1000000000ull / hz;
#else
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull
        + static_cast<uint64_t>(ts.tv_nsec);
#endif
}

inline const char* counterMappingName()
{
#ifdef _WIN32
    return "Local\\WeldCell.CounterA";
#else
    return "/weldcell_counter_a";
#endif
}

inline void publishCounter(CounterSnapshot* slot, uint32_t valueA, uint32_t wraps)
{
    const uint64_t seq = slot->seq.load(std::memory_order_relaxed);
    slot->seq.store(seq + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    slot->monoNs.store(counterMonoNs(), std::memory_order_relaxed);
    slot->valueA.store(valueA, std::memory_order_relaxed);
    slot->wraps.store(wraps, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    slot->seq.store(seq + 2, std::memory_order_release);
}

// 还没有任何一帧，或这一拍没写完，返回 false。调用方下个周期再读。
inline bool readCounter(const CounterSnapshot* slot, CounterView& out)
{
    for (int attempt = 0; attempt < 16; ++attempt) {
        const uint64_t s1 = slot->seq.load(std::memory_order_acquire);
        if (s1 == 0 || (s1 & 1ull))
            continue;
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint64_t monoNs = slot->monoNs.load(std::memory_order_relaxed);
        const uint32_t valueA = slot->valueA.load(std::memory_order_relaxed);
        const uint32_t wraps = slot->wraps.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint64_t s2 = slot->seq.load(std::memory_order_relaxed);
        if (s1 != s2)
            continue;
        out.seq = s1;
        out.monoNs = monoNs;
        out.valueA = valueA;
        out.wraps = wraps;
        return true;
    }
    return false;
}

class CounterMapping {
public:
    CounterMapping() = default;
    CounterMapping(CounterMapping&& other) noexcept { steal(other); }
    CounterMapping& operator=(CounterMapping&& other) noexcept
    {
        if (this != &other) {
            close();
            steal(other);
        }
        return *this;
    }
    CounterMapping(const CounterMapping&) = delete;
    CounterMapping& operator=(const CounterMapping&) = delete;
    ~CounterMapping() { close(); }

    static CounterMapping create()
    {
        CounterMapping mapping;
#ifdef _WIN32
        SetLastError(0);
        mapping.mapping_ = CreateFileMappingW(
            INVALID_HANDLE_VALUE,
            nullptr,
            PAGE_READWRITE,
            0,
            static_cast<DWORD>(sizeof(CounterSnapshot)),
            L"Local\\WeldCell.CounterA");
        if (!mapping.mapping_)
            return {};
        const bool fresh = GetLastError() != ERROR_ALREADY_EXISTS;
        mapping.view_ = MapViewOfFile(
            mapping.mapping_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(CounterSnapshot));
        if (!mapping.view_) {
            mapping.close();
            return {};
        }
        if (fresh)
            new (mapping.view_) CounterSnapshot();
#else
        const int fd = shm_open("/weldcell_counter_a", O_CREAT | O_RDWR, 0666);
        if (fd < 0)
            return {};
        struct stat st{};
        const bool fresh = fstat(fd, &st) != 0 || st.st_size != static_cast<off_t>(sizeof(CounterSnapshot));
        if (ftruncate(fd, sizeof(CounterSnapshot)) != 0) {
            ::close(fd);
            return {};
        }
        void* view = mmap(nullptr, sizeof(CounterSnapshot), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (view == MAP_FAILED) {
            ::close(fd);
            return {};
        }
        mapping.fd_ = fd;
        mapping.view_ = view;
        if (fresh)
            new (mapping.view_) CounterSnapshot();
#endif
        return mapping;
    }

    static CounterMapping open()
    {
        CounterMapping mapping;
#ifdef _WIN32
        mapping.mapping_ = OpenFileMappingW(FILE_MAP_READ, FALSE, L"Local\\WeldCell.CounterA");
        if (!mapping.mapping_)
            return {};
        mapping.view_ = MapViewOfFile(
            mapping.mapping_, FILE_MAP_READ, 0, 0, sizeof(CounterSnapshot));
        if (!mapping.view_) {
            mapping.close();
            return {};
        }
#else
        const int fd = shm_open("/weldcell_counter_a", O_RDONLY, 0666);
        if (fd < 0)
            return {};
        void* view = mmap(nullptr, sizeof(CounterSnapshot), PROT_READ, MAP_SHARED, fd, 0);
        if (view == MAP_FAILED) {
            ::close(fd);
            return {};
        }
        mapping.fd_ = fd;
        mapping.view_ = view;
#endif
        return mapping;
    }

    explicit operator bool() const { return view_ != nullptr; }

    CounterSnapshot* get() { return static_cast<CounterSnapshot*>(view_); }
    const CounterSnapshot* get() const { return static_cast<const CounterSnapshot*>(view_); }

    void close()
    {
        if (view_) {
#ifdef _WIN32
            UnmapViewOfFile(view_);
#else
            munmap(view_, sizeof(CounterSnapshot));
#endif
            view_ = nullptr;
        }
#ifdef _WIN32
        if (mapping_) {
            CloseHandle(mapping_);
            mapping_ = nullptr;
        }
#else
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
#endif
    }

private:
    void steal(CounterMapping& other)
    {
#ifdef _WIN32
        mapping_ = other.mapping_;
        other.mapping_ = nullptr;
#else
        fd_ = other.fd_;
        other.fd_ = -1;
#endif
        view_ = other.view_;
        other.view_ = nullptr;
    }

#ifdef _WIN32
    HANDLE mapping_ = nullptr;
#else
    int fd_ = -1;
#endif
    void* view_ = nullptr;
};
