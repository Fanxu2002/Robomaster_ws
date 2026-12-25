
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <algorithm>

namespace fr_s1
{

using Clock = std::chrono::steady_clock;

inline std::int64_t ns(Clock::time_point t)
{
    return std::chrono::duration_cast<
        std::chrono::nanoseconds>(
            t.time_since_epoch()).count();
}

inline std::int64_t now_ns()
{
    return ns(Clock::now());
}

inline const char* output_path()
{
    static const char* path =
        std::getenv("FR_S1_TRACE_FILE");

    return path;
}

inline bool enabled()
{
    const char* p = output_path();
    return p && *p;
}

inline std::int64_t start_ns()
{
    return enabled() ? now_ns() : 0;
}

struct Event
{
    const char* tag = nullptr;

    std::int64_t begin = 0;
    std::int64_t end = 0;

    double stamp = 0.0;
    double detail = 0.0;
};

class Recorder
{
public:
    static constexpr std::size_t capacity = 65536;

    std::array<Event, capacity> events{};
    std::atomic<std::size_t> count{0};

    void Add(const Event& e)
    {
        const auto i = count.fetch_add(
            1, std::memory_order_relaxed);

        if (i < capacity)
            events[i] = e;
    }

    ~Recorder()
    {
        if (!enabled())
            return;

        FILE* f = std::fopen(output_path(), "wx");

        if (!f)
        {
            std::fprintf(stderr,
                "FR_S1: cannot create trace file\n");

            return;
        }

        std::fprintf(f,
            "tag,start_ns,end_ns,duration_ms,"
            "sensor_stamp,detail\n");

        const auto total = count.load();
        const auto saved = std::min(total, capacity);

        for (std::size_t i = 0; i < saved; ++i)
        {
            const auto& e = events[i];

            std::fprintf(f,
                "%s,%lld,%lld,%.6f,%.9f,%.9f\n",
                e.tag,
                static_cast<long long>(e.begin),
                static_cast<long long>(e.end),
                (e.end-e.begin)/1.0e6,
                e.stamp,
                e.detail);
        }

        std::fclose(f);

        std::fprintf(stderr,
            "FR_S1 SUMMARY | events=%zu saved=%zu "
            "overflow=%zu\n",
            total, saved, total-saved);
    }
};

inline Recorder& recorder()
{
    static Recorder instance;
    return instance;
}

inline void prepare()
{
    if (enabled())
        (void)recorder();
}

inline void emit(
    const char* tag,
    std::int64_t begin,
    std::int64_t end,
    double stamp,
    double threshold_ms,
    double detail = 0.0)
{
    if (!enabled() || begin <= 0)
        return;

    if ((end-begin)/1.0e6 < threshold_ms)
        return;

    recorder().Add({
        tag, begin, end, stamp, detail
    });
}

class Scope
{
    const char* tag_;
    std::int64_t begin_;
    double stamp_;
    double threshold_;

public:
    Scope(
        const char* tag,
        double stamp,
        double threshold_ms)
        : tag_(tag),
          begin_(start_ns()),
          stamp_(stamp),
          threshold_(threshold_ms)
    {}

    ~Scope()
    {
        if (begin_ > 0)
            emit(
                tag_, begin_, now_ns(),
                stamp_, threshold_);
    }
};

inline void callback_gap(
    const char* tag,
    std::atomic<std::int64_t>& previous,
    double stamp,
    double threshold)
{
    if (!enabled())
        return;

    const auto now = now_ns();

    const auto before = previous.exchange(
        now, std::memory_order_relaxed);

    emit(tag, before, now, stamp, threshold);
}

}
