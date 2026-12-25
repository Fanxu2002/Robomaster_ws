#include "fr_slam/diagnostics/s1_timing.hpp"
#include "fr_slam/imu/imu_buffer.hpp"

namespace
{
constexpr double kImuTimeEpsilonSec =
    1.0e-6;
}

bool IMUbuffer::Push(const IMU_DATA &imu_data)
{

        fr_s1::Scope s1_buffer_scope(
            "buffer_Push",
            imu_data.timestamp,
            5.0);

        const auto s1_lock_begin_1 = fr_s1::start_ns();
std::lock_guard<std::mutex> lock(mutex_);
fr_s1::emit("imu_buffer_mutex", s1_lock_begin_1, fr_s1::now_ns(), 0.0, 5.0);

        if (!imu_buffer.empty())
        // check whether the imu deque is empty or not
        {
                if (imu_data.timestamp <= imu_buffer.back().timestamp)
                {
                        return false;
                }
        }

        // Timestamp is valid, push new IMU data.
        imu_buffer.push_back(imu_data);

        return true;
}

std::size_t IMUbuffer::imu_deque_size()
{
        const auto s1_lock_begin_2 = fr_s1::start_ns();
std::lock_guard<std::mutex> lock(mutex_);
fr_s1::emit("imu_buffer_mutex", s1_lock_begin_2, fr_s1::now_ns(), 0.0, 5.0);

        return imu_buffer.size();
}

bool IMUbuffer::imu_deque_is_empty()
{
        const auto s1_lock_begin_3 = fr_s1::start_ns();
std::lock_guard<std::mutex> lock(mutex_);
fr_s1::emit("imu_buffer_mutex", s1_lock_begin_3, fr_s1::now_ns(), 0.0, 5.0);

        return imu_buffer.empty();
}

bool IMUbuffer::GetTimeRange(double start_time,
                             double end_time,
                             std::vector<IMU_DATA> &output)
{

        fr_s1::Scope s1_buffer_scope(
            "buffer_GetTimeRange",
            end_time,
            5.0);

        const auto s1_lock_begin_4 = fr_s1::start_ns();
std::lock_guard<std::mutex> lock(mutex_);
fr_s1::emit("imu_buffer_mutex", s1_lock_begin_4, fr_s1::now_ns(), 0.0, 5.0);

        output.clear();

        if (start_time >= end_time)
        {
                return false;
        }

        if (imu_buffer.empty())
        {
                return false;
        }

        // Absolute UNIX timestamps are stored as double. Around 1.78e9 s,
        // one representable step is already about 0.238 us. Treat a
        // sub-microsecond boundary mismatch as the same physical boundary.
        if (imu_buffer.front().timestamp >
            start_time + kImuTimeEpsilonSec)
        {
                return false;
        }

        // Always wait for a real right bracket, independent of callback timing.
        if (imu_buffer.back().timestamp < end_time)
        {
                return false;
        }

        auto start_iter = imu_buffer.begin();

        for (auto iter = imu_buffer.begin();
             iter != imu_buffer.end();
             ++iter)
        {
                if (iter->timestamp <= start_time)
                {
                        start_iter = iter;
                }
                else
                {
                        break;
                }
        }

        for (auto iter = start_iter;
             iter != imu_buffer.end();
             ++iter)
        {
                output.push_back(*iter);

                // Prefer a true bracketing sample whenever it exists.
                if (iter->timestamp >= end_time)
                {
                        return true;
                }
        }

        return false;

}

void IMUbuffer::RemoveOldData(double timestamp)
{

        fr_s1::Scope s1_buffer_scope(
            "buffer_RemoveOldData",
            timestamp,
            5.0);

        const auto s1_lock_begin_5 = fr_s1::start_ns();
std::lock_guard<std::mutex> lock(mutex_);
fr_s1::emit("imu_buffer_mutex", s1_lock_begin_5, fr_s1::now_ns(), 0.0, 5.0);

        if (imu_buffer.empty())
        {
                return;
        }
        const double remove_before_time =
            timestamp -
            imu_history_duration_;
        (void)remove_before_time;

        while (imu_buffer.size() > 1 &&
               imu_buffer[1].timestamp <= timestamp)
        {
                imu_buffer.pop_front();
        }
}
