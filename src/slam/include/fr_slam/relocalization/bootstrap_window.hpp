#pragma once
#include <algorithm>
#include <cmath>
#include <deque>

namespace fr_slam_relocalization {
enum class Observation { collecting, stationary, moving };

// Sliding observations: stationary retries and pure yaw must not require 2 m travel.
// Repeated static scans improve noise rejection, not geometric observability;
// candidate uniqueness remains the responsibility of the SC/ICP verifier.
template<class Frame>
struct BootstrapWindow {
    std::deque<Frame> frames;

    Observation add(const Frame& f, std::size_t count, double travel, double spacing,
                    double interval, double stationary_m, double stationary_rad) {
        if (!frames.empty()) {
            if (f.stamp <= frames.back().stamp) return Observation::collecting;
            const auto step = frames.back().odom.inverse() * f.odom;
            const double angle = std::acos(std::clamp((step.rotation().trace()-1.)/2., -1., 1.));
            if (f.stamp-frames.back().stamp < interval &&
                step.translation().norm() < spacing && angle < stationary_rad)
                return Observation::collecting;
        }
        frames.push_back(f);
        while (frames.size() > count) frames.pop_front();
        if (frames.size() < count) return Observation::collecting;
        bool stationary = true;
        double max_travel = 0.;
        for (const auto& sample : frames) {
            const auto relative = frames.front().odom.inverse() * sample.odom;
            const double angle = std::acos(std::clamp((relative.rotation().trace()-1.)/2., -1., 1.));
            max_travel = std::max(max_travel, relative.translation().norm());
            if (relative.translation().norm() > stationary_m || angle > stationary_rad)
                stationary = false;
        }
        if (stationary) return Observation::stationary;
        if (max_travel < travel) return Observation::collecting;
        return Observation::moving;
    }
};
}
