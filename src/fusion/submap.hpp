#pragma once
#include "ros_io.hpp"
namespace lig {
// 同一关键帧的重复点只能贡献一次命中。历史在局部里程计跳变时失效。
struct Submap {
    using Key = std::array<int, 3>;
    struct Frame {
        double t;
        T pose;
        std::map<Key, V> points;
    };
    J cfg;
    std::deque<Frame> history;
    double last = -1;
    double c(const char *k) { return num(cfg, k); }
    std::optional<Cloud> build(const Cloud &scan, double t, const std::optional<T> &local) {
        if (!local || !layout(scan, false)) {
            history.clear();
            return scan;
        }
        if (t - last < 1 / c("rate_hz") - .001)
            return {};
        last = t;
        while (!history.empty() && t - history.front().t > c("window_s"))
            history.pop_front();
        Frame current{t, *local, {}};
        std::vector<std::array<float, 4>> pts;
        auto add = [&](const V &p) { pts.push_back({float(p.x()), float(p.y()), float(p.z()), 0}); };
        double size = c("voxel_m");
        for (size_t i = 0; i < scan.width; i++) {
            V p = point(scan, i);
            if (!p.allFinite())
                continue;
            add(p);
            V a = *local * p;
            Key k;
            for (int j = 0; j < 3; j++)
                k[j] = int(floor(a[j] / size));
            current.points.emplace(k, a);
        }
        std::map<Key, std::pair<int, V>> hits;
        for (auto &frame : history)
            for (auto &[k, p] : frame.points)
                if (!current.points.count(k)) {
                    auto &v = hits[k];
                    v.first++;
                    v.second = p;
                }
        std::vector<V> extra;
        T inv = local->inverse();
        int minHits = cfg.at("min_hits");
        for (auto &[k, v] : hits)
            if (v.first >= minHits)
                extra.push_back(inv * v.second);
        size_t n = std::min(extra.size(), cfg.at("max_extra_points").get<size_t>());
        for (size_t i = 0; i < n; i++)
            add(extra[i * extra.size() / n]);
        if (history.empty() ||
            (local->translation() - history.back().pose.translation()).norm() >= c("distance_m") ||
            logR(local->linear() * history.back().pose.linear().transpose()).norm() >=
                rad * c("angle_deg"))
            history.push_back(std::move(current));
        while (history.size() > c("max_frames"))
            history.pop_front();
        return packed(scan.header, pts, false);
    }
};
} // namespace lig
