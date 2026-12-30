#pragma once
#include "ros_io.hpp"
namespace lig {
// 同一关键帧的重复点只能贡献一次命中。历史在局部里程计跳变时失效。
struct Submap {
    using Key = std::array<int, 3>;
    struct Frame {
        double t;
        T pose;
        std::vector<Key> keys;
    };
    struct Cell {
        V latest = V::Zero();
        size_t count = 0;
        double seen = -1;
    };
    J cfg;
    std::deque<Frame> history;
    // FIFO 删除最旧帧，剩余体素的最新代表点始终有效。按 Key 顺序输出，保留原采样序列。
    std::map<Key, Cell> cells;
    void expire() {
        for (const auto &k : history.front().keys) {
            auto it = cells.find(k);
            if (--it->second.count == 0)
                cells.erase(it);
        }
        history.pop_front();
    }
    void clear() {
        history.clear();
        cells.clear();
    }
    double last = -1;
    double c(const char *k) { return num(cfg, k); }
    std::optional<Cloud> build(const Cloud &scan, double t, const std::optional<T> &local) {
        if (!local || !layout(scan, false)) {
            clear();
            return scan;
        }
        if (t - last < 1 / c("rate_hz") - .001)
            return {};
        last = t;
        while (!history.empty() && t - history.front().t > c("window_s"))
            expire();
        const bool keyframe = history.empty() ||
            (local->translation() - history.back().pose.translation()).norm() >= c("distance_m") ||
            logR(local->linear() * history.back().pose.linear().transpose()).norm() >=
                rad * c("angle_deg");
        Frame current{t, *local, {}};
        if (keyframe)
            current.keys.reserve(scan.width);
        const size_t maxExtra = cfg.at("max_extra_points");
        std::vector<std::array<float, 4>> pts;
        pts.reserve(scan.width + std::min(maxExtra, cells.size()));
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
            // 非关键帧只标记本帧遮住的体素，不写入持久历史。
            if (!keyframe) {
                auto it = cells.find(k);
                if (it != cells.end())
                    it->second.seen = t;
                continue;
            }
            auto &cell = cells[k];
            if (cell.seen == t)
                continue;
            cell.seen = t;
            cell.latest = a;
            ++cell.count;
            current.keys.push_back(k);
        }
        std::vector<const V *> extra;
        const size_t minHits = cfg.at("min_hits");
        for (const auto &[k, cell] : cells)
            if (cell.seen != t && cell.count >= minHits)
                extra.push_back(&cell.latest);
        const T inv = local->inverse();
        const size_t n = std::min(extra.size(), maxExtra);
        for (size_t i = 0; i < n; i++)
            add(inv * *extra[i * extra.size() / n]);
        if (keyframe)
            history.push_back(std::move(current));
        while (history.size() > cfg.at("max_frames").get<size_t>())
            expire();
        return packed(scan.header, pts, false);
    }
};
} // namespace lig
