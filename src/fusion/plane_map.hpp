#pragma once
#include "common.hpp"
#include <unordered_map>

namespace lig {
// 小块平面是由原始 SurfMap 的体素统计得到的几何特征，不保留第二份原始点云。
class PlaneMap {
    using Key = std::array<int, 3>;
    struct Hash {
        size_t operator()(const Key &k) const noexcept {
            return unsigned(k[0])*73856093u ^ unsigned(k[1])*19349663u ^ unsigned(k[2])*83492791u;
        }
    };
    struct Patch {
        V mean, normal;
    };
    J cfg;
    double size;
    std::unordered_map<Key,Patch,Hash> patches;
    Key cell(const V &point) const;
    double c(const char *k) const { return num(cfg,k); }

  public:
    struct Result {
        std::string reason = "insufficient_planes";
        V6 delta = V6::Zero();
        P6 covariance = P6::Zero();
        int count = 0;
        double rms = 0;
    };
    explicit PlaneMap(const J &settings);
    void load(const fs::path &path);
    size_t count() const { return patches.size(); }
    Result match(const std::vector<V> &scan, const T &seed) const;
};
// 已知传感器可能相关，采用协方差交集；失败时不改变原估计。
bool intersectPose(const T &pose, const P6 &prior, const PlaneMap::Result &obs,
                   T &corrected, P6 &cov);
} // namespace lig
