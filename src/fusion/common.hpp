#pragma once
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <GeographicLib/LocalCartesian.hpp>
#include <fstream>
#include <filesystem>
#include <deque>
#include <optional>
#include <map>
#include <set>
#include <iostream>
#include <algorithm>
namespace lig {
namespace fs = std::filesystem;
using J = nlohmann::json;
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using T = Eigen::Isometry3d;
using Q = Eigen::Quaterniond;
using P6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
using V6 = Eigen::Matrix<double, 6, 1>;
constexpr double rad = M_PI / 180.;
inline void require(bool ok, const std::string &what) {
    if (!ok)
        throw std::runtime_error(what);
}
inline J read(const fs::path &p) {
    std::ifstream f(p);
    require(bool(f), p.string());
    return J::parse(f);
}
inline void save(const fs::path &p, const J &data) {
    std::ofstream f(p);
    f << data.dump(2);
    require(bool(f), p.string());
}
inline J yaml(const YAML::Node &n) {
    if (n.IsMap()) {
        J o = J::object();
        for (auto e : n)
            o[e.first.as<std::string>()] = yaml(e.second);
        return o;
    }
    if (n.IsSequence()) {
        J a = J::array();
        for (auto e : n)
            a.push_back(yaml(e));
        return a;
    }
    if (!n.IsScalar())
        return nullptr;
    auto s = n.Scalar();
    auto v = J::parse(s, nullptr, false);
    if (v.is_discarded())
        return s;
    return v;
}
inline J config(const fs::path &path) { return yaml(YAML::LoadFile(path.string())); }
inline double num(const J &j, const char *key) { return j.at(key).get<double>(); }
inline J array(const Eigen::MatrixXd &m) {
    J a = J::array();
    for (int i = 0; i < m.rows(); i++) {
        J r = J::array();
        for (int j = 0; j < m.cols(); j++)
            r.push_back(m(i, j));
        a.push_back(r);
    }
    return a;
}
inline J vec(const V &p) { return {p.x(), p.y(), p.z()}; }
inline V xyz(const J &j) { return V(j.at(0), j.at(1), j.at(2)); }
inline T matrix(const J &j) {
    T a = T::Identity();
    for (int i = 0; i < 4; i++)
        for (int k = 0; k < 4; k++)
            a(i, k) = j.at(i).at(k);
    return a;
}
inline T pose(V p, Q q) {
    require(q.norm() > 1e-8 && q.coeffs().allFinite() && p.allFinite(), "无效位姿");
    T a = T::Identity();
    a.linear() = q.normalized().toRotationMatrix();
    a.translation() = p;
    return a;
}
inline T pose(const J &j) { return pose(xyz(j), Q(j.at(6), j.at(3), j.at(4), j.at(5))); }
inline double yaw(const T &t) { return atan2(t(1, 0), t(0, 0)); }
inline V logR(const M &r) {
    Eigen::AngleAxisd a(r);
    return a.axis() * a.angle();
}
inline M expR(V r) {
    if (r.norm() < 1e-12)
        return M::Identity();
    return Eigen::AngleAxisd(r.norm(), r.normalized()).toRotationMatrix();
}
inline M skew(V d) {
    M a;
    a << 0, -d.z(), d.y(), d.z(), 0, -d.x(), -d.y(), d.x(), 0;
    return a;
}
inline T blend(const T &a, const T &b, double f) {
    return pose(a.translation() * (1 - f) + b.translation() * f, Q(a.linear()).slerp(f, Q(b.linear())));
}
inline double sigma(const P6 &p) {
    return sqrt(std::max(0., .5 * (p(0, 0) + p(1, 1) + hypot(p(0, 0) - p(1, 1), 2 * p(0, 1)))));
}
inline bool valid(const P6 &p) {
    return p.allFinite() && p.isApprox(p.transpose(), 1e-6) &&
           Eigen::SelfAdjointEigenSolver<P6>(p, Eigen::EigenvaluesOnly).eigenvalues().minCoeff() >=
               -1e-8;
}
inline double median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return .5 * (v[v.size() / 2] + v[(v.size() - 1) / 2]);
}
inline V median3(const std::vector<V> &values) {
    V out;
    for (int i = 0; i < 3; i++) {
        std::vector<double> v;
        for (auto &x : values)
            v.push_back(x[i]);
        out[i] = median(v);
    }
    return out;
}
// 地图在建图坐标系中配准，导出轨迹与 Web 使用 ENU 和绝对高程。
struct Projection {
    T map = T::Identity();
    double h;
    GeographicLib::LocalCartesian enu;
    explicit Projection(J a) {
        auto origin = xyz(a.at("reference_wgs84"));
        h = origin.z();
        enu.Reset(origin.y(), origin.x(), h);
        for (int i = 0; i < 3; i++)
            map.linear().row(i) = xyz(a.at("enu_to_map_rotation").at(i)).transpose();
        map.translation() = xyz(a.at("enu_to_map_translation"));
    }
    V project(double lat, double lon, double alt) const {
        V v;
        enu.Forward(lat, lon, alt, v.x(), v.y(), v.z());
        return map * v;
    }
    T exported(const T &t) const {
        T a = map.inverse() * t;
        a.translation().z() += h;
        return a;
    }
};
inline bool fixed(const J &cfg, const std::string &topic, int status, int type, double var) {
    return status == cfg.at("initial_search_fixed_status").get<int>() &&
           (type ? var > 0 && var <= num(cfg, "initial_search_fixed_max_variance_m2")
                 : cfg.at("initial_search_trust_fixed_topic").get<bool>() && topic.size() >= 10 &&
                       topic.substr(topic.size() - 10) == "/fix_fixed");
}
} // namespace lig
