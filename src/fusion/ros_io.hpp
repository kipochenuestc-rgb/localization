#pragma once
#include "common.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
namespace lig {
using Odom = nav_msgs::msg::Odometry;
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
using Cloud = sensor_msgs::msg::PointCloud2;
using Fix = sensor_msgs::msg::NavSatFix;
using Text = std_msgs::msg::String;
using Stamp = builtin_interfaces::msg::Time;
template <class A> using Pub = typename rclcpp::Publisher<A>::SharedPtr;
inline double sec(Stamp t) { return t.sec + t.nanosec * 1e-9; }
template <class A> V vector3(const A &a) { return {a.x, a.y, a.z}; }
template <class A> void setV(A &a, const V &v) {
    a.x = v.x();
    a.y = v.y();
    a.z = v.z();
}
inline T get(const Odom &msg) {
    auto &p = msg.pose.pose;
    auto q = p.orientation;
    return pose(vector3(p.position), Q(q.w, q.x, q.y, q.z));
}
inline void setPose(Odom &msg, const T &t, const P6 &cov) {
    auto &p = msg.pose.pose;
    setV(p.position, t.translation());
    Q q(t.linear());
    auto &a = p.orientation;
    a.x = q.x();
    a.y = q.y();
    a.z = q.z();
    a.w = q.w();
    std::copy_n(cov.data(), 36, msg.pose.covariance.begin());
}
inline P6 covariance(const Odom &msg) { return Eigen::Map<const P6>(msg.pose.covariance.data()); }
inline std::ofstream logFile(fs::path path, std::string header = "") {
    std::ofstream f(path);
    require(bool(f), path.string());
    f << std::setprecision(16);
    if (!header.empty())
        f << header << "\n";
    return f;
}
struct RosNode : rclcpp::Node {
    fs::path out;
    J req, local, world, rig, sources;
    double origin;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
    explicit RosNode(const std::string &name, fs::path dir)
        : Node(name, "/lig/localization"), out(dir), req(read(out / "request.json")),
          local(read(out / "localization_local.yaml")), world(read(out / "localization_global.yaml")),
          rig(read(out / "bag_tf.json")), sources(read(out / "sources.json")),
          origin(num(sources, "origin_ns") * 1e-9) {}
    template <class A, class F> void sub(std::string k, F f, int depth = 20, bool best = false) {
        rclcpp::QoS qos(depth);
        if (best)
            qos.best_effort();
        subs.push_back(create_subscription<A>(k, qos, [f](typename A::ConstSharedPtr m) { f(*m); }));
    }
    template <class A> Pub<A> pub(std::string k, int depth = 20) {
        return create_publisher<A>(k, depth);
    }
    void snapshot(const std::string &name, const std::string &data) {
        auto p = out / (name + ".tmp");
        {
            std::ofstream f(p);
            f << data;
            f.close();
            if (!f)
                throw std::runtime_error("无法保存 " + name);
        }
        std::error_code ec;
        for (int i = 0; i < 3; i++) {
            fs::rename(p, out / name, ec);
            if (!ec)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (ec)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "写入 %s 失败", name.c_str());
    }
};
inline bool layout(const Cloud &c, bool timed) {
    if (c.is_bigendian || c.height != 1 || c.point_step < 12 ||
        c.data.size() < size_t(c.point_step) * c.width)
        return false;
    int mask = 0;
    for (auto &f : c.fields) {
        if (f.datatype == 7) {
            if (f.name == "x" && f.offset == 0)
                mask |= 1;
            if (f.name == "y" && f.offset == 4)
                mask |= 2;
            if (f.name == "z" && f.offset == 8)
                mask |= 4;
        }
        if (f.name == "timestamp" && f.datatype == 6 && f.offset == 16)
            mask |= 8;
    }
    return timed ? (mask == 15 && c.point_step == 20) : (mask & 7) == 7;
}
inline V point(const Cloud &c, size_t i) {
    float xyz[3];
    memcpy(xyz, c.data.data() + i * c.point_step, 12);
    return {xyz[0], xyz[1], xyz[2]};
}
inline Cloud packed(const std_msgs::msg::Header &h, const std::vector<std::array<float, 4>> &pts,
                    bool timed) {
    Cloud c;
    c.header = h;
    c.width = pts.size();
    c.height = 1;
    c.is_dense = true;
    c.point_step = 16;
    c.row_step = 16 * c.width;
    c.data.resize(c.row_step);
    if (c.width)
        memcpy(c.data.data(), pts.data(), c.row_step);
    for (auto k : {"x", "y", "z", timed ? "time_ms" : ""}) {
        if (!*k)
            break;
        sensor_msgs::msg::PointField f;
        f.name = k;
        f.offset = c.fields.size() * 4;
        f.count = 1;
        f.datatype = 7;
        c.fields.push_back(f);
    }
    return c;
}
} // namespace lig
