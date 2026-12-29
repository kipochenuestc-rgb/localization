#pragma once
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>

// 独立外推副本，不改变扫描匹配使用的滤波状态。回调由单线程 executor 串行执行。
namespace lio_prediction {
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
inline rclcpp::Publisher<Twist>::SharedPtr publisher;
inline Mat body_from_imu, rotation;
inline Vec arm, velocity, gravity, bg, ba;
inline double anchor = -1, previous = -1, sent = -1, scale, horizon, gap, sigma_v, sigma_w;

inline void setup(rclcpp::Node &node) {
    auto R = node.declare_parameter<std::vector<double>>("motion.rotation", std::vector<double>{});
    auto l = node.declare_parameter<std::vector<double>>("motion.arm", std::vector<double>{});
    if (R.size() != 9 || l.size() != 3)
        throw std::runtime_error("Invalid IMU mount");
    body_from_imu = Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(R.data());
    arm = Eigen::Map<Vec>(l.data());
    horizon = node.declare_parameter<double>("motion.horizon_s", .55);
    gap = node.declare_parameter<double>("motion.max_gap_s", .05);
    sigma_v = node.declare_parameter<double>("motion.sigma_mps", .16);
    sigma_w = node.declare_parameter<double>("motion.sigma_radps", .01);
    publisher = node.create_publisher<Twist>("/localization/local_twist", 100);
}

// 使用最新激光校正后的姿态、速度和零偏，在 IMU 时间轴上积分到当前时刻。
inline void advance(const sensor_msgs::msg::Imu &msg) {
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    if (anchor < 0 || t <= previous)
        return;
    const double dt = t - previous, age = t - anchor;
    if (dt > gap || age > horizon) {
        anchor = -1;
        return;
    }
    const auto &g = msg.angular_velocity, &a = msg.linear_acceleration;
    const Vec omega = Vec(g.x, g.y, g.z) - bg;
    const Vec acc = scale * Vec(a.x, a.y, a.z) - ba;
    if (!omega.allFinite() || !acc.allFinite()) {
        anchor = -1;
        return;
    }
    const Mat half = Eigen::AngleAxisd(.5 * dt * omega.norm(), omega.normalized()).toRotationMatrix();
    velocity += (rotation * half * acc + gravity) * dt;
    rotation = (rotation * half * half).eval();
    previous = t;
    // 扫描处理有延迟。重放已缓存样本只修正外推状态，不重复发送历史观测。
    if (t <= sent)
        return;
    const Vec v = body_from_imu * (rotation.transpose() * velocity + omega.cross(arm));
    const Vec w = body_from_imu * omega;
    if (!v.allFinite() || !w.allFinite() || v.norm() > 6.5 || w.norm() > 1.8)
        return;
    Twist out;
    out.header.stamp = msg.header.stamp;
    out.header.frame_id = "localization_base";
    auto &tw = out.twist.twist;
    tw.linear.x = v.x();
    tw.linear.y = v.y();
    tw.linear.z = v.z();
    tw.angular.x = w.x();
    tw.angular.y = w.y();
    tw.angular.z = w.z();
    const double factor = 1. + age / horizon;
    for (int i = 0; i < 6; ++i)
        out.twist.covariance[i * 7] = std::pow((i < 3 ? sigma_v : sigma_w) * factor, 2);
    publisher->publish(out);
    sent = t;
}

inline void correct(const state_ikfom &x, double t, double acc_scale) {
    anchor = previous = t;
    rotation = x.rot.toRotationMatrix();
    velocity = x.vel;
    bg = x.bg;
    ba = x.ba;
    gravity = Vec(x.grav[0], x.grav[1], x.grav[2]);
    scale = acc_scale;
    for (const auto &sample : imu_buffer)
        advance(*sample);
}
} // namespace lio_prediction
