#pragma once
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <iomanip>
#include "use-ikfom.hpp"

// 上游使用单线程 spin。回调只缓存观测，在 IMU 预测的同一时间轴消费一次。
namespace wheel_lio {
using Msg = geometry_msgs::msg::TwistWithCovarianceStamped;
struct Sample {
    double time, speed, variance;
};
inline std::deque<Sample> queue;
inline Eigen::Vector3d axis, arm;
inline double max_delay, gate, floor_sigma;
inline std::ofstream audit;

inline void receive(const Msg &msg) {
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    const double speed = msg.twist.twist.linear.x, var = msg.twist.covariance[0];
    static double latest = -1;
    if (msg.header.frame_id != "localization_base" || t <= latest || !std::isfinite(speed) ||
        std::abs(speed) > 6 || !std::isfinite(var) || var < 0)
        return;
    latest = t;
    queue.push_back({t, speed, var});
    if (queue.size() > 128)
        queue.pop_front();
}

// FAST-LIO2 的右扰动状态依次为位置、旋转、外参旋转/平移、速度、两种零偏和重力。
template <typename Filter> void update(Filter &kf, double t, const Eigen::Vector3d &gyro) {
    if (queue.empty() || queue.front().time > t)
        return;
    auto z = queue.front();
    queue.pop_front();
    while (!queue.empty() && queue.front().time <= t) {
        z = queue.front();
        queue.pop_front();
    }
    const double age = t - z.time;
    if (age > max_delay)
        return;
    auto x = kf.get_x();
    const Eigen::Matrix3d R = x.rot.toRotationMatrix();
    const Eigen::Vector3d v = R.transpose() * x.vel;
    const Eigen::Vector3d omega = gyro - x.bg;
    const double error = z.speed - axis.dot(v + omega.cross(arm));
    Eigen::RowVectorXd H = Eigen::RowVectorXd::Zero(23);
    H.segment<3>(3) = axis.cross(v).transpose();
    H.segment<3>(12) = (R * axis).transpose();
    H.segment<3>(15) = axis.cross(arm).transpose();
    Eigen::MatrixXd P = kf.get_P();
    const Eigen::VectorXd ph = P * H.transpose();
    // 延迟、急转弯时增大噪声，创新过大则拒绝，避免打滑污染状态。
    const double variance = std::max(z.variance, floor_sigma * floor_sigma) + std::pow(age * 2., 2) +
                            std::pow(omega.norm() * .1, 2);
    const double S = H.dot(ph) + variance;
    const bool ok = std::isfinite(S) && S > 0 && error * error <= gate * gate * S;
    audit << std::setprecision(17) << z.time << ',' << t << ',' << z.speed << ',' << error << ',' << S
          << ',' << ok << '\n';
    if (!ok)
        return;
    const Eigen::VectorXd K = ph / S;
    Eigen::Matrix<double, 23, 1> dx = K * error;
    auto prior = x;
    x.boxplus(dx);
    // Joseph 更新后，把协方差从旧切空间搬到更新后的 SO(3) 和 S² 切空间。
    Eigen::MatrixXd J = Eigen::MatrixXd::Identity(23, 23) - K * H;
    P = (J * P * J.transpose() + variance * K * K.transpose()).eval();
    J.setIdentity();
    for (int i : {3, 6}) {
        MTK::vect<3, double> d;
        d = dx.segment<3>(i);
        J.block<3, 3>(i, i) = MTK::A_matrix(d).transpose();
    }
    MTK::vect<2, double> dg;
    dg = dx.tail<2>();
    Eigen::Matrix<double, 2, 3> N;
    Eigen::Matrix<double, 3, 2> M;
    x.S2_Nx_yy(N, 21);
    prior.S2_Mx(M, dg, 21);
    J.block<2, 2>(21, 21) = N * M;
    P = (J * P * J.transpose()).eval();
    Eigen::Matrix<double, 23, 23> result = (P + P.transpose()) * .5;
    if (!result.allFinite())
        return;
    kf.change_x(x);
    kf.change_P(result);
}
} // namespace wheel_lio
