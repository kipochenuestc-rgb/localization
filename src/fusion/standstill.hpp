#pragma once
#include "common.hpp"

namespace lig {
// 固定大小的静止检测器。轮速或角速度任一帧超限即退出，不用当前帧覆盖一段异常。
class Standstill {
    const double wheelLimit, gyroLimit, radius, confirm, wheelTimeout, motionTimeout, scanTimeout;
    double wheelStamp = -1, gyroStamp = -1, since = -1, last = -1;
    V origin = V::Zero();
    bool quietWheel = false, quietGyro = false;
    void interrupt() {
        since = -1;
        active = false;
    }

  public:
    bool active = false;
    double seconds = 0;
    explicit Standstill(const J &cfg)
        : wheelLimit(num(cfg, "still_wheel_mps")), gyroLimit(num(cfg, "still_gyro_radps")),
          radius(num(cfg, "still_radius_m")), confirm(num(cfg, "still_confirm_s")),
          wheelTimeout(num(cfg, "wheel_timeout_s")), motionTimeout(num(cfg, "motion_timeout_s")),
          scanTimeout(num(cfg, "prediction_horizon_s")) {}
    void reset() {
        interrupt();
        wheelStamp = gyroStamp = last = -1;
        quietWheel = quietGyro = false;
        seconds = 0;
    }
    void wheel(double t, double speed) {
        quietWheel = std::abs(speed) <= wheelLimit;
        if (!quietWheel || t - wheelStamp > wheelTimeout)
            interrupt();
        wheelStamp = t;
    }
    void gyro(double t, const V &omega) {
        quietGyro = omega.squaredNorm() <= gyroLimit * gyroLimit;
        if (!quietGyro || t - gyroStamp > motionTimeout)
            interrupt();
        gyroStamp = t;
    }
    // 逐次检查已校正的激光位姿，防止两次输出之间发生短时移动。
    void scan(const V &position) {
        if (since >= 0 && (position - origin).squaredNorm() > radius * radius)
            interrupt();
    }
    void update(double t, const V &position, double scanStamp, bool hasWheel) {
        const double dt = t - last;
        if (dt <= 0)
            return;
        last = t;
        if (!hasWheel || !quietWheel || !quietGyro || scanStamp < 0 || t - scanStamp > scanTimeout ||
            t < wheelStamp - .05 || t - wheelStamp > wheelTimeout ||
            t < gyroStamp - .05 || t - gyroStamp > motionTimeout) {
            interrupt();
            return;
        }
        scan(position);
        if (dt > motionTimeout)
            interrupt();
        if (since < 0) {
            origin = position;
            since = t;
        }
        // 仅两个端点均已确认的区间获记静止时间，不追溯确认期。
        if (active)
            seconds += dt;
        active = t - since >= confirm;
    }
};
} // namespace lig
