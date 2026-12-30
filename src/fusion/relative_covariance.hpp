#pragma once
#include "common.hpp"

namespace lig {
// 位置和小角度均在父坐标系中表达。输入可以共享传感器，未知交叉项不能设为零。
// 对任意方向使用 2ab <= r*a² + b²/r，按矩阵迹选择同一个正数 r。
inline P6 correlatedBound(const P6 &a, const P6 &b) {
    if (a.trace() <= 0)
        return b;
    if (b.trace() <= 0)
        return a;
    const double r = std::sqrt(b.trace() / a.trace());
    return (1 + r) * a + (1 + 1 / r) * b;
}

// 将起点角误差通过位移杠杆传播到新位置，保留位置和旋转的交叉项。
inline P6 displaced(const P6 &cov, const V &delta) {
    P6 J = P6::Identity();
    J.topRightCorner<3, 3>() = -skew(delta);
    return J * cov * J.transpose();
}

// 局部起点和终点的扰动雅可比分别为 -R6 J(delta) 和 R6。
// 旋转到 map 之前处理未知的跨帧相关性，不能直接减去起点方差。
inline P6 relativeBound(const P6 &start, const P6 &finish, const V &delta, const M &rotation) {
    P6 R = P6::Zero();
    R.topLeftCorner<3, 3>() = R.bottomRightCorner<3, 3>() = rotation;
    return R * correlatedBound(displaced(start, delta), finish) * R.transpose();
}

struct DriftBudget {
    P6 global, local, combined, residual;
    P6 total() const { return combined + residual; }
};
} // namespace lig
