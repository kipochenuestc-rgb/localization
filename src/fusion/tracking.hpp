#pragma once
#include "relative_covariance.hpp"
#include "standstill.hpp"
namespace lig {
struct Motion {
    double t;
    V v, w;
    double linearVariance = 0, angularVariance = 0;
};
struct Scan {
    double t;
    T pose;
    P6 cov;
};
struct Match {
    double t;
    T link;
    double weight;
};
struct Estimate {
    T pose;
    P6 cov;
};
// 所有计时基于传感器时间，回放暂停不会消耗推算预算。
class Tracking {
    J cfg, hist;
    Standstill still{cfg};
    std::deque<Scan> scans;
    std::deque<Motion> motions;
    std::deque<Match> samples;
    // 只使用已经收到的激光校正，记录此前 IMU 外推与实测扫描位姿的差异。
    struct Innovation {
        double stamp, span;
        V6 rate;
    };
    std::deque<Innovation> innovations;
    double wheelTime = -1, driftDistance = 0;
    bool wheelRequired = false;
    std::optional<V> rearArm;
    double wheelSpeed = 0, rearUsed = -1;
    bool wheelPresent(double t) const {
        return !wheelRequired || (wheelTime >= 0 && t - wheelTime <= c("wheel_timeout_s") &&
                                  t >= wheelTime - .05);
    }
    std::optional<T> previous;
    double anchorTime = -1, recovery = -1, absoluteTime = -1;
    double geometryTime = -1;
    Estimate anchor{T::Identity(), P6::Zero()};
    std::optional<P6> anchorLocalCov;
    bool pendingAnchor = false, localGap = false;
    V anchorLocalPosition = V::Zero();
    T frozenLink = T::Identity();
    double c(const char *k) const { return num(cfg, k); }
    void advance(T &p, const Motion &m, double dt) const {
        M half = expR(.5 * dt * m.w);
        p.translation() += p.linear() * half * m.v * dt;
        p.linear() = (p.linear() * half * half).eval();
    }

  public:
    explicit Tracking(const J &world) : cfg(world.at("manager")), hist(world.at("pose_history")) {}
    T link = T::Identity();
    double distance = 0;
    std::string fitReason = "none";
    double correctionDeg = 0, offsetM = 0;
    bool fitted = false, frozen = false;
    int epoch = 0;
    std::string source = "none";
    bool stationary() const { return still.active; }
    double stationarySeconds() const { return still.seconds; }
    void setWheelEnabled(bool enabled) { wheelRequired = enabled; }
    void setRearArm(const V &arm) { rearArm = arm; }
    void wheel(double t, double speed = 0) {
        if (t > wheelTime && std::isfinite(speed)) {
            still.wheel(t, speed);
            wheelTime = t;
            wheelSpeed = speed;
        }
    }
    bool rearActive(double t) const {
        return rearUsed >= 0 && t >= rearUsed - .05 && t-rearUsed < c("motion_timeout_s");
    }
    bool wheelStale(double t) const { return !wheelPresent(t); }
    void clear() {
        anchorTime = recovery = absoluteTime = geometryTime = -1;
        fitted = frozen = false;
        distance = driftDistance = 0;
        still.reset();
        innovations.clear();
        anchorLocalCov.reset();
        pendingAnchor = localGap = false;
        previous.reset();
        samples.clear();
        source = "none";
    }
    void motion(Motion m) {
        if (m.v.allFinite() && m.w.allFinite() && std::isfinite(m.linearVariance) &&
            std::isfinite(m.angularVariance) && m.linearVariance >= 0 && m.angularVariance >= 0 &&
            (motions.empty() || motions.back().t < m.t)) {
            // 只修正短时外推副本。用后轴速度的非完整约束抑制侧移，不把轮速重复送进 EKF。
            if (rearArm && wheelRequired && wheelPresent(m.t) && m.t >= wheelTime &&
                std::abs(wheelSpeed) <= c("rear_constraint_max_mps")) {
                const V axle = m.v + m.w.cross(*rearArm);
                if (std::abs(axle.x()-wheelSpeed) <= c("rear_speed_gate_mps") &&
                    std::abs(axle.y()) <= c("rear_slip_gate_mps")) {
                    const double var = pow(c("rear_lateral_sigma_mps"),2) +
                                       m.angularVariance * rearArm->squaredNorm();
                    m.v.y() -= axle.y() * m.linearVariance / (m.linearVariance + var);
                    rearUsed = m.t;
                }
            }
            still.gyro(m.t, m.w);
            motions.push_back(m);
            if (motions.size() > 256)
                motions.pop_front();
        }
    }
    double motionTime(double t) const {
        for (auto i = motions.rbegin(); i != motions.rend(); ++i)
            if (i->t <= t + .05)
                return i->t;
        return -1;
    }
    double scanTime(double t) const {
        for (auto i = scans.rbegin(); i != scans.rend(); ++i)
            if (i->t <= t)
                return i->t;
        return -1;
    }
    bool scan(double t, const T &p, const P6 &P) {
        bool ok = valid(P) && P.diagonal().minCoeff() > 0 && p.matrix().allFinite();
        if (!scans.empty()) {
            auto &a = scans.back();
            double dt = t - a.t;
            if (dt <= 0)
                return false;
            T d = a.pose.inverse() * p;
            ok = ok && dt <= c("local_timeout_s") &&
                 d.translation().norm() <= c("max_local_mps") * dt &&
                 logR(d.linear()).norm() <= c("max_local_radps") * dt;
        }
        if (!ok) {
            ++epoch;
            scans.clear();
            clear();
            return false;
        }
        if (!scans.empty()) {
            // 分别验证不同外推跨度。短间隔校正的噪声不应按固定速率外推到长间隔。
            for (auto it = scans.rbegin(); it != scans.rend(); ++it) {
                const double dt = t - it->t;
                if (dt > c("local_timeout_s")) break;
                if (auto predicted = integrate(*it, t); predicted && dt >= .02) {
                    V6 error;
                    error << p.translation() - predicted->translation(),
                             logR(p.linear() * predicted->linear().transpose());
                    innovations.push_back({t, dt, error / dt});
                }
            }
            while (!innovations.empty() && t - innovations.front().stamp > c("prediction_window_s"))
                innovations.pop_front();
        }
        still.scan(p.translation());
        scans.push_back({t, p, P});
        // 按传感器时间补齐锚点。首个覆盖锚点时间的激光帧到达后，用插值替换当时的外推。
        // 保持全局锚点和拟合方向不动，拒绝把过大的补偿作为无误差校正。
        if (pendingAnchor && anchorTime >= 0 && t >= anchorTime && recovery < 0) {
            pendingAnchor = false;
            if (auto corrected = at(anchorTime)) {
                const auto cov = localCovariance(anchorTime, *corrected);
                const V delta = corrected->translation() - anchorLocalPosition;
                if (cov && anchorLocalCov && delta.norm() <= 3 * sigma(*anchorLocalCov)) {
                    const V a = logR(corrected->linear() * anchor.pose.linear().transpose() * link.linear());
                    anchorLocalCov = *cov;
                    anchorLocalCov->bottomRightCorner<3, 3>() += a * a.transpose();
                    anchorLocalCov->topLeftCorner<3, 3>() += delta * delta.transpose();
                    anchorLocalPosition = corrected->translation();
                    link.translation() = anchor.pose.translation() - link.linear() * anchorLocalPosition;
                    if (frozen) frozenLink = link;
                }
            }
        }
        if (scans.size() > 32)
            scans.pop_front();
        return true;
    }
    // 优先插值，扫描到达前使用局部速度短时外推。
    std::optional<T> at(double t) const {
        auto it = std::upper_bound(scans.begin(), scans.end(), t,
                                   [](double stamp, const Scan &s) { return stamp < s.t; });
        if (it == scans.begin())
            return {};
        auto &start = *std::prev(it);
        if (t - start.t > c("local_timeout_s"))
            return {};
        if (it != scans.end())
            return blend(start.pose, it->pose, (t - start.t) / (it->t - start.t));
        return integrate(start, t);
    }
    std::optional<T> integrate(const Scan &start, double t) const {
        double cur = start.t;
        T p = start.pose;
        const double timeout = c("motion_timeout_s");
        // 仅积分扫描时刻以后的样本，保留其前一帧为末段零阶保持提供速度。
        auto it = std::upper_bound(motions.begin(), motions.end(), cur,
                                   [](double stamp, const Motion &m) { return stamp < m.t; });
        const Motion *last = it == motions.begin() ? nullptr : &*std::prev(it);
        for (; it != motions.end(); ++it) {
            const auto &m = *it;
            if (m.t > t)
                break;
            last = &m;
            if (m.t - cur > timeout)
                return {};
            advance(p, m, m.t - cur);
            cur = m.t;
        }
        if (cur < t) {
            if (!last || t - last->t > timeout)
                return {};
            advance(p, *last, t - cur);
        }
        return p;
    }
    // 采用和 at() 相同的时间端点。插值使用一阶协方差上界，外推时按相关速度误差积分。
    std::optional<P6> localCovariance(double t, const T &pose) const {
        auto it = std::upper_bound(scans.begin(), scans.end(), t,
                                   [](double stamp, const Scan &s) { return stamp < s.t; });
        if (it == scans.begin())
            return {};
        const auto &start = *std::prev(it);
        const double dt = t - start.t;
        if (dt > c("local_timeout_s"))
            return {};
        if (dt == 0)
            return start.cov;
        if (it != scans.end()) {
            double f = dt / (it->t - start.t);
            return (1 - f) * start.cov + f * it->cov;
        }
        // FAST-LIO 高频外推使用各向同性线、角速度噪声。取区间最大值，不按 IMU 帧数降噪。
        double v = 0, w = 0, speed = 0;
        for (auto m = motions.rbegin(); m != motions.rend(); ++m) {
            if (m->t > t)
                continue;
            v = std::max(v, m->linearVariance);
            w = std::max(w, m->angularVariance);
            speed = std::max(speed, m->v.norm());
            if (m->t <= start.t)
                break;
        }
        const V delta = pose.translation() - start.pose.translation();
        P6 noise = P6::Zero();
        noise.diagonal().head<3>().setConstant(v * dt * dt);
        noise.diagonal().tail<3>().setConstant(w * dt * dt);
        // 区间内转动对平移的附加误差，按最大速度和整个外推时长留裕量。
        P6 turn = P6::Zero();
        turn.diagonal().head<3>().setConstant(w * speed * speed * std::pow(dt, 4));
        // 已有充分校正样本时，使用积分误差二阶矩，保留轴间相关和非零均值。
        // 未观测到的长间隔及轮速失效回退到输入速度噪声。
        if (!innovations.empty() && wheelPresent(t) && innovations.back().stamp == start.t) {
            P6 rates = P6::Zero();
            double sum = 0, last = -1;
            int count = 0;
            for (auto &sample : innovations) {
                const double gap = std::abs(sample.span - dt);
                // 连续加权，跨度相近的历史预测优先，同一终点只计一次样本数。
                if (gap > .15) continue;
                if (sample.stamp != last) {
                    last = sample.stamp;
                    ++count;
                }
                double weight = std::exp(-.5 * pow(gap / .055, 2));
                rates.noalias() += weight * sample.rate * sample.rate.transpose();
                sum += weight;
            }
            if (count < c("prediction_min_samples"))
                return correlatedBound(displaced(start.cov, delta), correlatedBound(noise, turn));
            rates /= sum;
            rates.diagonal().head<3>().array() += pow(c("prediction_floor_mps"), 2);
            rates.diagonal().tail<3>().array() += pow(c("prediction_floor_radps"), 2);
            // 速度消息的噪声随外推时长上升。短时积分中使用实测残差作为过程噪声。
            const double late = std::max(0., dt - c("prediction_horizon_s"));
            // 未经校正的超期部分额外计入消息噪声，不在窗口边界切换整个模型。
            noise *= pow(late / dt, 2);
            return displaced(start.cov, delta) + rates * (dt * dt) + noise + turn;
        }
        return correlatedBound(displaced(start.cov, delta), correlatedBound(noise, turn));
    }
    void track(const T &p, double t = -1) {
        if (t >= 0)
            still.update(t, p.translation(), scanTime(t), wheelRequired);
        if (previous) {
            const double step = (p.translation() - previous->translation()).norm();
            distance += step;
            driftDistance += step * (wheelPresent(t) ? 1. : c("no_wheel_drift_scale"));
        }
        previous = p;
    }
    void remember(double t, const T &mapPose, double weight) {
        if (!hist.at("enabled").get<bool>() || !std::isfinite(weight) || weight <= 0 ||
            (!samples.empty() && samples.back().t >= t))
            return;
        auto local = at(t);
        if (!local)
            return;
        samples.push_back({t, mapPose * local->inverse(), weight});
        while (samples.size() > 512 || t - samples.front().t > num(hist, "window_s"))
            samples.pop_front();
    }
    // 将历史刚体变换投到同一车体原点。剔除离群帧后只改方向，保持位置连续。
    V fit(double t) {
        fitReason = "no_anchor";
        correctionDeg = offsetM = 0;
        V none = V::Zero();
        if (anchorTime < 0 || (frozen && recovery < 0))
            return none;
        T local = link.inverse() * anchor.pose;
        std::vector<V> angles, pos;
        std::vector<double> weights;
        double newest = -1;
        for (auto &s : samples)
            if (s.t <= t && t - s.t <= num(hist, "window_s")) {
                T candidate = s.link * local;
                angles.push_back(logR(candidate.linear() * anchor.pose.linear().transpose()));
                pos.push_back(candidate.translation());
                weights.push_back(s.weight);
                newest = s.t;
            }
        fitReason = "insufficient_history";
        size_t minimum = hist.at("min_samples");
        if (angles.size() < minimum || t - newest > num(hist, "max_age_s"))
            return none;
        V ma = median3(angles), mp = median3(pos);
        std::vector<size_t> keep;
        std::vector<double> w;
        for (size_t i = 0; i < angles.size(); i++)
            if ((pos[i] - mp).norm() <= num(hist, "inlier_m") &&
                (angles[i] - ma).norm() <= rad * num(hist, "inlier_deg")) {
                keep.push_back(i);
                w.push_back(weights[i]);
            }
        fitReason = "insufficient_inliers";
        if (keep.size() < minimum)
            return none;
        double cap = 3 * median(w), sum = 0;
        V delta = V::Zero(), shift = V::Zero();
        for (auto i : keep) {
            weights[i] = std::min(cap, weights[i]);
            sum += weights[i];
            delta += weights[i] * angles[i];
            shift += weights[i] * pos[i];
        }
        delta /= sum;
        shift = shift / sum - anchor.pose.translation();
        fitReason = "inconsistent_anchor";
        correctionDeg = delta.norm() / rad;
        offsetM = shift.norm();
        if (shift.norm() > num(hist, "inlier_m") ||
            delta.norm() > rad * num(hist, "max_correction_deg"))
            return none;
        anchor.pose.linear() = (expR(delta) * anchor.pose.linear()).eval();
        link = anchor.pose * local.inverse();
        P6 p = P6::Zero();
        p.topLeftCorner<3, 3>() = anchor.cov.topLeftCorner<3, 3>() + shift * shift.transpose();
        p.bottomRightCorner<3, 3>() = M::Identity() * pow(rad * c("fitted_angle_floor_deg"), 2);
        for (auto i : keep) {
            V a = angles[i] - delta;
            p.bottomRightCorner<3, 3>() += weights[i] / sum * a * a.transpose();
        }
        anchor.cov = p;
        fitted = true;
        fitReason = "accepted";
        return {double(keep.size()), delta.z() / rad, shift.norm()};
    }
    // 同一锚点只传播一次，不逐帧累加相关的 FAST-LIO 边缘协方差。
    std::optional<Estimate> predict(double t, const T &local, DriftBudget *audit = nullptr) const {
        return propagate(t, local, link, audit);
    }

  private:
    std::optional<Estimate> propagate(double t, const T &local, const T &transform,
                                      DriftBudget *audit) const {
        if (anchorTime < 0 || t < anchorTime || !anchorLocalCov)
            return {};
        const auto current = localCovariance(t, local);
        if (!current)
            return {};
        T p = transform * local;
        const double dt = t - anchorTime;
        DriftBudget d;
        d.global = displaced(anchor.cov, p.translation() - anchor.pose.translation());
        d.local.setZero();
        if (dt > 0) {
            P6 start = *anchorLocalCov;
            // 拟合得到的是 map←odom 旋转。该旋转直接作用于两端位置差，
            // 起点姿态已在拟合时消去，额外传播一次会重复引入姿态杠杆。
            if (fitted && geometryTime < 0) {
                start.bottomRows<3>().setZero();
                start.rightCols<3>().setZero();
            }
            d.local = relativeBound(start, *current, local.translation() - anchorLocalPosition,
                                    transform.linear());
        }
        // 拟合后以已知历史为条件，增量作为过程创新。局部两端仍保留跨帧上界。
        // 方向拟合失败时沿用未知相关性上界，不得套用拟合模型。
        d.combined = fitted ? (d.global + d.local).eval() : correlatedBound(d.global, d.local);
        d.residual.setZero();
        // 保留实际里程与全部安全时限，只对已被连续观测证实的静止区间分段积分。
        const double parked = std::min(dt, still.seconds);
        const double timeVar = (dt - parked) * pow(c("drift_m_sqrt_s"), 2) +
                               parked * pow(c("still_drift_m_sqrt_s"), 2);
        d.residual.diagonal().head<3>().setConstant(pow(c("drift_m_per_m") * driftDistance, 2) +
                                                    timeVar);
        d.residual.diagonal().tail<3>().setConstant(pow(rad * c("drift_deg_per_m") * driftDistance, 2) +
                                                    dt * pow(rad * c("drift_deg_sqrt_s"), 2));
        if (audit)
            *audit = d;
        return Estimate{p, d.total()};
    }

  public:
    bool awaitingLocal() const { return localGap; }
    // 只允许短时缺帧后从最近一对同步位姿接续。沿用原协方差、里程和时间，
    // 并用当前 EKF 检验接续一致性，避免跨越局部重置或全局跳变。
    bool canResume(double t, const T &projected, const T &raw) const {
        if (!localGap) return true;
        if (anchorTime < 0 || t < anchorTime || t - anchorTime > c("local_timeout_s"))
            return false;
        const T delta = projected.inverse() * raw;
        return delta.translation().norm() <= c("rejoin_max_delta_m") &&
               logR(delta.linear()).norm() <= rad * c("rejoin_max_angle_deg");
    }
    double geometryStamp() const { return geometryTime; }
    // 只接受已有扫描包围的历史时刻。局部增量从新观测时刻重算，总里程、双断流年龄不清零。
    bool geometryReady(double t) const {
        return frozen && fitted && recovery<0 && source=="local_delta" && t>anchorTime &&
               !scans.empty() && t<=scans.back().t;
    }
    bool correctGeometry(double t, const T &local, const Estimate &posterior, double now) {
        if (!geometryReady(t) || now<t || now-t>c("local_timeout_s") || !previous ||
            !posterior.pose.matrix().allFinite() || !valid(posterior.cov) ||
            posterior.cov.diagonal().minCoeff()<=0)
            return false;
        const auto localP=localCovariance(t,local);
        if (!localP || !valid(*localP)) return false;
        anchorTime = geometryTime = t;
        anchor=posterior;
        anchorLocalPosition=local.translation();
        anchorLocalCov=*localP;
        pendingAnchor=false;
        link=frozenLink=posterior.pose*local.inverse();
        // 重新计入扫描到输出时刻的路程，包括轮速过期时的额外漂移。
        driftDistance=(previous->translation()-local.translation()).norm() *
                      (wheelPresent(now)?1.:c("no_wheel_drift_scale"));
        still.seconds=0;
        return true;
    }
    void freeze() {
        localGap = false;
        frozen = true;
        frozenLink = link;
        recovery = -1;
        source = "local_delta";
    }
    Estimate absolute(double t, const std::optional<T> &local, Estimate raw) {
        source = "ekf";
        if (!local) {
            if (frozen)
                throw std::domain_error("local_pose_missing");
            // NDT 仍可信时原样输出 EKF。缺少同刻的局部位姿时不能建立新锚点。
            localGap = true;
            if (anchorTime < 0 || t < anchorTime || t - anchorTime > c("local_timeout_s")) {
                anchorTime = absoluteTime = geometryTime = -1;
                anchorLocalCov.reset();
                pendingAnchor = false;
            }
            return raw;
        }
        localGap = false;
        if (frozen) {
            T predicted = frozenLink * (*local), err = predicted.inverse() * raw.pose;
            if (err.translation().norm() > c("rejoin_max_delta_m") ||
                logR(err.linear()).norm() > rad * c("rejoin_max_angle_deg"))
                throw std::domain_error("rejoin_mismatch");
            // 绝对观测刚恢复的几帧受配准确认和噪声爬坡影响。等待 EKF 精度恢复后再混合。
            if (recovery < 0) {
                auto dr = propagate(t, *local, frozenLink, nullptr);
                if (!dr || !valid(dr->cov))
                    throw std::domain_error("invalid_dr_covariance");
                if (sigma(raw.cov) > std::max(c("initial_max_sigma_m"), sigma(dr->cov))) {
                    if (t-absoluteTime > c(fitted ? "fitted_dr_max_time_s" : "dr_max_time_s") ||
                        distance > c(fitted ? "fitted_dr_max_distance_m" : "dr_max_distance_m") ||
                        sigma(dr->cov) > c(fitted ? "fitted_dr_max_sigma_m" : "dr_max_sigma_m") ||
                        dr->cov(5,5) > pow(rad * c("max_yaw_sigma_deg"),2))
                        throw std::domain_error("rejoin_unreliable");
                    source = "rejoining";
                    return *dr;
                }
                recovery = t;
            }
            double f = std::clamp((t - recovery) / c("rejoin_s"), 0., 1.);
            if (f < 1) {
                source = "rejoining";
                // 恢复的初段 EKF 仍带有断流期间积累的预测误差，按两路位置精度分配过渡权重。
                const auto dr = propagate(t, *local, frozenLink, nullptr);
                if (!dr || !valid(dr->cov))
                    throw std::domain_error("invalid_dr_covariance");
                const double prior = pow(sigma(dr->cov), 2), measured = pow(sigma(raw.cov), 2);
                f = std::min(f, f * prior / ((1 - f) * measured + f * prior));
                T joined = blend(predicted, raw.pose, f);
                V6 d;
                d << predicted.translation() - raw.pose.translation(),
                    logR(predicted.linear() * raw.pose.linear().transpose());
                // 过渡期位置仍包含推算部分，不能一收到绝对观测就切回 EKF 的小协方差。
                // 用两种估计相对于混合均值的二阶矩，端点协方差与两路各自一致。
                raw.cov = ((1 - f) * dr->cov + f * raw.cov + (f * (1 - f)) * d * d.transpose()).eval();
                raw.pose = joined;
                // 过渡中的混合位姿还不是新的推算起点。保留原拟合及累计误差，
                // 若观测再次迟到，从最近一次输出的变换继续，避免位置回跳。
                link = joined * local->inverse();
                return raw;
            } else {
                frozen = false;
                recovery = -1;
            }
        }
        fitted = false;
        anchorTime = absoluteTime = t;
        geometryTime = -1;
        still.seconds = 0;
        anchorLocalCov = localCovariance(t, *local);
        pendingAnchor = !scans.empty() && scans.back().t < t;
        anchorLocalPosition = local->translation();
        anchor = raw;
        link = raw.pose * local->inverse();
        distance = driftDistance = 0;
        return raw;
    }
};
struct FixState {
    double time = -1;
    V p = V::Zero();
    bool usable = false, fixed = false;
    double speed = 0;
};
// 管理器负责输出资格和超限停发。切换模式本身不能刷新绝对观测时间。
struct Manager {
    J cfg;
    std::string state = "INITIALIZING", mode = "unavailable", reason = "waiting_ndt";
    double anchor = -1, last = -1, speed = 0, distance = 0, ndtTime = -1, lastScan = -1, ramp = -1;
    bool ndtOk = false, gnssOk = false, localOk = false, confirm = false, relaxed = false;
    int count = 0;
    T ndtPose = T::Identity();
    explicit Manager(const J &world) : cfg(world.at("manager")) {
        cfg["innovation_m"] = world.at("observations").at("tracking_gnss_max_innovation_m");
    }
    double c(const char *k) const { return num(cfg, k); }
    bool fresh(double t, double sample, const char *name) const {
        return sample >= 0 && t - sample >= -.05 && t - sample <= c(name);
    }
    void lose(std::string why) {
        ndtTime = -1;
        ndtOk = false;
        count = 0;
        confirm = true;
        state = "LOST";
        reason = why;
        mode = "unavailable";
    }
    double observe(double t, bool good, bool loose, const T &p, const std::optional<T> &predicted) {
        if (t <= lastScan)
            return 0;
        if (lastScan >= 0 && anchor >= 0 && !fresh(t, lastScan, "ndt_timeout_s")) {
            confirm = true;
            count = 0;
        }
        lastScan = t;
        if (good && predicted && state != "LOST")
            good = (p.translation() - predicted->translation()).cwiseAbs().maxCoeff() <
                       c("ndt_max_delta_m") &&
                   fabs(remainder(yaw(p) - yaw(*predicted), 2 * M_PI)) < rad * c("ndt_max_yaw_deg");
        if (!good) {
            ndtTime = -1;
            confirm = anchor >= 0 || state == "LOST";
            count = 0;
            return 0;
        }
        if (confirm) {
            ndtTime = -1;
            if (++count < c("ndt_recovery_samples"))
                return 0;
            ramp = t;
            confirm = false;
        }
        ndtPose = p;
        ndtTime = t;
        relaxed = loose;
        return ramp < 0 ? 1.
                        : 1 + (c("ndt_recovery_variance_scale") - 1) *
                                  std::max(0., 1 - (t - ramp) / c("ndt_recovery_ramp_s"));
    }
    void select(double t, const Estimate &raw, double v, Tracking &tr, const std::optional<T> &l,
                const FixState &fix) {
        mode = "unavailable";
        if (t < last)
            return;
        if (!std::isfinite(v) || !valid(raw.cov) || !raw.pose.matrix().allFinite())
            return lose("invalid_estimate");
        if (last >= 0)
            distance += (speed + v) * .5 * (t - last);
        last = t;
        speed = v;
        double local = tr.scanTime(t);
        bool motion = fresh(t, tr.motionTime(t), "motion_timeout_s");
        localOk = fresh(t, local, "local_timeout_s") && motion;
        double s = sigma(raw.cov);
        bool ext = tr.fitted && tr.frozen;
        bool rawOk = s > 0 && s <= c("ndt_max_sigma_m");
        if (s <= 0 || (!rawOk && !ext))
            return lose("position_uncertainty");
        if (ndtTime > t + .05)
            return;
        ndtOk = rawOk && fresh(t, ndtTime, "ndt_timeout_s") &&
                (ndtPose.translation() - raw.pose.translation()).cwiseAbs().maxCoeff() <
                    c("ndt_max_delta_m");
        gnssOk = fix.usable && fresh(t, fix.time, "gnss_takeover_age_s") &&
                 (raw.pose.translation() - fix.p).head<2>().norm() <=
                     c("innovation_m") + std::max(0., t - fix.time) * fix.speed;
        // 冷启动和 LOST 重定位等待融合收敛，保留 raw 日志；已定位后绝不据此压低方差或屏蔽告警。
        if ((state == "INITIALIZING" || state == "LOST") && ndtOk && s > c("initial_max_sigma_m")) {
            reason = "waiting_initial_covariance";
            return;
        }
        if (ndtOk) {
            mode = "ndt";
            state = gnssOk && !relaxed && localOk ? "NORMAL" : "DEGRADED";
            reason = relaxed ? "ndt_relaxed" : "ndt";
        } else {
            if (anchor < 0 && state == "INITIALIZING")
                return;
            if (state == "LOST")
                return lose("waiting_ndt");
            if (!localOk && !(gnssOk && motion && t - local <= c("gnss_local_grace_s")))
                return lose("motion_or_odometry_stale");
            bool gps = rawOk && gnssOk && s <= c("gnss_max_sigma_m");
            // 同时缺少新扫描时，避免在长外推末端冻结 map←odom。仅在既有保护时限内
            // 使用全局 EKF 自己的短时预测，原样输出当前协方差，绝不更新绝对观测年龄。
            const bool waitScan = !gps && !tr.frozen && localOk && l &&
                                  !fresh(t, local, "prediction_horizon_s") &&
                                  fresh(t, anchor, "local_timeout_s");
            P6 P = raw.cov;
            if (!gps && !waitScan) {
                if (!localOk)
                    return lose("motion_or_odometry_stale");
                auto dr = l ? tr.predict(t, *l) : std::nullopt;
                if (!dr || !valid(dr->cov))
                    return lose("local_pose_missing");
                if (!tr.canResume(t, dr->pose, raw.pose))
                    return lose("local_rejoin_mismatch");
                P = dr->cov;
                s = sigma(P);
                distance = std::max(distance, tr.distance);
            }
            if (P(5, 5) <= 0 || P(5, 5) > pow(rad * c("max_yaw_sigma_deg"), 2))
                return lose("yaw_uncertainty");
            if (gps) {
                mode = reason = "gnss";
                state = "DEGRADED";
            } else {
                if (t - anchor > c(ext ? "fitted_dr_max_time_s" : "dr_max_time_s"))
                    return lose("dr_time");
                if (distance > c(ext ? "fitted_dr_max_distance_m" : "dr_max_distance_m"))
                    return lose("dr_distance");
                if (s <= 0 || s > c(ext ? "fitted_dr_max_sigma_m" : "dr_max_sigma_m"))
                    return lose("dr_uncertainty");
                state = "DEAD_RECKONING";
                mode = "laser";
                reason = waitScan ? "waiting_fresh_scan" : "no_absolute_fix";
                return;
            }
        }
    }
    // 在 absolute() 成功后提交，保证恢复完成当帧就更新推算起点。
    void commitAbsolute(double t, const Tracking &tr, const FixState &fix) {
        if (tr.frozen || tr.awaitingLocal() || (mode != "ndt" && mode != "gnss"))
            return;
        const double stamp = mode == "gnss" ? fix.time : gnssOk ? std::max(ndtTime, fix.time) : ndtTime;
        if (stamp > anchor) {
            anchor = stamp;
            distance = std::max(0., t - stamp) * speed;
        }
    }
};
} // namespace lig
