#pragma once
#include "common.hpp"
namespace lig {
struct Motion {
    double t;
    V v, w;
};
struct Scan {
    double t;
    T pose;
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
    std::deque<Scan> scans;
    std::deque<Motion> motions;
    std::deque<Match> samples;
    std::optional<T> previous;
    double anchorTime = -1, recovery = -1;
    Estimate anchor{T::Identity(), P6::Zero()};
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
    void clear() {
        anchorTime = recovery = -1;
        fitted = frozen = false;
        distance = 0;
        previous.reset();
        samples.clear();
        source = "none";
    }
    void motion(Motion m) {
        if (m.v.allFinite() && m.w.allFinite() && (motions.empty() || motions.back().t < m.t)) {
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
        bool ok = valid(P) && p.matrix().allFinite();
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
        scans.push_back({t, p});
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
        double cur = start.t;
        T p = start.pose;
        const Motion *last = nullptr;
        for (auto &m : motions) {
            if (m.t > t)
                break;
            last = &m;
            if (m.t <= cur)
                continue;
            if (m.t - cur > c("motion_timeout_s"))
                return {};
            advance(p, m, m.t - cur);
            cur = m.t;
        }
        if (cur < t) {
            if (!last || t - last->t > c("motion_timeout_s"))
                return {};
            advance(p, *last, t - cur);
        }
        return p;
    }
    void track(const T &p) {
        if (previous)
            distance += (p.translation() - previous->translation()).norm();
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
    // 按位移传播初始姿态误差，距离和时间分别累计漂移方差。
    std::optional<Estimate> predict(double t, const T &local) const {
        if (anchorTime < 0)
            return {};
        T p = link * local;
        P6 Jp = P6::Identity();
        Jp.topRightCorner<3, 3>() = -skew(p.translation() - anchor.pose.translation());
        P6 P = Jp * anchor.cov * Jp.transpose();
        double dt = std::max(0., t - anchorTime);
        P.diagonal().head<3>().array() +=
            pow(c("drift_m_per_m") * distance, 2) + dt * pow(c("drift_m_sqrt_s"), 2);
        P.diagonal().tail<3>().array() +=
            pow(rad * c("drift_deg_per_m") * distance, 2) + dt * pow(rad * c("drift_deg_sqrt_s"), 2);
        return Estimate{p, P};
    }
    void freeze() {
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
            anchorTime = -1;
            return raw;
        }
        if (frozen) {
            T predicted = frozenLink * (*local), err = predicted.inverse() * raw.pose;
            if (err.translation().norm() > c("rejoin_max_delta_m") ||
                logR(err.linear()).norm() > rad * c("rejoin_max_angle_deg"))
                throw std::domain_error("rejoin_mismatch");
            if (recovery < 0)
                recovery = t;
            double f = std::clamp((t - recovery) / c("rejoin_s"), 0., 1.);
            if (f < 1) {
                source = "rejoining";
                T joined = blend(predicted, raw.pose, f);
                V6 d;
                d << joined.translation() - raw.pose.translation(),
                    logR(joined.linear() * raw.pose.linear().transpose());
                raw.cov += d * d.transpose();
                raw.pose = joined;
                // 过渡中的混合位姿还不是新的推算起点。保留原拟合及累计误差，
                // 若观测再次迟到，从最近一次输出的变换继续，避免位置回跳。
                if (fitted) {
                    link = joined * local->inverse();
                    return raw;
                }
            } else {
                frozen = false;
                recovery = -1;
            }
        }
        fitted = false;
        anchorTime = t;
        anchor = raw;
        link = raw.pose * local->inverse();
        distance = 0;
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
        gnssOk = fix.usable && fresh(t, fix.time, "gnss_timeout_s") &&
                 (raw.pose.translation() - fix.p).head<2>().norm() <=
                     c("innovation_m") + std::max(0., t - fix.time) * fix.speed;
        double stamp = fix.time;
        if (ndtOk) {
            mode = "ndt";
            state = gnssOk && !relaxed && localOk ? "NORMAL" : "DEGRADED";
            reason = relaxed ? "ndt_relaxed" : "ndt";
            stamp = gnssOk ? std::max(ndtTime, fix.time) : ndtTime;
        } else {
            if (anchor < 0 && state == "INITIALIZING")
                return;
            if (state == "LOST")
                return lose("waiting_ndt");
            if (!localOk && !(gnssOk && motion && t - local <= c("gnss_local_grace_s")))
                return lose("motion_or_odometry_stale");
            bool gps = rawOk && gnssOk && s <= c("gnss_max_sigma_m");
            P6 P = raw.cov;
            if (!gps) {
                if (!localOk)
                    return lose("motion_or_odometry_stale");
                auto dr = l ? tr.predict(t, *l) : std::nullopt;
                if (!dr || !valid(dr->cov))
                    return lose("local_pose_missing");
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
                reason = "no_absolute_fix";
                return;
            }
        }
        // 只有完成过渡后才能重新计算推算预算，短暂收到观测不重置里程和时间。
        if (!ext && stamp > anchor) {
            anchor = stamp;
            distance = std::max(0., t - stamp) * v;
        }
    }
};
} // namespace lig
