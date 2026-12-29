#pragma once
#include "tracking.hpp"
#include "ros_io.hpp"
namespace lig {
struct Satellite {
    RosNode &n;
    Manager &mgr;
    Projection &proj;
    J opts = read(n.out / "search.json");
    Pub<Odom> prior = n.pub<Odom>("initial_prior"), obs = n.pub<Odom>("gnss");
    Pub<Text> radius = n.pub<Text>("search_radius");
    FixState fix;
    double prev = -1, confirmed = -1, recent = -1;
    int count = 0;
    std::vector<V> residuals;
    double c(const char *k) { return num(opts, k); }
    // 连续固定解确认，随后平滑恢复权重。只用 NDT 可信时的残差估计局部偏差。
    void update(const Fix &msg, const std::optional<Estimate> &raw, double stamp, double speed,
                bool active) {
        double t = sec(msg.header.stamp);
        bool ok = msg.status.status >= 0 && fabs(msg.longitude) <= 180 && fabs(msg.latitude) < 90 &&
                  std::isfinite(msg.altitude);
        M cov = Eigen::Map<const M>(msg.position_covariance.data());
        bool rt = ok && fixed(opts, n.req.at("topic"), msg.status.status, msg.position_covariance_type,
                              std::max(cov(0, 0), cov(1, 1)));
        if (!rt || t <= prev || t - prev > mgr.c("gnss_timeout_s")) {
            count = 0;
            confirmed = -1;
        }
        prev = t;
        if (rt && ++count >= c("gnss_fixed_confirmation_samples") && confirmed < 0)
            confirmed = t;
        bool trusted = confirmed >= 0;
        double a = trusted ? std::clamp((t - confirmed) / c("gnss_fixed_recovery_ramp_s"), 0., 1.) : 0;
        double floor =
            (1 - a) * c("gnss_uncertain_variance_floor_m2") + a * c("gnss_fixed_variance_floor_m2");
        if (!msg.position_covariance_type || !cov.allFinite() || !cov.isApprox(cov.transpose()) ||
            Eigen::SelfAdjointEigenSolver<M>(cov).eigenvalues().minCoeff() < 0)
            cov = V(floor, floor, std::max(4., floor)).asDiagonal();
        for (int i = 0; i < 2; i++)
            cov(i, i) = std::max(floor, cov(i, i));
        n.snapshot("gnss_quality.json", J{{"fixed", rt},
                                          {"trusted_fixed", trusted},
                                          {"quality_state", trusted ? "fixed"
                                                            : rt    ? "recovering"
                                                                    : "uncertain"},
                                          {"confirmation_count", count},
                                          {"status", int(msg.status.status)},
                                          {"horizontal_variance_m2", std::max(cov(0, 0), cov(1, 1))},
                                          {"bag_s", t - n.origin}}
                                            .dump());
        fix = {};
        if (!ok)
            return;
        V ant = proj.project(msg.latitude, msg.longitude, msg.altitude),
          arm = matrix(n.rig["rows"].back().at("pose")).translation();
        Odom m;
        m.header = msg.header;
        m.header.frame_id = "map";
        m.child_frame_id = "localization_base";
        T p = T::Identity();
        if (n.req["initial_position"].is_null()) {
            Text r;
            r.data = std::to_string(
                n.req["search_radius_m"].is_number()
                    ? num(n.req, "search_radius_m")
                    : c(rt ? "initial_search_fixed_radius_m" : "initial_search_uncertain_radius_m"));
            radius->publish(r);
            p.translation() =
                ant - proj.map.linear() * expR({0, 0, n.req.value("initial_yaw_deg", 0.) * rad}) * arm;
            setPose(m, p, P6::Zero());
            prior->publish(m);
        }
        if (!raw || !active)
            return;
        V ref = ant - raw->pose.linear() * arm;
        V diff = ref - raw->pose.translation();
        diff.z() = 0;
        bool tracking = mgr.fresh(t, mgr.ndtTime, "ndt_timeout_s");
        double dt = fabs(t - stamp);
        if (tracking && rt && dt <= .15 && diff.norm() <= 2) {
            if (t - recent > 2 || t <= recent)
                residuals.clear();
            recent = t;
            residuals.push_back(diff);
            if (residuals.size() > 4)
                residuals.erase(residuals.begin());
        }
        P6 P = P6::Zero();
        P.topLeftCorner<3, 3>() = proj.map.linear() * cov * proj.map.linear().transpose();
        bool usable = trusted && dt <= mgr.c("gnss_max_skew_s") &&
                      diff.norm() <= mgr.c("innovation_m") && sigma(P) > 0 &&
                      sigma(P) <= mgr.c("gnss_max_sigma_m");
        if (!tracking && usable && residuals.size() >= 3 && t >= recent && t - recent <= 5) {
            V b = median3(residuals);
            if (std::all_of(residuals.begin(), residuals.end(),
                            [&](const V &v) { return (v - b).norm() <= .5; })) {
                ref -= b;
                diff -= b;
                usable = diff.norm() <= mgr.c("innovation_m");
            }
        }
        fix = {t, ref, usable, trusted, speed};
        if ((tracking || usable) && dt <= mgr.c("gnss_max_skew_s") &&
            diff.norm() <= c("gnss_max_innovation_m")) {
            p.translation() = ref;
            setPose(m, p, P);
            obs->publish(m);
        }
    }
};
} // namespace lig
