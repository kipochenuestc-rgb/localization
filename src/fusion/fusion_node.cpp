#include "filter.hpp"
#include "geometry_aid.hpp"
#include "autoware_output.hpp"
#include "gnss.hpp"
#include "submap.hpp"
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2_ros/transform_broadcaster.h>
namespace lig {
using TF = geometry_msgs::msg::TransformStamped;
TF frame(Stamp stamp, std::string parent, std::string child, T p) {
    TF f;
    f.header.stamp = stamp;
    f.header.frame_id = parent;
    f.child_frame_id = child;
    setV(f.transform.translation, p.translation());
    Q q(p.linear());
    auto &r = f.transform.rotation;
    r.x = q.x();
    r.y = q.y();
    r.z = q.z();
    r.w = q.w();
    return f;
}
void fields(std::ostream &f, const T &p) {
    Q q(p.linear());
    for (double a : p.translation())
        f << ',' << a;
    for (double a : q.coeffs())
        f << ',' << a;
}
long long key(double t) { return llround(t * 1e5); }
class Fusion : public RosNode {
    Projection proj{read(fs::path(req.at("map_run").get<std::string>()) / "gnss_alignment.json")};
    AutowareOutput aw{*this};
    Manager m{world};
    Tracking tr{world};
    GeometryAid geometry{*this};
    Satellite gps{*this, m, proj};
    Filter filter{*this};
    Submap sm{world.at("submap")};
    tf2_ros::TransformBroadcaster tf{*this};
    Pub<Odom> measured = pub<Odom>("ndt_fusion"), normal = pub<Odom>("pose"),
              sat = pub<Odom>("gnss_fallback"), dr = pub<Odom>("laser_fallback");
    Pub<Text> health = pub<Text>("fusion_health"), status = pub<Text>("global_status");
    Pub<Cloud> merged = pub<Cloud>("submap_scan");
    std::string head = "bag_s,x,y,z,qx,qy,qz,qw";
    std::ofstream
        traj = logFile(out / "trajectory.csv", head),
        rawlog = logFile(out / "ekf_raw.csv", head), states = logFile(out / "global_states.jsonl"),
        quality = logFile(out / "quality.jsonl"),
        links = logFile(
            out / "pose_links.csv",
            "bag_s,source,map_odom_x,map_odom_y,map_odom_z,map_odom_qx,map_odom_qy,map_odom_qz,map_"
            "odom_qw,odom_base_x,odom_base_y,odom_base_z,odom_base_qx,odom_base_qy,odom_base_qz,odom_"
            "base_qw,map_base_x,map_base_y,map_base_z,map_base_qx,map_base_qy,map_base_qz,map_base_qw"),
        modes = logFile(out / "fusion_modes.csv", "bag_s,mode,gnss_age_s,yaw_sigma_deg,xy_sigma_m"),
        stats = logFile(out / "submap.csv", "bag_s,current,extra,frames"),
        budget =
            logFile(out / "dr_covariance.csv", "bag_s,distance_m,anchor_var_m2,local_var_m2,combined_"
                                               "var_m2,residual_var_m2,total_var_m2,yaw_var_rad2"),
        fits = logFile(out / "pose_history.csv",
                       "bag_s,inliers,yaw_deg,residual_m,result,correction_deg,anchor_offset_m");
    std::map<long long, Odom> poses;
    std::map<long long, J> qualities;
    std::set<long long> augmented;
    std::optional<Estimate> raw;
    std::optional<Cloud> preview;
    double rawTime = -1, v = 0, clockTime = -1, wheel = -1, laser = -1, cut = 0, duration = 0;
    int scans = 0, accepted = 0, rejected = 0;
    J last = nullptr, latest;
    rclcpp::TimerBase::SharedPtr timer;
    bool offline(double t) { return t - origin >= cut && t - origin < cut + duration; }
    void report(double t) {
        double s = tr.scanTime(t), motion = tr.motionTime(t);
        J j = {{"state", m.state},
               {"reason", m.reason},
               {"ndt_ok", m.ndtOk},
               {"gnss_ok", m.gnssOk},
               {"local_ok", m.localOk},
               {"wheel_stale", tr.wheelStale(t)},
               {"geometry_enabled", geometry.enabled()},
               {"geometry_age_s", tr.geometryStamp()<0?J(nullptr):J(t-tr.geometryStamp())},
               {"stationary", tr.stationary()},
               {"stationary_s", tr.stationarySeconds()},
               {"rear_constraint", tr.rearActive(t)},
               {"ndt_confirming", m.confirm},
               {"absolute_age_s", m.anchor < 0 ? J(nullptr) : J(t - m.anchor)},
               {"distance_m", m.distance},
               {"pose_source", tr.source},
               {"fitted_dr", tr.fitted && tr.source == "local_delta"},
               {"motion_age_s", motion<0 ? J(nullptr) : J(t-motion)},
               {"local_pose_age_s", s < 0 ? J(nullptr) : J(t - s)},
               {"bag_s", t - origin}};
        j["mode"] = m.mode;
        aw.report(rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9))), m.state, m.mode, m.reason,
                  j);
        Text a;
        a.data = j.dump();
        status->publish(a);
        states << a.data << std::endl;
        snapshot("global_status.json", a.data);
    }
    void lose(double t, std::string why) {
        m.lose(why);
        tr.clear();
        geometry.reset();
        sm.clear();
        filter.stop();
        report(t);
        snapshot("pose_covariance.json",
                 J{{"valid", false}, {"trusted", false}, {"mode", "unavailable"}, {"bag_s", t - origin}}
                     .dump());
    }
    // 质量与测量分属两个话题，禁止把相邻扫描的结果混用。
    void pair(long long k) {
        if (!poses.count(k) || !qualities.count(k))
            return;
        auto p = poses.at(k);
        auto q = qualities.at(k);
        poses.erase(k);
        qualities.erase(k);
        double t = sec(p.header.stamp);
        if (offline(t))
            return;
        std::optional<T> pred;
        if (filter.active() && raw)
            pred = raw->pose;
        P6 P = covariance(p);
        bool ok = q.at("initialized").get<bool>() && valid(P);
        if (tr.frozen) {
            auto l = tr.at(t);
            if (l)
                pred = tr.link * (*l);
            else
                ok = false;
        }
        T a = get(p);
        bool loose = q.value("relaxed", false);
        double scale = m.observe(t, ok, loose, a, pred);
        if (scale <= 0)
            return;
        if (augmented.erase(k))
            scale *= sm.c("variance_scale");
        if (!loose)
            tr.remember(t, a,
                        num(q, "inlier_fraction") / std::max(.01, num(q, "fitness_m2")) /
                            std::max(.0001, scale * (P(0, 0) + P(1, 1) + P(5, 5))));
        filter.start(p);
        setPose(p, a, P * scale);
        measured->publish(p);
    }
    void show() {
        if (!preview || latest.is_null() || !layout(*preview, false))
            return;
        double t = sec(preview->header.stamp);
        if (fabs(t - num(latest, "stamp_s")) > 1e-5)
            return;
        J points = J::array();
        T inv = proj.map.inverse();
        for (size_t i = 0; i < preview->width; i += std::max(1u, (preview->width + 2499) / 2500)) {
            V p = inv * point(*preview, i);
            p.z() += proj.h;
            if (p.allFinite())
                points.push_back(vec(p));
        }
        snapshot("scan.json", J{{"bag_s", t - origin},
                                {"accepted", latest.at("accepted")},
                                {"points", points},
                                {"point_count", preview->width}}
                                  .dump());
        preview.reset();
    }
    void ndt(const Text &msg) {
        latest = J::parse(msg.data);
        double t = num(latest, "stamp_s");
        if (offline(t))
            return;
        quality << msg.data << std::endl;
        scans++;
        if (latest.at("accepted").get<bool>()) {
            accepted++;
            rejected = 0;
            last = t - origin;
            auto k = key(t);
            qualities[k] = latest;
            pair(k);
            if (qualities.size() > 32)
                qualities.erase(qualities.begin());
        } else {
            rejected++;
            m.observe(t, false, false, T::Identity(), {});
            if (!filter.active())
                filter.stop();
        }
        snapshot("quality_status.json", J{{"scans", scans},
                                          {"accepted", accepted},
                                          {"consecutive_rejected", rejected},
                                          {"last_accepted_bag_s", last},
                                          {"latest", latest},
                                          {"bag_s", t - origin}}
                                            .dump());
        show();
    }
    void diagnostics(double t, const Estimate &a, bool healthy) {
        double b = t - origin;
        P6 R = P6::Zero();
        R.topLeftCorner<3, 3>() = R.bottomRightCorner<3, 3>() = proj.map.linear().transpose();
        P6 P = R * a.cov * R.transpose();
        V pos = P.diagonal().head<3>(), rot = P.diagonal().tail<3>(),
          deg = rot.cwiseMax(0.).cwiseSqrt() / rad;
        auto age = [&](double s) { return s < 0 ? J(nullptr) : J(t - s); };
        J d = {{"bag_s", b},
               {"valid", valid(P)},
               {"frame", "exported_map_ENU"},
               {"axes", {"E", "N", "U", "roll", "pitch", "yaw"}},
               {"matrix", array(P)},
               {"position_variance_m2", vec(pos)},
               {"position_sigma_m", vec(pos.cwiseMax(0.).cwiseSqrt())},
               {"orientation_variance_rad2", vec(rot)},
               {"orientation_sigma_deg", vec(deg)},
               {"horizontal_sigma_major_m", sigma(P)},
               {"mode", m.mode},
               {"odometry_backend", "fastlio"},
               {"wheel_source", sources["selected_wheel"]},
               {"trusted", m.mode != "unavailable"},
               {"laser_age_s", age(laser)},
               {"wheel_age_s", age(wheel)}};
        if (m.mode == "laser" || m.mode == "gnss") {
            T e = proj.exported(a.pose);
            Q q(e.linear());
            d["fallback_sample"] = {b, "base_link", vec(e.translation()), {q.x(), q.y(), q.z(), q.w()}};
        }
        snapshot("pose_covariance.json", d.dump());
        snapshot("fusion_health.json",
                 J{{"healthy", healthy},
                   {"bag_s", b},
                   {"gnss_fixed", gps.fix.fixed},
                   {"gnss_age_s", age(gps.fix.time)},
                   {"gnss_innovation_m",
                    gps.fix.time < 0 ? J(nullptr)
                                     : J((raw->pose.translation() - gps.fix.p).head<2>().norm())},
                   {"horizontal_sigma_m", sigma(P)}}
                     .dump());
        modes << b << ',' << m.mode << ',';
        if (gps.fix.time >= 0)
            modes << t - gps.fix.time;
        modes << ',' << deg.z() << ',' << sigma(P) << std::endl;
        report(t);
    }
    void output(Odom p) {
        double t = sec(p.header.stamp);
        if (t <= rawTime)
            return;
        rawTime = t;
        raw = Estimate{get(p), covariance(p)};
        v = vector3(p.twist.twist.linear).head<2>().norm();
        filter.output();
        rawlog << t - origin;
        fields(rawlog, proj.exported(raw->pose));
        rawlog << std::endl;
        bool healthy =
            filter.active() && gps.fix.usable && m.fresh(t, gps.fix.time, "gnss_timeout_s") &&
            std::max(sigma(raw->cov), sqrt(raw->cov(2, 2))) <= gps.c("tracking_fusion_max_sigma_m") &&
            (raw->pose.translation() - gps.fix.p).head<2>().norm() <= m.c("innovation_m");
        Text h;
        h.data = std::to_string(t) + (healthy ? " 1" : " 0");
        health->publish(h);
        if (!filter.active())
            return;
        if (clockTime - t > m.c("ekf_timeout_s"))
            return lose(t, "ekf_timeout");
        auto l = tr.at(t);
        if (l)
            tr.track(*l, t);
        m.select(t, *raw, v, tr, l, gps.fix);
        if (m.state == "LOST" && m.ndtTime < 0)
            return lose(t, m.reason);
        if (m.mode == "unavailable") {
            report(t);
            return;
        }
        Estimate a = *raw;
        if (m.mode == "laser" && m.reason == "waiting_fresh_scan") {
            tr.source = "ekf_prediction";
        } else if (m.mode == "laser") {
            if (!l)
                return lose(t, "local_pose_missing");
            if (tr.source == "rejoining" && tr.fitted) {
                // 沿用原拟合，下一次恢复从当前变换重新开始平滑过渡。
                tr.freeze();
            } else if (tr.source != "local_delta") {
                V f = tr.fit(t);
                fits << t - origin << ',' << f.x() << ',' << f.y() << ',' << f.z() << ','
                     << tr.fitReason << ',' << tr.correctionDeg << ',' << tr.offsetM << std::endl;
                tr.freeze();
            }
            geometry.update(t,tr);
            if (tr.geometryStamp()>=0)
                m.reason=t-tr.geometryStamp()<=m.c("local_timeout_s") ?
                    "map_geometry" : "local_delta_after_geometry";
            DriftBudget d;
            auto e = tr.predict(t, *l, &d);
            if (!e || !valid(e->cov))
                return lose(t, "invalid_dr_covariance");
            a = *e;
            // 拟合方向会改变本周期协方差，发布前重新执行相同的保护。
            if (sigma(a.cov) > m.c(tr.fitted ? "fitted_dr_max_sigma_m" : "dr_max_sigma_m"))
                return lose(t, "dr_uncertainty");
            if (a.cov(5, 5) > pow(rad * m.c("max_yaw_sigma_deg"), 2))
                return lose(t, "yaw_uncertainty");
            budget << t - origin << ',' << tr.distance;
            for (const auto *part : {&d.global, &d.local, &d.combined, &d.residual, &a.cov})
                budget << ',' << pow(sigma(*part), 2);
            budget << ',' << a.cov(5, 5) << std::endl;
        } else
            try {
                geometry.reset();
                a = tr.absolute(t, l, a);
                m.commitAbsolute(t, tr, gps.fix);
            } catch (const std::domain_error &ex) {
                return lose(t, ex.what());
            }
        if (l) {
            T link = a.pose * l->inverse();
            links << t - origin << ',' << tr.source;
            fields(links, link);
            fields(links, *l);
            fields(links, a.pose);
            links << std::endl;
            tf.sendTransform(
                std::vector<TF>{frame(p.header.stamp, "map", "localization_odom", link),
                                frame(p.header.stamp, "localization_odom", "localization_base", *l)});
        }
        setPose(p, a.pose, a.cov);
        aw.publish(p, m.c("ekf_timeout_s"));
        tf.sendTransform(frame(p.header.stamp, "map", "base_link", a.pose));
        (m.mode == "laser" ? dr : m.mode == "gnss" ? sat : normal)->publish(p);
        traj << t - origin;
        fields(traj, proj.exported(a.pose));
        traj << std::endl;
        diagnostics(t, a, healthy);
    }

  public:
    Fusion(fs::path path, double start, double length)
        : RosNode("fusion_manager", path), cut(start), duration(length) {
        tr.setWheelEnabled(sources.at("selected_wheel").is_string());
        if (sources.contains("rear_arm") && sources.at("rear_arm").is_array()) {
            const auto &a = sources.at("rear_arm");
            tr.setRearArm(V(a[0].get<double>(), a[1].get<double>(), a[2].get<double>()));
        }
        aw.report(now(), m.state, m.mode, m.reason, J::object());
        if (length > 0)
            save(out / "test_outage.json", {{"start", cut}, {"duration", duration}});
        sub<Odom>(
            "local_odom",
            [this](const Odom &p) {
                double t = sec(p.header.stamp);
                int e = tr.epoch;
                T a = get(p);
                if (!tr.scan(t, a, covariance(p)) && e != tr.epoch) {
                    sm.clear();
                    if (filter.active())
                        lose(t, "local_discontinuity");
                } else if (!filter.active())
                    tf.sendTransform(
                        frame(p.header.stamp, "localization_odom", "localization_base", a));
            },
            50);
        sub<Twist>(
            "local_twist",
            [this](const Twist &p) {
                const auto &v = p.twist.covariance;
                tr.motion({sec(p.header.stamp), vector3(p.twist.twist.linear),
                           vector3(p.twist.twist.angular), std::max({v[0], v[7], v[14]}),
                           std::max({v[21], v[28], v[35]})});
            },
            100);
        sub<Twist>("laser_twist", [this](const Twist &p) { laser = sec(p.header.stamp); });
        sub<Twist>("wheel_speed", [this](const Twist &p) {
            wheel = sec(p.header.stamp);
            tr.wheel(wheel, p.twist.twist.linear.x);
        });
        if (sm.cfg.at("enabled").get<bool>() || geometry.enabled())
            sub<Cloud>(
                "input_scan",
                [this](const Cloud &p) {
                    double t = sec(p.header.stamp);
                    geometry.collect(p,t,tr);
                    if (!sm.cfg.at("enabled").get<bool>()) return;
                    auto result = sm.build(p, t, m.state == "LOST" ? std::nullopt : tr.at(t));
                    if (!result)
                        return;
                    if (result->width > p.width) {
                        augmented.insert(key(t));
                        if (augmented.size() > 64)
                            augmented.erase(augmented.begin());
                    }
                    stats << t - origin << ',' << p.width << ',' << int(result->width) - int(p.width)
                          << ',' << sm.history.size() << std::endl;
                    merged->publish(*result);
                },
                5, true);
        sub<Cloud>(
            "candidate_scan",
            [this](const Cloud &p) {
                if (!offline(sec(p.header.stamp))) {
                    preview = p;
                    show();
                }
            },
            4, true);
        sub<Odom>("ndt", [this](const Odom &p) {
            auto k = key(sec(p.header.stamp));
            poses[k] = p;
            pair(k);
            if (poses.size() > 32)
                poses.erase(poses.begin());
        });
        sub<Text>("ndt_status", [this](const Text &p) { ndt(p); }, 100);
        sub<Fix>(
            req.at("topic"),
            [this](const Fix &p) {
                if (!offline(sec(p.header.stamp)))
                    gps.update(p, raw, rawTime, v, filter.active());
            },
            20, true);
        sub<Odom>("ekf", [this](const Odom &p) { output(p); }, 500);
        sub<rosgraph_msgs::msg::Clock>(
            "/clock",
            [this](const rosgraph_msgs::msg::Clock &msg) {
                double t = sec(msg.clock);
                if (filter.active() && rawTime >= 0 && t - rawTime > m.c("ekf_timeout_s"))
                    lose(t, "ekf_timeout");
                if (t - clockTime >= .1) {
                    if (!filter.active() && (clockTime < 0 || int64_t(t) != int64_t(clockTime)))
                        aw.report(msg.clock, m.state, m.mode, m.reason, J::object());
                    clockTime = t;
                    snapshot("clock", std::to_string(t - origin));
                }
            },
            10, true);
        timer = create_wall_timer(std::chrono::milliseconds(200), [this]() {
            if (filter.ready() && count_publishers("/lig/localization/input_scan") &&
                count_publishers("/lig/localization/ndt_status") &&
                count_publishers("/lig/localization/local_twist") &&
                count_publishers("/lig/localization/laser_twist")) {
                snapshot("ready", "1");
                timer->cancel();
            }
        });
    }
};
} // namespace lig
int main(int argc, char **argv) {
    auto a = rclcpp::init_and_remove_ros_arguments(argc, argv);
    bool test = a.size() == 5 && a[2] == "--test-outage";
    lig::require(a.size() == 2 || test, "fusion_node OUT [--test-outage START LENGTH]");
    rclcpp::spin(
        std::make_shared<lig::Fusion>(a[1], test ? std::stod(a[3]) : 0, test ? std::stod(a[4]) : 0));
    rclcpp::shutdown();
}
