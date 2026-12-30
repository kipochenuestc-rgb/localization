#pragma once
#include "plane_map.hpp"
#include "tracking.hpp"
#include "ros_io.hpp"
#include <chrono>
#include <cstdlib>
namespace lig {
// 匹配只看当前去畸变前端扫描，单次替换缓存；绝不读取 NDT 配准后的点云。
class GeometryAid {
    J settings;
    std::optional<PlaneMap> map;
    std::ofstream audit;
    std::vector<V> points;
    double scanStamp=-1, previous=-1, origin, timeout;
    T previousLink=T::Identity();
    double c(const char *name) const { return num(settings,name); }

  public:
    explicit GeometryAid(RosNode &node) : settings(node.world.at("map_geometry")), origin(node.origin),
                                        timeout(num(node.world.at("manager"),"local_timeout_s")) {
        if (!settings.at("enabled").get<bool>()) return;
        audit=logFile(node.out/"geometry.csv",
            "bag_s,accepted,reason,planes,rmse_m,dx_m,dy_m,dyaw_deg,sigma_m,compute_ms");
        try {
            const char *path=std::getenv("LIG_GEOMETRY_MAP");
            require(path && *path,"没有提供地图路径");
            map.emplace(settings);
            map->load(path);
            RCLCPP_INFO(node.get_logger(),"地图平面块 %zu",map->count());
        } catch (const std::exception &e) {
            map.reset();
            RCLCPP_WARN(node.get_logger(),"地图几何辅助不可用，保留纯推算保护：%s",e.what());
        }
    }
    bool enabled() const { return map.has_value(); }
    void reset() {
        points.clear();
        previous=scanStamp=-1;
    }
    void collect(const Cloud &scan, double t, const Tracking &tr) {
        if (!map || !tr.frozen || !tr.fitted || tr.source!="local_delta" ||
            t-scanStamp < 1./c("rate_hz")-.001 || !layout(scan,false) ||
            scan.header.frame_id!="localization_base") return;
        points.clear();
        const size_t limit=settings.at("max_points");
        const size_t n=std::min(size_t(scan.width),limit);
        points.reserve(n);
        for (size_t i=0;i<n;++i)
            points.push_back(point(scan,i*scan.width/n));
        scanStamp=t;
    }
    void update(double now, Tracking &tr) {
        if (!map || points.empty() || now<scanStamp) return;
        if (now-scanStamp>timeout) {
            points.clear();
            previous=-1;
            return;
        }
        if (!tr.geometryReady(scanStamp)) return;
        const double t=scanStamp;
        const auto local=tr.at(t);
        if (!local) return;
        const auto prior=tr.predict(t,*local);
        if (!prior) return;
        const auto start=std::chrono::steady_clock::now();
        auto obs=map->match(points,prior->pose);
        points.clear();
        bool accepted=false;
        if (obs.reason=="matched") {
            T measured=prior->pose;
            measured.translation()+=obs.delta.head<3>();
            measured.linear()=expR(obs.delta.tail<3>())*prior->pose.linear();
            const T difference=(previousLink * *local).inverse()*measured;
            const bool confirmed=previous>=0 && t>previous && t-previous<=c("confirm_gap_s") &&
                difference.translation().norm()<=c("confirm_m") &&
                logR(difference.linear()).norm()<=rad*c("confirm_deg");
            previous=t;
            previousLink=measured*local->inverse();
            if (confirmed) {
                Estimate fused;
                accepted=intersectPose(prior->pose,prior->cov,obs,fused.pose,fused.cov) &&
                         tr.correctGeometry(t,*local,fused,now);
                obs.reason=accepted?"applied":"fusion_rejected";
            } else {
                obs.reason="confirming";
            }
        } else {
            previous=-1;
        }
        const auto elapsed=std::chrono::steady_clock::now()-start;
        audit<<t-origin<<','<<accepted<<','<<obs.reason<<','<<obs.count<<','<<obs.rms
             <<','<<obs.delta.x()<<','<<obs.delta.y()<<','<<obs.delta(5)/rad
             <<','<<sigma(obs.covariance)<<','<<std::chrono::duration<double,std::milli>(elapsed).count()
             <<std::endl;
    }
};
} // namespace lig
