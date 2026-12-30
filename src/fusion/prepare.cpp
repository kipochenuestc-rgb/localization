#include "common.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
using namespace lig;
using Fix = sensor_msgs::msg::NavSatFix;
using BagMsg = std::shared_ptr<rosbag2_storage::SerializedBagMessage>;
template <class A> A decode(BagMsg m) {
    A a;
    rclcpp::SerializedMessage bytes(*m->serialized_data);
    rclcpp::Serialization<A>().deserialize_message(&bytes, &a);
    return a;
}
std::string frame(std::string s) {
    while (!s.empty() && s.front() == '/')
        s.erase(0, 1);
    return s;
}
// 只使用静态刚体链，拒绝冲突的配置以及跨越 map、odom 的外参。
struct Rig {
    std::map<std::string, std::pair<std::string, T>> edges;
    void insert(const geometry_msgs::msg::TransformStamped &tf) {
        auto a = frame(tf.header.frame_id), b = frame(tf.child_frame_id);
        auto p = tf.transform.translation;
        auto q = tf.transform.rotation;
        if (a == "map" || a == "odom" || b == "map" || b == "odom")
            return;
        auto t = pose({p.x, p.y, p.z}, Q(q.w, q.x, q.y, q.z));
        auto [it, ok] = edges.emplace(b, std::make_pair(a, t));
        require(ok || (it->second.first == a && it->second.second.isApprox(t, 1e-7)),
                "冲突静态外参 " + b);
    }
    std::pair<std::string, T> root(std::string name) {
        T t = T::Identity();
        std::set<std::string> seen;
        while (edges.count(name)) {
            require(seen.insert(name).second, "静态 TF 成环");
            auto e = edges.at(name);
            t = e.second * t;
            name = e.first;
        }
        return {name, t};
    }
    T base(const std::string &name) {
        auto a = root("base_link"), b = root(name);
        require(a.first == b.first, "缺少静态 TF " + name);
        return a.second.inverse() * b.second;
    }
};
void profile(J &cfg, std::string name) {
    if (name == "arm")
        cfg.merge_patch(cfg.at("arm_overrides"));
    cfg.erase("arm_overrides");
}
int main(int argc, char **argv) try {
    require(argc == 4, "prepare CONFIG OUTPUT BAG");
    fs::path cfg = argv[1], out = argv[2], bag = argv[3];
    J req = read(out / "request.json"), local = config(cfg / "localization_local.yaml"),
      world = config(cfg / "localization_global.yaml");
    std::string mode =
        req.value("performance_profile", local.at("performance_profile").get<std::string>());
    require(mode == "standard" || mode == "arm", "无效性能档位");
    profile(local, mode);
    profile(world, mode);
    local["performance_profile"] = mode;
    if (req.contains("map_geometry"))
        world.at("map_geometry")["enabled"] = req.at("map_geometry").get<bool>();
    for (auto group : {"manager", "ekf", "pose_history", "submap", "map_geometry"})
        for (auto &[key, v] : world.at(group).items()) {
            if (key == "enabled" || key == "smooth_lagged_data")
                require(v.is_boolean(), key);
            else
                require(v.is_number() && v.get<double>() > 0, key);
        }
    for (auto &[k, v] : world.at("observations").items())
        require(v.is_number() && v.get<double>() > 0, k);
    for (auto group : {"pose_history", "manager", "submap", "observations"})
        for (auto &[k, v] : world.at(group).items()) {
            if (k == "min_samples" || k == "max_frames" || k == "min_hits" || k == "max_extra_points" ||
                k.find("_samples") != std::string::npos || k == "initial_confirmation_scans")
                require(v.is_number_integer(), k);
        }
    require(num(world["observations"], "gnss_fixed_variance_floor_m2") <=
                    num(world["observations"], "gnss_uncertain_variance_floor_m2") &&
                num(world["manager"], "ndt_recovery_variance_scale") >= 1 &&
                num(world["manager"], "no_wheel_drift_scale") >= 1 &&
                num(world["manager"], "gnss_takeover_age_s") <= num(world["manager"], "gnss_timeout_s") &&
                num(world["manager"], "prediction_horizon_s") <= num(world["manager"], "local_timeout_s") &&
                num(world["manager"], "still_drift_m_sqrt_s") <= num(world["manager"], "drift_m_sqrt_s") &&
                num(local, "wheel_max_delay") <= .30,
            "观测参数无效");
    const auto &geom = world.at("map_geometry");
    for (const auto name : {"max_cells","max_points","min_planes","min_vertical"})
        require(geom.at(name).is_number_integer(),name);
    require(num(geom,"min_inlier_fraction")<=1 && num(geom,"max_points")<=100000 &&
            num(geom,"max_cells")<=1000000 && num(geom,"min_planes")<=num(geom,"max_points") &&
            num(geom,"min_vertical")<=num(geom,"min_planes") &&
            num(geom,"rate_hz")<=10 && num(geom,"confirm_gap_s")>=1./num(geom,"rate_hz"),
            "地图辅助参数无效");
    auto &sub = world["submap"];
    require(sub["min_hits"] >= 2 && sub["min_hits"] <= sub["max_frames"] && sub["variance_scale"] >= 1,
            "子地图参数无效");
    require(local.at("point_stride").is_number_integer() && local["point_stride"] >= 1 &&
                local["point_stride"] <= 16,
            "无效点云步长");
    require(local["fastlio"]["filter_size_surf"] > 0 && local["fastlio"]["filter_size_map"] > 0 &&
                local["fastlio"]["max_iteration"] > 0,
            "无效体素或迭代次数");
    for (auto g : {"motion", "velocity"})
        for (auto &v : local.at(g))
            require(v.is_number() && v > 0, "局部速度参数无效");
    auto search = config(cfg / "ndt_initial_search.yaml").at("/**").at("ros__parameters");
    search.update(world.at("observations"));
    std::vector<std::string> topics = req.at("lidars");
    size_t n = topics.size();
    require(n == 1 || n == 4, "需要一路合并或四路雷达");
    std::string imu = req.at("imu"), gnss = req.at("topic");
    topics.push_back(imu);
    topics.push_back(gnss);
    require(std::set<std::string>(topics.begin(), topics.end()).size() == topics.size(), "话题重复");
    auto meta = YAML::LoadFile((bag / "metadata.yaml").string())["rosbag2_bagfile_information"];
    int64_t origin = meta["starting_time"]["nanoseconds_since_epoch"].as<int64_t>();
    int64_t start = origin + int64_t(req.value("start", 0.) * 1e9);
    std::map<std::string, long> counts;
    std::map<std::string, std::string> types, frames;
    for (auto row : meta["topics_with_message_count"]) {
        auto m = row["topic_metadata"];
        auto k = m["name"].as<std::string>();
        counts[k] = row["message_count"].as<long>();
        types[k] = m["type"].as<std::string>();
    }
    for (auto &k : topics)
        require(counts[k] && types[k] == (k == imu    ? "sensor_msgs/msg/Imu"
                                          : k == gnss ? "sensor_msgs/msg/NavSatFix"
                                                      : "sensor_msgs/msg/PointCloud2"),
                "话题或类型错误 " + k);
    rosbag2_cpp::Reader reader;
    rosbag2_storage::StorageOptions opts;
    opts.uri = bag;
    opts.storage_id = meta["storage_identifier"].as<std::string>();
    reader.open(opts);
    rosbag2_storage::StorageFilter filter;
    filter.topics = topics;
    filter.topics.push_back("/tf_static");
    reader.set_filter(filter);
    long pending = counts["/tf_static"];
    Rig rig;
    while ((pending || frames.size() != topics.size()) && reader.has_next()) {
        auto m = reader.read_next();
        auto k = m->topic_name;
        if (k == "/tf_static") {
            --pending;
            for (auto &tf : decode<tf2_msgs::msg::TFMessage>(m).transforms)
                rig.insert(tf);
            continue;
        }
        if (frames.count(k))
            continue;
        if (k == gnss)
            frames[k] = frame(decode<Fix>(m).header.frame_id);
        else if (k == imu)
            frames[k] = frame(decode<sensor_msgs::msg::Imu>(m).header.frame_id);
        else
            frames[k] = frame(decode<sensor_msgs::msg::PointCloud2>(m).header.frame_id);
    }
    require(!pending, "静态 TF 缺少消息");
    bool direct = !req["direct_vehicle"].is_null();
    T antenna = T::Identity();
    if (direct) {
        auto &v = req["direct_vehicle"];
        auto &mount = v["runtime_antenna_mount"];
        require(n == 1 && topics[0] == "/sensing/point_cloud_hasco_4lidars" &&
                    imu == "/sensing/Data_IMU" && gnss == "/sensing/gnss/fix_fixed" &&
                    v["scan_mode"] == "direct" && v["gnss_antenna_reference"] == "base_link" &&
                    v["autoware"]["localization_base_matches_base_link"] == true &&
                    mount["translation_unit"] == "m" && mount["antenna_frame"] == "gps_qx" &&
                    frames[topics[0]] == "hasco_lidar" && frames[imu] == "Imu_qx" &&
                    frames[gnss] == "gps_qx" && rig.edges.empty(),
                "直连车辆配置或传感器帧不匹配");
        antenna.translation() = xyz(mount.at("antenna_origin_in_base_link_m"));
    }
    J rows = J::array(), statics = J::array(), qos = J::object();
    std::set<std::string> lidFrames;
    auto addQos = [&](std::string k, int depth) {
        qos[k] = {{"depth", depth},
                  {"durability", "volatile"},
                  {"history", "keep_last"},
                  {"reliability", "reliable"}};
    };
    for (auto &k : topics) {
        require(counts[k] && !frames[k].empty(), "缺少话题或坐标系 " + k);
        if (k != imu && k != gnss)
            require(lidFrames.insert(frames[k]).second, "雷达坐标系重复");
        T t = direct ? (k == gnss ? antenna : T::Identity()) : rig.base(frames[k]);
        rows.push_back({{"topic", k},
                        {"frame", frames[k]},
                        {"name", k},
                        {"pose", array(t.matrix())},
                        {"error", ""},
                        {"count", counts[k]}});
        addQos(k, k == imu ? 512 : 20);
    }
    for (auto &[name, e] : rig.edges)
        statics.push_back({{"child", name}, {"parent", e.first}, {"matrix", array(e.second.matrix())}});
    save(out / "bag_tf.json", {{"rows", rows},
                               {"static_tf", statics},
                               {"reference_frame", "base_link"},
                               {"filesOk", true},
                               {"source", direct ? "vehicle.json" : "/tf_static"}});
    T bodyImu = matrix(rows[n]["pose"]);
    V lever = matrix(rows[n + 1]["pose"]).translation();
    std::string wheel, source = local.at("wheel_source");
    if (req["wheel_source"].is_string())
        source = req["wheel_source"];
    T rear = T::Identity();
    bool rearOk = false;
    if (rig.edges.count("rear_axle") || rig.root("base_link").first == "rear_axle") {
        rear = rig.base("rear_axle");
        rearOk = rear.linear().isApprox(M::Identity(), 1e-5) && std::abs(rear.translation().y()) < .001;
    }
    for (std::string k : {"/odom", "/inspection/chassis/velocity_only"}) {
        bool od = k == "/odom";
        if ((source == "auto" || source == k) && counts[k] && (rearOk || (!od && direct)) &&
            types[k] == (od ? "nav_msgs/msg/Odometry" : "geometry_msgs/msg/TwistStamped")) {
            wheel = k;
            break;
        }
    }
    require(!wheel.empty() || source == "off" || source == "auto", "无法使用指定轮速话题");
    if (!wheel.empty()) {
        addQos(wheel, 40);
        std::ofstream(out / "wheel_topic") << wheel;
    } else
        fs::remove(out / "wheel_topic");
    save(out / "sources.json", {{"wheel_source", source},
                                {"selected_wheel", wheel.empty() ? J(nullptr) : J(wheel)},
                                {"rear_arm", rearOk ? J(vec(rear.translation())) : J(nullptr)},
                                {"origin_ns", origin}});
    save(out / "qos.yaml", qos);
    fs::path map = req.at("map_run").get<std::string>();
    Projection projection(read(map / "gnss_alignment.json"));
    M R = projection.map.linear() * expR({0, 0, req.value("initial_yaw_deg", 0.) * rad});
    bool automatic = req["initial_position"].is_null();
    V p;
    std::string quality = "manual";
    if (automatic) {
        filter.topics = {gnss};
        reader.set_filter(filter);
        reader.seek(start);
        bool found = false;
        while (reader.has_next()) {
            auto m = reader.read_next();
            if (m->time_stamp > start + 5000000000LL)
                break;
            if (m->time_stamp < start)
                continue;
            auto f = decode<Fix>(m);
            if (f.status.status < 0 || !(std::abs(f.latitude) < 90 && std::abs(f.longitude) <= 180 &&
                                         std::isfinite(f.altitude)))
                continue;
            p = projection.project(f.latitude, f.longitude, f.altitude) - R * lever;
            quality = fixed(search, gnss, f.status.status, f.position_covariance_type,
                            std::max(f.position_covariance[0], f.position_covariance[4]))
                          ? "fixed"
                          : "uncertain";
            found = true;
            break;
        }
        require(found, "起点后五秒内无有效 GNSS，请调整起点或指定初始位置");
    } else {
        p = xyz(req["initial_position"]);
        p.z() -= projection.h;
        p = projection.map * p;
    }
    double radius = req["search_radius_m"].is_number()
                        ? num(req, "search_radius_m")
                        : search.at("initial_search_" + quality + "_radius_m").get<double>();
    auto ndt = world["observations"];
    ndt["initial_pose"] = {p.x(),
                           p.y(),
                           p.z(),
                           atan2(R(2, 1), R(2, 2)),
                           asin(std::clamp(-R(2, 0), -1., 1.)),
                           atan2(R(1, 0), R(0, 0))};
    ndt["initial_search_position_radius_m"] = radius;
    ndt["initial_search_require_current_prior"] = automatic;
    if (sub["enabled"] == true)
        ndt["scan_topic"] = "/lig/localization/submap_scan";
    save(out / "initialization.json", {{"quality", quality}, {"radius_m", radius}});
    auto params = [&](std::string name, J data, std::string key = "/**") {
        save(out / (name + ".yaml"), {{key, {{"ros__parameters", data}}}});
    };
    params("ndt", ndt);
    params("frontend", {{"lidar_topics", req.at("lidars")},
                        {"bag_tf_file", (out / "bag_tf.json").string()},
                        {"map_run", map.string()},
                        {"reliable_replay", true},
                        {"lidar_min_interval_s", num(local, "lidar_min_interval_s")},
                        {"use_gnss", false}});
    params("fastlio", local.at("fastlio"));
    auto motion = local.at("motion");
    motion["rotation"] = J::array();
    for (int i = 0; i < 3; i++)
        for (int k = 0; k < 3; k++)
            motion["rotation"].push_back(bodyImu(i, k));
    motion["arm"] = vec(bodyImu.inverse().translation());
    T axle = bodyImu.inverse() * rear;
    J wh = {{"enabled", !wheel.empty()},
            {"arm", vec(axle.translation())},
            {"axis", vec(axle.linear().col(0))},
            {"log", (out / "wheel_updates.csv").string()}};
    for (std::string k : {"gate", "sigma", "max_delay"}) {
        wh[k] = local.at("wheel_" + k);
        require(wh[k].is_number() && wh[k] > 0, "无效轮速参数");
    }
    params("lio_wheel", {{"motion", motion}, {"wheel", wh}});
    std::string key = "/lig/localization/ekf_filter_node";
    auto ekf = config(cfg / "fusion_ekf.yaml").at(key).at("ros__parameters");
    ekf.update(world["ekf"]);
    // ROS 2 的 history_length 参数为 double，兼容配置文件中填写的整秒数。
    ekf["history_length"] = num(world.at("ekf"), "history_length");
    auto diag = world.at("process_noise_diagonal");
    require(diag.size() == 15, "过程噪声需要15项");
    for (int i = 0; i < 225; i++) {
        double x = diag.at(i / 15);
        require(x > 0, "无效过程噪声");
        ekf["process_noise_covariance"].push_back(i % 16 ? 0. : x);
    }
    params("global", ekf, key);
    save(out / "localization_local.yaml", local);
    save(out / "localization_global.yaml", world);
    save(out / "search.json", search);
    std::ofstream(out / "odometry_backend") << "fastlio";
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
