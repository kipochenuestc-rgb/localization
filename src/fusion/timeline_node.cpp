#include "ros_io.hpp"
#include "timeline.hpp"
#include <rcl_interfaces/msg/log.hpp>
#include <sensor_msgs/msg/imu.hpp>
namespace lig {
class TimelineNode final : public RosNode {
    Timeline log{out, world, origin};
    rclcpp::TimerBase::SharedPtr timer;
    std::string lastState;
    double lastEkf = -1;
    void emit(lvl::level_enum level, const std::string &module, double t, const std::string &msg) {
        log.write(level, module, t, now().seconds(), msg);
    }
    // ROS 原生日志带的是节点日志时间，不能将其当作传感器采样时刻。
    void rosout(const rcl_interfaces::msg::Log &msg) {
        if (msg.name.rfind("lig.localization.", 0) != 0)
            return;
        static const std::map<std::string, std::string> tags = {
            {"laser_mapping", "FASTLIO"},  {"ndt_map_localizer", "NDT"},
            {"ekf_filter_node", "EKF"},    {"localization_frontend", "FRONTEND"},
            {"fusion_manager", "MANAGER"}, {"lio_adapter", "ADAPTER"},
            {"rosbag2_player", "BAG"}};
        auto node = msg.name.substr(sizeof("lig.localization.") - 1);
        auto it = tags.find(node);
        auto tag = it == tags.end() ? node : it->second;
        if (tag == "NDT" && msg.msg.rfind("{\"stamp_s\"", 0) == 0)
            return;
        auto level = msg.level >= 50   ? lvl::critical
                     : msg.level >= 40 ? lvl::err
                     : msg.level >= 30 ? lvl::warn
                     : msg.level >= 20 ? lvl::info
                                       : lvl::debug;
        emit(level, tag, 0, fmt::format("rosout_time={:.6f} {}", sec(msg.stamp), msg.msg));
    }
    void status(const Text &msg) {
        auto j = J::parse(msg.data);
        auto state = j.at("state").get<std::string>();
        auto key = state + "/" + j.at("reason").get<std::string>() + "/" +
                   j.at("pose_source").get<std::string>();
        bool changed = key != lastState;
        lastState = key;
        auto level = !changed            ? lvl::info
                     : state == "LOST"   ? lvl::err
                     : state == "NORMAL" ? lvl::info
                                         : lvl::warn;
        emit(level, "MANAGER", origin + num(j, "bag_s"), key + " " + msg.data);
    }
    void ndt(const Text &msg) {
        auto j = J::parse(msg.data);
        bool accepted = j.at("accepted");
        emit(accepted ? lvl::info : lvl::warn, "NDT", num(j, "stamp_s"),
             fmt::format("accepted={} fitness_m2={} inlier={} compute_s={} reasons={}", accepted,
                         j.at("fitness_m2").dump(), j.at("inlier_fraction").dump(),
                         j.at("compute_s").dump(), j.at("rejection_reasons").dump()));
    }
    void poseEvent(const Odom &p, const std::string &tag, const std::string &topic) {
        double t = sec(p.header.stamp);
        if (tag == "EKF")
            lastEkf = t;
        T a;
        try {
            a = get(p);
        } catch (const std::exception &e) {
            emit(lvl::err, tag, t, topic + " " + e.what());
            return;
        }
        emit(lvl::info, tag, t,
             fmt::format("topic={} frame={} x={:.3f} y={:.3f} z={:.3f} yaw_deg={:.3f} sigma_m={:.3f}",
                         topic, p.header.frame_id, a.translation().x(), a.translation().y(),
                         a.translation().z(), yaw(a) / rad, sigma(covariance(p))));
    }

  public:
    explicit TimelineNode(const fs::path &dir) : RosNode("timeline", dir) {
        emit(lvl::info, "LOGGER", 0,
             fmt::format("start origin_s={:.6f} wheel={} smooth_lagged_data={} history_length_s={}",
                         origin, sources.at("selected_wheel").dump(),
                         world.at("ekf").at("smooth_lagged_data").dump(),
                         world.at("ekf").at("history_length").dump()));
        if (const char *fault = std::getenv("TEST_OUTAGE"); fault && *fault)
            emit(lvl::warn, "TEST", 0, std::string("GNSS/NDT suppressed start_s duration_s: ") + fault);
        if (log.enabled(lvl::critical)) {
            sub<rcl_interfaces::msg::Log>("/rosout", [this](const auto &m) { rosout(m); }, 200, true);
            sub<Text>("global_status", [this](const Text &m) { status(m); }, 100, true);
            sub<Text>("ndt_status", [this](const Text &m) { ndt(m); }, 100, true);
        }
        if (log.enabled(lvl::info)) {
            for (std::string topic :
                 {"local_odom", "ekf", "gnss", "pose", "laser_fallback", "gnss_fallback"}) {
                std::string tag = topic == "local_odom" ? "FASTLIO"
                                  : topic == "ekf"      ? "EKF"
                                  : topic == "gnss"     ? "GNSS"
                                                        : "OUTPUT";
                sub<Odom>(
                    topic, [this, topic, tag](const Odom &m) { poseEvent(m, tag, topic); }, 100, true);
            }
            sub<Odom>(
                "ndt_fusion",
                [this](const Odom &m) {
                    double t = sec(m.header.stamp);
                    emit(lvl::info, "NDT", t,
                         fmt::format("forwarded_to_ekf yaw_deg={:.3f} last_ekf_minus_stamp_ms={}",
                                     yaw(get(m)) / rad,
                                     lastEkf > 0 ? fmt::format("{:.2f}", 1000 * (lastEkf - t)) : "NA"));
                },
                50, true);
            sub<Twist>(
                "wheel_speed",
                [this](const Twist &p) {
                    emit(lvl::info, "WHEEL", sec(p.header.stamp),
                         fmt::format("input_vx={:.3f}", p.twist.twist.linear.x));
                },
                100, true);
            sub<Fix>(
                req.at("topic"),
                [this](const Fix &m) {
                    emit(lvl::info, "GNSS", sec(m.header.stamp),
                         fmt::format("input_status={} variance_x={:.4f} variance_y={:.4f}",
                                     int(m.status.status), m.position_covariance[0],
                                     m.position_covariance[4]));
                },
                50, true);
        }
        if (log.enabled(lvl::debug)) {
            sub<sensor_msgs::msg::Imu>(
                req.at("imu"),
                [this](const sensor_msgs::msg::Imu &m) {
                    emit(lvl::debug, "IMU", sec(m.header.stamp),
                         fmt::format("wz={:.5f}", m.angular_velocity.z));
                },
                200, true);
        }
        snapshot("timeline_ready", "1");
        timer = create_wall_timer(std::chrono::seconds(1), [this]() { log.flush(); });
    }
    bool finish() {
        emit(lvl::info, "LOGGER", 0, "stop");
        log.close();
        return log.healthy();
    }
};
} // namespace lig
int main(int argc, char **argv) try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<lig::TimelineNode>(argv[1]);
    rclcpp::spin(node);
    return node->finish() ? 0 : 1;
} catch (const std::exception &e) {
    std::cerr << "统一日志异常 " << e.what() << std::endl;
    return 1;
}
