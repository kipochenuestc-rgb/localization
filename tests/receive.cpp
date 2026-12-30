#include "../src/fusion/autoware_output.hpp"
#include <tf2_msgs/msg/tf_message.hpp>
#include <csignal>
namespace {
volatile std::sig_atomic_t stopping = 0;
void stopObserver(int) { stopping = 1; }
}
using namespace lig;
// 独立进程核对 ROS 实际收到的三类定位输出。
int main(int argc, char **argv) {
    // 在执行器线程停止回调、销毁订阅后才关闭 ROS 上下文。信号处理器只设置标志。
    std::signal(SIGTERM, stopObserver);
    std::signal(SIGINT, stopObserver);
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<RosNode>("replay_observer", argv[1]);
    auto log = logFile(node->out / "received.csv", "bag_s,topic,x,y,z,sigma_m");
    auto aw = logFile(node->out / "autoware.csv", "stamp_ns,topic,x,y,z");
    auto record = [&](const auto &h, const char *name, const auto &p) {
        require(vector3(p).allFinite(), "无效坐标");
        aw << rclcpp::Time(h.stamp).nanoseconds() << ',' << name << ',' << p.x << ',' << p.y << ','
           << p.z << std::endl;
    };
    node->sub<Odom>("/localization/kinematic_state", [&](const Odom &p) {
        require(p.header.frame_id == "map" && p.child_frame_id == "base_link" && valid(covariance(p)),
                "标准里程计无效");
        record(p.header, "odom", p.pose.pose.position);
    });
    node->sub<PoseCov>("/localization/pose_with_covariance", [&](const PoseCov &p) {
        require(p.header.frame_id == "map", "标准位姿坐标系错误");
        record(p.header, "pose_cov", p.pose.pose.position);
    });
    node->sub<Accel>("/localization/acceleration", [&](const Accel &p) {
        require(p.header.frame_id == "base_link" && vector3(p.accel.accel.angular).allFinite(),
                "加速度无效");
        record(p.header, "accel", p.accel.accel.linear);
    });
    node->sub<tf2_msgs::msg::TFMessage>("/tf", [&](const auto &msg) {
        for (auto &f : msg.transforms)
            if (f.child_frame_id == "base_link") {
                require(f.header.frame_id == "map", "TF 父坐标错误");
                record(f.header, "tf", f.transform.translation);
            }
    });
    auto init =
        node->create_subscription<Init>("/localization/initialization_state",
                                        rclcpp::QoS(1).transient_local(), [&](Init::ConstSharedPtr p) {
                                            aw << rclcpp::Time(p->stamp).nanoseconds() << ",init,"
                                               << p->state << ",," << std::endl;
                                        });
    // 只记录官方节点发出的判定，诊断时间与里程计采样时间可能不同。
    auto accuracy = logFile(node->out / "accuracy.csv", "bag_s,level,major_m,lateral_m");
    node->sub<Diagnostics>("/diagnostics", [&](const Diagnostics &msg) {
        for (const auto &d : msg.status) {
            if (d.name == "localization_error_monitor: ellipse_error_status") {
                std::map<std::string, std::string> data;
                for (const auto &kv : d.values)
                    data[kv.key] = kv.value;
                accuracy << sec(msg.header.stamp) - node->origin << ',' << int(d.level) << ','
                         << data.at("localization_error_ellipse") << ','
                         << data.at("localization_error_ellipse_lateral_direction") << std::endl;
            }
            if (d.name == "lig: localization")
                aw << rclcpp::Time(msg.header.stamp).nanoseconds() << ",diag," << int(d.level) << ",,"
                   << std::endl;
        }
    });
    for (std::string topic : {"pose", "gnss_fallback", "laser_fallback"})
        node->sub<Odom>(
            topic,
            [&, topic](const Odom &p) {
                auto a = get(p);
                auto P = covariance(p);
                require(p.header.frame_id == "map" && p.child_frame_id == "localization_base" &&
                            valid(P),
                        "输出坐标系或协方差不正确");
                record(p.header, "approved", p.pose.pose.position);
                log << sec(p.header.stamp) - node->origin << ',' << topic;
                for (double x : a.translation())
                    log << ',' << x;
                log << ',' << sigma(P) << std::endl;
            },
            100);
    {
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        while (!stopping && rclcpp::ok())
            executor.spin_once(std::chrono::milliseconds(50));
        executor.remove_node(node);
    }
    init.reset();
    node->subs.clear();
    node.reset();
    rclcpp::shutdown();
}
