#include "../src/fusion/ros_io.hpp"
using namespace lig;
// 独立进程核对 ROS 实际收到的三类定位输出。
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RosNode>("replay_observer", argv[1]);
    auto log = logFile(node->out / "received.csv", "bag_s,topic,x,y,z,sigma_m");
    for (std::string topic : {"pose", "gnss_fallback", "laser_fallback"})
        node->sub<Odom>(
            topic,
            [&, topic](const Odom &p) {
                auto a = get(p);
                auto P = covariance(p);
                require(p.header.frame_id == "map" && p.child_frame_id == "localization_base" &&
                            valid(P),
                        "输出坐标系或协方差不正确");
                log << sec(p.header.stamp) - node->origin << ',' << topic;
                for (double x : a.translation())
                    log << ',' << x;
                log << ',' << sigma(P) << std::endl;
            },
            100);
    rclcpp::spin(node);
    rclcpp::shutdown();
}
