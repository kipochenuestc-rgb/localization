#pragma once
#include "ros_io.hpp"
#include <std_srvs/srv/empty.hpp>
#include <robot_localization/srv/set_pose.hpp>
#include <robot_localization/srv/toggle_filter_processing.hpp>
namespace lig {
// 等待第一次滤波输出后再写入地图初值，防止局部速度将原点初始化成全局位置。
class Filter {
    using Enable = std_srvs::srv::Empty;
    using Reset = robot_localization::srv::SetPose;
    using Toggle = robot_localization::srv::ToggleFilterProcessing;
    rclcpp::Client<Enable>::SharedPtr enable;
    rclcpp::Client<Reset>::SharedPtr reset;
    rclcpp::Client<Toggle>::SharedPtr toggle;
    bool started = false, on = false, busy = false, waiting = false, initialized = false,
         wanted = false;
    Odom initial;
    unsigned generation = 0;
    void pump() {
        if (busy || !ready())
            return;
        if (wanted && !started) {
            busy = true;
            enable->async_send_request(std::make_shared<Enable::Request>(),
                                       [this](rclcpp::Client<Enable>::SharedFuture f) {
                                           f.get();
                                           started = on = waiting = true;
                                           busy = false;
                                           pump();
                                       });
            return;
        }
        if (wanted && waiting)
            return;
        if (wanted && !initialized) {
            auto r = std::make_shared<Reset::Request>();
            r->pose.header = initial.header;
            r->pose.header.frame_id = "map";
            r->pose.pose = initial.pose;
            r->pose.pose.covariance.fill(0);
            for (int i = 0; i < 6; i++)
                r->pose.pose.covariance[i * 7] = i < 3 ? .05 : .0012;
            busy = true;
            reset->async_send_request(r, [this, g = generation](rclcpp::Client<Reset>::SharedFuture f) {
                f.get();
                initialized = g == generation && wanted;
                busy = false;
                pump();
            });
            return;
        }
        if (wanted != on) {
            auto r = std::make_shared<Toggle::Request>();
            r->on = wanted;
            busy = true;
            toggle->async_send_request(r, [this, v = wanted](rclcpp::Client<Toggle>::SharedFuture f) {
                if (!f.get()->status)
                    throw std::runtime_error("EKF 切换失败");
                on = v;
                busy = false;
                pump();
            });
        }
    }

  public:
    explicit Filter(RosNode &n)
        : enable(n.create_client<Enable>("enable_filter")), reset(n.create_client<Reset>("reset_pose")),
          toggle(n.create_client<Toggle>("toggle_filter")) {}
    bool ready() {
        return enable->service_is_ready() && toggle->service_is_ready() && reset->service_is_ready();
    }
    bool active() const { return initialized && on && wanted; }
    void start(const Odom &m) {
        initial = m;
        wanted = true;
        pump();
    }
    void stop() {
        generation++;
        wanted = initialized = waiting = false;
        pump();
    }
    void output() {
        waiting = false;
        pump();
    }
};
} // namespace lig
