#pragma once
#include "ros_io.hpp"
#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

namespace lig {
using Init = autoware_adapi_v1_msgs::msg::LocalizationInitializationState;
using Accel = geometry_msgs::msg::AccelWithCovarianceStamped;
using PoseCov = geometry_msgs::msg::PoseWithCovarianceStamped;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;

// 仅由融合管理器在保护判定后调用，不订阅原始 EKF，也不创建转发节点。
class AutowareOutput {
    Pub<Odom> state;
    Pub<PoseCov> pose;
    Pub<Accel> acceleration;
    Pub<Init> initialization;
    Pub<Diagnostics> diagnostics;
    std::optional<Odom> previous;

  public:
    explicit AutowareOutput(RosNode &node)
        : state(node.pub<Odom>("/localization/kinematic_state", 1)),
          pose(node.pub<PoseCov>("/localization/pose_with_covariance", 1)),
          acceleration(node.pub<Accel>("/localization/acceleration", 1)),
          initialization(node.create_publisher<Init>("/localization/initialization_state",
                                                     rclcpp::QoS(1).reliable().transient_local())),
          diagnostics(node.pub<Diagnostics>("/diagnostics")) {}

    // 同一有效区间内按采样时间差分车体系速度，独立样本近似传播协方差。
    void publish(Odom p, double timeout) {
        p.header.frame_id = "map";
        p.child_frame_id = "base_link";
        state->publish(p);
        PoseCov pc;
        pc.header = p.header;
        pc.pose = p.pose;
        pose->publish(pc);
        if (previous) {
            const double dt =
                (rclcpp::Time(p.header.stamp) - rclcpp::Time(previous->header.stamp)).seconds();
            if (dt > 1e-6 && dt <= timeout) {
                Accel a;
                a.header = p.header;
                a.header.frame_id = p.child_frame_id;
                const auto &v = p.twist.twist, &u = previous->twist.twist;
                setV(a.accel.accel.linear, (vector3(v.linear) - vector3(u.linear)) / dt);
                setV(a.accel.accel.angular, (vector3(v.angular) - vector3(u.angular)) / dt);
                for (size_t i = 0; i < 36; ++i)
                    a.accel.covariance[i] =
                        (p.twist.covariance[i] + previous->twist.covariance[i]) / (dt * dt);
                acceleration->publish(a);
            }
        }
        previous = std::move(p);
    }

    // 失效时同步撤销已初始化状态，避免晚加入的订阅者读到旧状态。
    void report(Stamp stamp, const std::string &stateName, const std::string &mode,
                const std::string &reason, const J &details) {
        const bool lost = stateName == "LOST";
        const bool ready = !lost && mode != "unavailable" && previous.has_value();
        if (ready)
            stamp = previous->header.stamp;
        if (!ready)
            previous.reset();
        Init init;
        init.stamp = stamp;
        init.state = ready ? Init::INITIALIZED : lost ? Init::UNINITIALIZED : Init::INITIALIZING;
        initialization->publish(init);
        Diagnostics msg;
        msg.header.stamp = stamp;
        auto &d = msg.status.emplace_back();
        using D = diagnostic_msgs::msg::DiagnosticStatus;
        d.name = "lig: localization";
        d.hardware_id = "lig";
        d.level = lost ? D::ERROR : ready && stateName == "NORMAL" ? D::OK : D::WARN;
        d.message = stateName + " / " + mode + " / " + reason;
        for (const auto &item : details.items()) {
            auto &kv = d.values.emplace_back();
            kv.key = item.key();
            kv.value = item.value().is_string() ? item.value().get<std::string>() : item.value().dump();
        }
        diagnostics->publish(msg);
    }
};
} // namespace lig
