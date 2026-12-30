#include "ros_io.hpp"
using namespace lig;
// 把雷达逐点时间统一到最早帧首。轮速仅作为后轴纵向观测进入 IESKF。
class Adapter : public RosNode {
    struct Part {
        std_msgs::msg::Header h;
        std::vector<std::array<float, 4>> points;
    };
    std::map<int64_t, std::map<size_t, Part>> groups;
    size_t count, stride;
    T body;
    J cfg;
    double prev = -1, lastWheel = -1;
    T last;
    Pub<Cloud> cloud = pub<Cloud>("lio_points", 10);
    Pub<Odom> odom = pub<Odom>("local_odom");
    Pub<Twist> laser = pub<Twist>("laser_twist"), speed = pub<Twist>("wheel_speed");
    std::ofstream poses = logFile(out / "local_odometry.csv", "stamp_s,x,y,yaw,vx,vy,wz");
    std::ofstream wheels = logFile(out / "wheel_twist.csv", "bag_s,age_s,vx,wz,yaw_used");
    void scan(size_t i, const T &tf, const Cloud &m) {
        if (!layout(m, true))
            return;
        int64_t key = rclcpp::Time(m.header.stamp).nanoseconds();
        auto slot = groups.lower_bound(key - 100000);
        if (slot != groups.end() && slot->first <= key + 100000)
            key = slot->first;
        auto &part = groups[key][i];
        part.h = m.header;
        part.points.clear();
        part.points.reserve(m.width / stride + 1);
        for (size_t k = 0; k < m.width; k += stride) {
            auto p = point(m, k);
            uint32_t us;
            memcpy(&us, m.data.data() + 20 * k + 16, 4);
            if (!(p.squaredNorm() > 1 && p.squaredNorm() < 1600 && us < 150000))
                continue;
            V v = tf * p;
            part.points.push_back({float(v.x()), float(v.y()), float(v.z()), float(us * .001)});
        }
        while (groups.size() > 8)
            groups.erase(groups.begin());
        if (!groups.count(key) || groups[key].size() != count)
            return;
        auto g = std::move(groups[key]);
        groups.erase(key);
        auto h = g.begin()->second.h;
        for (auto &[j, a] : g)
            if (rclcpp::Time(a.h.stamp) < rclcpp::Time(h.stamp))
                h = a.h;
        h.frame_id = rig["rows"][count]["frame"].get<std::string>();
        std::vector<std::array<float, 4>> data;
        size_t total = 0;
        for (const auto &entry : g)
            total += entry.second.points.size();
        data.reserve(total);
        for (auto &[j, a] : g) {
            double dt = (rclcpp::Time(a.h.stamp) - rclcpp::Time(h.stamp)).nanoseconds() * 1e-6;
            for (auto v : a.points) {
                v[3] += dt;
                data.push_back(v);
            }
        }
        if (data.size() < 150)
            return;
        std::sort(data.begin(), data.end(), [](auto &a, auto &b) { return a[3] < b[3]; });
        if (data.back()[3] - data.front()[3] >= 1)
            cloud->publish(packed(h, data, true));
    }
    void wheel(std::string frame, Stamp stamp, const geometry_msgs::msg::Twist &v, double var) {
        double t = sec(stamp), age = now().seconds() - t;
        if ((frame != "rear_axle" && frame != "/rear_axle") || age < -.05 || age > .3 ||
            t <= lastWheel || !std::isfinite(v.linear.x) || fabs(v.linear.x) > 6 ||
            !std::isfinite(var) || var < 0)
            return;
        lastWheel = t;
        Twist m;
        m.header.stamp = stamp;
        m.header.frame_id = "localization_base";
        m.twist.twist.linear.x = v.linear.x;
        m.twist.covariance[0] = std::max(.01, var);
        speed->publish(m);
        wheels << t - origin << "," << age << "," << v.linear.x << "," << v.angular.z << ",0\n";
    }
    // 扫描差分为全局 EKF 提供平面速度，长间隔下只保留满足物理约束的位姿。
    void lio(const Odom &m) {
        double t = sec(m.header.stamp), dt = t - prev, age = now().seconds() - t;
        if (dt <= 0)
            return;
        T imu = get(m), cur = imu * body.inverse(), prior = last;
        bool first = prev < 0;
        last = cur;
        prev = t;
        if (first || dt < num(cfg, "min_interval_s") || dt > num(cfg, "max_age_s") || age < -.15 ||
            age > num(cfg, "max_age_s"))
            return;
        V d = logR(prior.linear().transpose() * cur.linear());
        V w = d / dt, v = (prior.linear() * expR(d * .5)).transpose() *
                          (cur.translation() - prior.translation()) / dt;
        if (v.norm() > num(cfg, "max_speed_mps") || w.norm() > num(cfg, "max_rate_radps"))
            return;
        Twist obs;
        obs.header.stamp = m.header.stamp;
        obs.header.frame_id = "localization_base";
        obs.twist.twist.linear.x = v.x();
        obs.twist.twist.linear.y = v.y();
        obs.twist.twist.angular.z = w.z();
        for (int i = 0; i < 6; i++)
            obs.twist.covariance[7 * i] = 1e6;
        if (dt <= num(cfg, "max_interval_s")) {
            obs.twist.covariance[0] = obs.twist.covariance[7] = pow(num(cfg, "sigma_mps"), 2);
            obs.twist.covariance[35] = pow(num(cfg, "sigma_radps"), 2);
            laser->publish(obs);
        }
        P6 A = P6::Zero();
        A.topLeftCorner<3, 3>() = -imu.linear() * skew(body.inverse().translation());
        A.topRightCorner<3, 3>() = M::Identity();
        A.bottomLeftCorner<3, 3>() = imu.linear();
        Odom o;
        o.header.stamp = m.header.stamp;
        o.header.frame_id = "localization_odom";
        o.child_frame_id = "localization_base";
        o.twist = obs.twist;
        setPose(o, cur, A * covariance(m) * A.transpose());
        odom->publish(o);
        poses << t << "," << cur.translation().x() << "," << cur.translation().y() << "," << yaw(cur)
              << "," << v.x() << "," << v.y() << "," << w.z() << "\n";
    }

  public:
    explicit Adapter(fs::path path) : RosNode("lio_adapter", path), last(T::Identity()) {
        count = rig["rows"].size() - 2;
        body = matrix(rig["rows"][count]["pose"]);
        stride = local.at("point_stride");
        cfg = local.at("velocity");
        for (size_t i = 0; i < count; ++i) {
            auto r = rig["rows"][i];
            T tf = body.inverse() * matrix(r["pose"]);
            sub<Cloud>(r["topic"], [this, i, tf](const Cloud &c) { scan(i, tf, c); }, 10, true);
        }
        sub<Odom>("lio", [this](const Odom &o) { lio(o); });
        if (sources["selected_wheel"] == "/odom")
            sub<Odom>(
                "/odom",
                [this](const Odom &m) {
                    wheel(m.child_frame_id, m.header.stamp, m.twist.twist, m.twist.covariance[0]);
                },
                40, true);
        else if (sources["selected_wheel"].is_string())
            sub<geometry_msgs::msg::TwistStamped>(
                sources["selected_wheel"],
                [this](const geometry_msgs::msg::TwistStamped &m) {
                    wheel(m.header.frame_id, m.header.stamp, m.twist, 0);
                },
                40, true);
    }
};
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Adapter>(argv[1]));
    rclcpp::shutdown();
}
