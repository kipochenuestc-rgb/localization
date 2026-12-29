#include "../src/fusion/tracking.hpp"
using namespace lig;
int main(int argc, char **argv) {
    require(argc == 2, "需要参数文件");
    J cfg = config(argv[1]);
    Tracking tr(cfg);
    Manager m(cfg);
    T p = T::Identity();
    P6 P = P6::Identity() * .0001;
    for (int i = 0; i <= 10; i++) {
        double t = 10 + i * .1;
        p.translation().x() = i * .1;
        require(tr.scan(t, p, P), "局部扫描");
        tr.motion({t, V::UnitX(), V::Zero()});
        tr.remember(t, p, 1);
        tr.absolute(t, p, {p, P});
    }
    require(fabs(tr.at(10.55)->translation().x() - .55) < 1e-6, "插值");
    require(!tr.at(12), "超时");
    require(tr.fit(11.01).x() >= 5, "历史拟合");
    // 历史方向与当前姿态不一致时，必须保留普通推算门限。
    auto inconsistent = tr;
    T rotated = p;
    rotated.linear() = expR({0, 0, 6 * rad});
    inconsistent.absolute(11, p, {rotated, P});
    require(inconsistent.fit(11.01).x() == 0 && !inconsistent.fitted &&
                inconsistent.fitReason == "inconsistent_anchor",
            "拒绝过大的姿态修正");
    Manager fallback(cfg);
    fallback.anchor = 11;
    fallback.state = "NORMAL";
    fallback.select(11.02, {p, P}, 1, tr, p, {11, p.translation(), true, true, 1});
    require(fallback.mode == "gnss", "卫星接管");
    fallback.select(12.8, {p, P}, 1, tr, {}, {11, p.translation(), true, true, 1});
    require(fallback.state == "LOST" && fallback.mode == "unavailable", "过期输入必须停发");
    tr.freeze();
    m.anchor = 11;
    m.state = "DEAD_RECKONING";
    for (int i = 1; i <= 601; i++) {
        double t = 11 + i * .1;
        p.translation().x() += .1;
        tr.motion({t, V::UnitX(), V::Zero()});
        require(tr.scan(t, p, P), "推算扫描");
        tr.track(p);
        m.select(t, {p, P}, 1, tr, p, {});
        require(m.mode == "laser", "一分钟连续性");
    }
    auto a = tr.predict(71.1, p);
    require(a && valid(a->cov) && sigma(a->cov) > .6, "漂移方差");
    auto expired = m;
    expired.anchor = 0;
    expired.select(71.11, {p, P}, 1, tr, p, {});
    require(expired.reason == "dr_time", "时间上限");
    auto resumed = tr;
    T corrected = p;
    corrected.translation().y() += 1;
    auto first = resumed.absolute(71.1, p, {corrected, P});
    require(first.pose.isApprox(p) && resumed.source == "rejoining", "恢复首帧连续");
    auto pending = m;
    pending.ndtTime = 71.1;
    pending.ndtPose = corrected;
    pending.select(71.11, {corrected, P}, 1, resumed, p, {});
    require(pending.mode == "ndt" && pending.anchor == 11 && pending.distance >= 60,
            "恢复过渡不能重置推算预算");
    auto partial = resumed.absolute(71.3, p, {corrected, P});
    resumed.motion({71.61, V::UnitX(), V::Zero()});
    require(resumed.scan(71.61, p, P), "过渡期局部扫描");
    pending.select(71.61, {corrected, P}, 1, resumed, p, {});
    require(pending.mode == "laser" && resumed.fitted &&
                resumed.predict(71.61, p)->pose.isApprox(partial.pose),
            "迟到期间沿用原拟合并保持位置连续");
    auto last = resumed.absolute(73.2, p, {corrected, P});
    require(last.pose.isApprox(corrected) && !resumed.frozen, "恢复过渡完成");
    m.distance = 81;
    m.select(71.11, {p, P}, 1, tr, p, {});
    require(m.reason == "dr_distance", "限距");
    require(m.observe(72, true, false, p, {}) == 0 && m.observe(72.2, true, false, p, {}) > 1,
            "双帧恢复");
    T jump = p;
    jump.translation().y() = 10;
    require(!tr.scan(71.2, jump, P) && !tr.predict(71.2, p), "跳变清空");
    P(0, 0) = -1;
    require(!valid(P), "非法方差");
}
