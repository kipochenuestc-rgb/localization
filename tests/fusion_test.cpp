#include "../src/fusion/tracking.hpp"
using namespace lig;
int main(int argc, char **argv) {
    require(argc == 2, "需要参数文件");
    J cfg = config(argv[1]);
    Tracking tr(cfg);
    Manager m(cfg);
    T p = T::Identity();
    P6 P = P6::Identity() * .0001;
    // 未知相关性不能通过相减抵消。完全反相关且方差相等时，差分可达四倍方差。
    require(correlatedBound(P, P).isApprox(4 * P), "跨帧相关性上界");
    P6 spin = P6::Zero();
    spin(5, 5) = .01;
    P6 projected = relativeBound(spin, P6::Zero(), V(2, 0, 0), expR(V(0, 0, M_PI / 2)));
    require(valid(projected) && fabs(projected(0, 0) - .04) < 1e-9 &&
                fabs(projected(0, 5) + .02) < 1e-9,
            "位移杠杆和坐标转换");
    Tracking probe(cfg);
    require(probe.scan(1., p, P), "局部协方差种子");
    probe.absolute(1., p, {p, P});
    require(probe.predict(1., p)->cov.isApprox(P), "同一锚点不重复累计");
    probe.motion({1.1, V::Zero(), V::Zero(), .04, .01});
    auto extrapolated = probe.localCovariance(1.1, p);
    require(extrapolated && (*extrapolated)(0, 0) > .0004, "外推速度不确定度");
    auto uncertain = probe;
    require(probe.scan(1.2, p, P) && uncertain.scan(1.2, p, 9 * P), "两组终点协方差");
    require(uncertain.localCovariance(1.1, p)->isApprox(5 * P), "插值协方差");
    auto low = probe.predict(1.2, p), high = uncertain.predict(1.2, p);
    require(low && high && sigma(high->cov) > sigma(low->cov) && valid(high->cov), "终点方差参与传播");
    require(!uncertain.scan(1.3, p, P6::Zero()) && !uncertain.predict(1.3, p), "失效清理锚点");
    // EKF 正常但错过一帧局部位姿，下一帧 NDT 过期。使用上次配对，不能刷新预算。
    Tracking gap(cfg);
    Manager brief(cfg);
    gap.scan(2.,p,P);
    gap.motion({2.,V::Zero(),V::Zero()});
    gap.track(p,2.);
    gap.absolute(2.,p,{p,P});
    brief.state="DEGRADED";
    brief.mode="ndt";
    brief.anchor=2.;
    brief.ndtTime=2.15;
    gap.absolute(2.2,{}, {p,P});
    brief.commitAbsolute(2.2,gap,{});
    require(gap.awaitingLocal() && brief.anchor==2., "未配对的绝对位姿不重置推算预算");
    gap.scan(2.3,p,P);
    gap.motion({2.3,V::Zero(),V::Zero()});
    brief.ndtTime=-1;
    auto mismatched=brief;
    auto late=brief;
    T wrong=p;
    wrong.translation().x()=3.;
    mismatched.select(2.3,{wrong,P},0.,gap,p,{});
    require(mismatched.state=="LOST" && mismatched.reason=="local_rejoin_mismatch","拒绝跨跳变的旧锚点");
    brief.select(2.3,{p,P},0.,gap,p,{});
    require(brief.mode=="laser" && gap.predict(2.3,p)->cov(0,0)>P(0,0),"短时缺帧后保留增量误差");
    gap.scan(2.6,p,P);
    gap.motion({2.6,V::Zero(),V::Zero()});
    late.select(2.6,{p,P},0.,gap,p,{});
    require(late.state=="LOST","不得接续超过局部时限的锚点");
    gap.absolute(2.6,{}, {p,P});
    require(!gap.predict(2.6,p),"长时间无法配对时清理锚点");
    // 相同速度预测下，时间窗两侧不能因切换公式而跳变。
    Tracking warmed(cfg);
    warmed.setWheelEnabled(true);
    for (int i = 0; i < 30; ++i) {
        double t = 1 + .1 * i;
        warmed.motion({t, V::Zero(), V::Zero(), .04, .01});
        require(warmed.scan(t, p, P), "短时预测校验");
    }
    warmed.wheel(4.1);
    warmed.motion({4.1, V::Zero(), V::Zero(), .04, .01});
    const auto before = warmed.localCovariance(4.14999, p);
    const auto after = warmed.localCovariance(4.15001, p);
    require(before && after && (*after - *before).norm() < 1.e-6, "外推窗口连续性");
    require(sigma(*warmed.localCovariance(4.28, p)) > sigma(*after), "迟到预算增长");
    require(warmed.wheelStale(4.41) && !warmed.wheelStale(4.15), "轮速超时");
    // 静止只改变已确认区间的时间漂移，不改变实际位置，不允许用中断或缺失的轮速确认静止。
    Tracking parked(cfg);
    parked.setWheelEnabled(true);
    for (int i=0; i<=40; ++i) {
        const double t = 1 + .1*i;
        parked.wheel(t, .001);
        parked.motion({t,V::Zero(),V::Zero()});
        require(parked.scan(t,p,P), "静止扫描");
        parked.track(p,t);
        if (!i) parked.absolute(t,p,{p,P});
    }
    const double confirmed = parked.stationarySeconds();
    require(parked.stationary() && std::abs(confirmed-3.)<1.e-6, "静止确认期不得追溯");
    DriftBudget stillBudget;
    auto atRest = parked.predict(5,p,&stillBudget);
    require(atRest && atRest->pose.isApprox(p) && valid(atRest->cov) &&
                std::abs(stillBudget.residual(0,0)-pow(num(cfg["manager"],"drift_m_sqrt_s"),2)-
                         confirmed*pow(num(cfg["manager"],"still_drift_m_sqrt_s"),2))<1.e-9,
            "静止累计保留非零漂移");
    auto staleWheel = parked, turning = parked, creep = parked, disabled = parked;
    staleWheel.motion({5.31,V::Zero(),V::Zero()});
    staleWheel.scan(5.31,p,P);
    staleWheel.track(p,5.31);
    require(!staleWheel.stationary() && staleWheel.stationarySeconds()==confirmed, "轮速断流退出静止");
    turning.motion({5.01,V::Zero(),V::UnitZ()});
    turning.motion({5.02,V::Zero(),V::Zero()});
    turning.track(p,5.1);
    require(!turning.stationary(), "短暂转动重新确认");
    T moved = p;
    moved.translation().x()=.05;
    creep.scan(5.1,moved,P);
    creep.track(moved,5.1);
    require(!creep.stationary() && creep.distance>.04, "激光检测到蠕动");
    disabled.setWheelEnabled(false);
    disabled.track(p,5.1);
    require(!disabled.stationary(), "未启用轮速不允许静止");
    parked.wheel(5.1,1.);
    require(!parked.stationary(), "起步立即释放");
    parked.clear();
    require(parked.stationarySeconds()==0, "失效清理静止预算");
    Tracking rear(cfg);
    rear.setWheelEnabled(true);
    rear.setRearArm({-1.,0.,0.});
    rear.wheel(1.,1.);
    require(rear.scan(1.,p,P), "后轴预测起点");
    rear.motion({1.1, V::UnitX(), {0,0,.1}, .04,.0001});
    require(rear.rearActive(1.1) && rear.at(1.1)->translation().y()>.005,
            "后轴速度约束包含转动杠杆");
    rear.motion({1.5, V::UnitX(), V::Zero(), .04,.0001});
    require(!rear.rearActive(1.5), "超时轮速不得约束预测");
    // 冷启动不把高不确定度的种子报告成正式定位，运行中原样报告变差的结果。
    Manager init(cfg);
    init.ndtTime = 9.0;
    init.ndtPose = p;
    P6 wide = P6::Identity() * .04;
    init.select(9., {p, wide}, 0., tr, {}, {});
    require(init.state == "INITIALIZING" && init.mode == "unavailable" &&
                init.reason == "waiting_initial_covariance",
            "等待初始收敛");
    init.select(9.1, {p, P}, 0., tr, {}, {});
    require(init.mode == "ndt", "收敛后开始发布");
    init.select(9.2, {p, wide}, 0., tr, {}, {});
    require(init.mode == "ndt", "运行后不屏蔽精度告警");
    init.lose("ekf_timeout");
    init.observe(9.3, true, false, p, {});
    init.observe(9.4, true, false, p, {});
    init.select(9.4, {p, wide}, 0., tr, {}, {});
    require(init.state == "LOST" && init.mode == "unavailable" &&
                init.reason == "waiting_initial_covariance",
            "重定位也要等待收敛");
    init.select(9.5, {p, P}, 0., tr, {}, {});
    require(init.mode == "ndt", "重定位收敛后恢复输出");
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
    auto oldFix = fallback;
    oldFix.select(11.1, {p, P}, 1, tr, p, {10.7, p.translation(), true, true, 1});
    require(oldFix.mode == "laser", "旧固定解不接管");
    fallback.select(12.8, {p, P}, 1, tr, {}, {11, p.translation(), true, true, 1});
    require(fallback.state == "LOST" && fallback.mode == "unavailable", "过期输入必须停发");
    auto bridge = oldFix;
    bridge.anchor = 10.9;
    auto stale = tr;
    stale.motion({11.2, V::UnitX(), V::Zero()});
    stale.motion({11.4, V::UnitX(), V::Zero()});
    bridge.select(11.4, {p, P}, 1, stale, stale.at(11.4), {});
    bridge.commitAbsolute(11.4, stale, {});
    require(bridge.mode == "laser" && bridge.reason == "waiting_fresh_scan" &&
                bridge.anchor == 10.9, "等待扫描时保持真实的绝对观测时间");
    bridge.select(11.6, {p, P}, 1, stale, {}, {});
    require(bridge.state == "LOST", "等待扫描不可绕过局部超时保护");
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
    DriftBudget terms;
    auto result = tr.predict(71.1, p, &terms);
    const double drift = pow(num(cfg["manager"],"drift_m_per_m") * tr.distance,2)
                       + 60.1 * pow(num(cfg["manager"],"drift_m_sqrt_s"),2);
    require(a && result && valid(a->cov) && fabs(terms.residual(0,0)-drift)<1.e-8 &&
                a->cov(1,1)>=drift+terms.global(1,1) && terms.global(1,1)>.04,
            "保留漂移预算及全局锚点的航向杠杆");
    // 局部地图观测只校正传播起点，不改变断流计时、总距离及硬保护。
    auto aided = tr;
    const double travelled = aided.distance;
    require(!aided.correctGeometry(71.2,p,{p,P},71.1),"禁止未来几何观测");
    require(!aided.correctGeometry(70.3,*aided.at(70.3),{p,P},71.1),"拒绝过期地图匹配");
    const auto scanPose=aided.at(71.);
    require(scanPose && aided.correctGeometry(71.,*scanPose,{*scanPose,P},71.1),
            "扫描时刻更新地图锚点");
    require(aided.frozen && aided.geometryStamp()==71. && aided.distance==travelled &&
            aided.predict(71.1,p)->pose.isApprox(p) && !aided.geometryReady(71.),
            "保持实际里程，禁止重复更新");
    auto held=m;
    held.anchor=0;
    held.select(71.11,{p,P},1,aided,p,{});
    require(held.reason=="dr_time","几何辅助不延长推算时限");
    aided.clear();
    require(aided.geometryStamp()<0 && !aided.geometryReady(71.),"重置清除几何状态");
    auto expired = m;
    expired.anchor = 0;
    expired.select(71.11, {p, P}, 1, tr, p, {});
    require(expired.reason == "dr_time", "时间上限");
    auto resumed = tr;
    T corrected = p;
    corrected.translation().y() += 1;
    auto waiting = resumed;
    auto weak = waiting.absolute(71.1, p, {corrected, P6::Identity()});
    require(weak.pose.isApprox(p) && weak.cov.isApprox(a->cov) && waiting.frozen,
            "不直接混合未收敛的 EKF");
    auto first = resumed.absolute(71.1, p, {corrected, P});
    require(first.pose.isApprox(p) && resumed.source == "rejoining", "恢复首帧连续");
    require(valid(first.cov) && first.cov.isApprox(a->cov), "恢复首帧保留推算不确定度");
    auto pending = m;
    pending.ndtTime = 71.1;
    pending.ndtPose = corrected;
    pending.select(71.11, {corrected, P}, 1, resumed, p, {});
    pending.commitAbsolute(71.11, resumed, {});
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
    pending.mode = "ndt";
    pending.ndtTime = 73.1;
    pending.commitAbsolute(73.2, resumed, {});
    require(pending.anchor == 73.1 && pending.distance < .11, "恢复完成当帧刷新锚点");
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
