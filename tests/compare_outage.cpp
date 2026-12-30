// 比较同一 Bag 的无注入对照和双断流回放。输出差异，不将对照当成独立真值。
#include "../src/fusion/common.hpp"
#include <iomanip>
#include <sstream>
using namespace lig;
struct Sample {
    double t;
    T p;
};
std::vector<Sample> loadTrajectory(const fs::path &dir) {
    std::ifstream f(dir/"trajectory.csv");
    std::string row;
    require(bool(std::getline(f,row)) && row=="bag_s,x,y,z,qx,qy,qz,qw","轨迹列名或顺序异常");
    std::vector<Sample> data;
    while (std::getline(f,row)) {
        std::replace(row.begin(),row.end(),',',' ');
        std::istringstream s(row);
        double t,x,y,z,qx,qy,qz,qw;
        require(bool(s>>t>>x>>y>>z>>qx>>qy>>qz>>qw) && (s>>std::ws).eof() &&
                std::isfinite(t) && (data.empty() || t>data.back().t),"轨迹行无效");
        data.push_back({t,pose({x,y,z}, Q(qw,qx,qy,qz))});
    }
    require(data.size()>=2,"轨迹不足");
    return data;
}
int main(int argc, char **argv) try {
    require(argc==3,"compare_outage 对照目录 双断流目录");
    const fs::path ref(argv[1]), test(argv[2]);
    require(!fs::exists(ref/"test_outage.json"),"对照中不可注入故障");
    require(read(ref/"sources.json").at("origin_ns")==read(test/"sources.json").at("origin_ns"),
            "Bag 起始时间不匹配");
    const auto fault=read(test/"test_outage.json");
    const double start=num(fault,"start"), duration=num(fault,"duration");
    const auto a=loadTrajectory(ref), b=loadTrajectory(test);
    double peak=0, nearest=1.e9, at=0, end=0, rms=0, horizontal=0;
    int n=0, skipped=0;
    for (const auto &x : b) {
        if (x.t<start || x.t>=start+duration) continue;
        auto hi=std::lower_bound(a.begin(),a.end(),x.t,
                                 [](const Sample &s,double t){return s.t<t;});
        if (hi==a.end() || (hi->t!=x.t && (hi==a.begin() || hi->t-(hi-1)->t>.25))) {
            ++skipped;
            continue;
        }
        const T p=hi->t==x.t ? hi->p : blend((hi-1)->p,hi->p,(x.t-(hi-1)->t)/(hi->t-(hi-1)->t));
        const V delta=x.p.translation()-p.translation();
        const double yawRef=yaw(p);
        end=std::abs(delta.y()*std::cos(yawRef)-delta.x()*std::sin(yawRef));
        peak=std::max(peak,end);
        rms+=end*end;
        ++n;
        const double dt=std::abs(x.t-start-std::min(60.,duration));
        if (dt<nearest) {
            nearest=dt;
            at=end;
            horizontal=delta.head<2>().norm();
        }
    }
    require(n>0 && nearest<.25,"没有可比较的目标时刻");
    std::cout<<test.filename()<<" frames="<<n<<" skipped="<<skipped<<std::fixed<<std::setprecision(2)
             <<" cm at_"<<std::min(60.,duration)<<"s="<<at*100<<" xy="<<horizontal*100
             <<" last="<<end*100<<" max="<<peak*100<<" rms="<<100*std::sqrt(rms/n)<<'\n';
    return skipped?2:0;
} catch(const std::exception &e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
