// 从连续、未屏蔽的回放生成重叠窗口。窗口内只用局部增量，绝对位姿仅作事后对照。
#include "../src/fusion/common.hpp"
#include <sstream>
#include <iomanip>
using namespace lig;
struct Point {
    double t;
    T local, world;
    int segment;
};
struct Pair {
    double t;
    T link;
    int segment;
};
// pose_links 中的四元数按 xyzw 顺序保存。
T readPose(std::istream &row) {
    double x,y,z,i,j,k,w;
    require(bool(row>>x>>y>>z>>i>>j>>k>>w), "位姿行缺少字段");
    return pose({x,y,z},Q(w,i,j,k));
}
// 跳过含恢复、丢失和时间断点的窗口。时间均相对于本包的传感器起点。
int main(int argc,char **argv) try {
    require(argc==2,"dr_windows 回放目录");
    const fs::path dir(argv[1]);
    require(!fs::exists(dir/"test_outage.json"),"只允许未注入故障的回放");
    const double origin=num(read(dir/"sources.json"),"origin_ns")*1.e-9;
    std::ifstream links(dir/"pose_links.csv"), quality(dir/"quality.jsonl");
    std::vector<Point> samples;
    std::vector<Pair> history;
    std::string line;
    std::getline(links,line);
    int segment=0;
    while(std::getline(links,line)){
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream row(line);
        double t;
        std::string source;
        require(bool(row>>t>>source),"无效记录");
        if(source!="ekf"){++segment;continue;}
        if(!samples.empty() && (t<=samples.back().t || t-samples.back().t>.25)) ++segment;
        readPose(row);
        samples.push_back({t,readPose(row),readPose(row),segment});
    }
    require(samples.size()>100,"有效定位时间不足");
    while(std::getline(quality,line)){
        auto q=J::parse(line);
        if(!q.at("accepted").get<bool>() || q.value("relaxed",false)) continue;
        double t=num(q,"stamp_s")-origin;
        auto b=std::lower_bound(samples.begin(),samples.end(),t,[](auto &s,double x){return s.t<x;});
        if(b==samples.begin()||b==samples.end()) continue;
        auto a=b-1;
        if(a->segment!=b->segment) continue;
        T local=blend(a->local,b->local,(t-a->t)/(b->t-a->t));
        history.push_back({t,pose(q["pose"])*local.inverse(),a->segment});
    }
    std::ofstream out(dir/"window_errors.csv");
    out<<"start_s,horizon_s,span_m,turn_deg,fit_sd_deg,lateral_m,longitudinal_m,yaw_deg,n\n"<<std::setprecision(10);
    int windows=0;
    double prev=-1;
    for(auto &p:samples) {
        if(p.t-prev<.95) continue;
        std::vector<M> links;
        for(auto &s:history)
            if(s.segment==p.segment && s.t<=p.t-.25 && s.t>=p.t-10) links.push_back(s.link.linear());
        if(links.size()<30)continue;
        prev=p.t;
        M R=links.front();
        for(int k=0;k<2;++k) {
            V sum=V::Zero();
            for(auto &r:links) sum+=logR(r*R.transpose());
            R=expR(sum/links.size())*R;
        }
        double scatter=0;
        for(auto &r:links) scatter+=pow(logR(r*R.transpose()).z()/rad,2);
        for(double h:{3.,10.,20.,30.,45.,60.}){
            auto end=std::lower_bound(samples.begin(),samples.end(),p.t+h,
                                     [](auto &s,double x){return s.t<x;});
            if(end==samples.end()||end->segment!=p.segment)continue;
            auto a=end-1;
            const double f=(p.t+h-a->t)/(end->t-a->t);
            T local=blend(a->local,end->local,f), world=blend(a->world,end->world,f);
            V delta=R*(local.translation()-p.local.translation());
            V e=world.linear().transpose()*(p.world.translation()+delta-world.translation());
            M d=world.linear().transpose()*R*local.linear();
            out<<p.t<<','<<h<<','<<delta.head<2>().norm()<<','
               <<std::remainder(yaw(local)-yaw(p.local),2*M_PI)/rad<<','
               <<std::sqrt(scatter/links.size())<<','<<e.y()<<','<<e.x()<<','
               <<logR(d).z()/rad<<','<<links.size()<<'\n';
            ++windows;
        }
    }
    require(windows>0 && out,"无完整窗口或写入失败");
    return 0;
} catch(const std::exception &e){
    std::cerr<<e.what()<<std::endl;
    return 1;
}
