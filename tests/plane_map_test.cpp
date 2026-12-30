#include "../src/fusion/plane_map.hpp"
#include <cstdio>
using namespace lig;

// 构造正交的三个面。每个体素都有多个扫描点，不能按点数重复增加信息量。
int main(int argc, char **argv) {
    require(argc==2, "需要全局参数文件");
    auto settings=config(argv[1]).at("map_geometry");
    constexpr double size=1.2;
    settings["cell_m"]=size;
    std::vector<V> cloud, walls;
    for (int axis=0;axis<3;++axis) {
        for (int i=-6;i<6;++i) {
            for (int j=-6;j<6;++j) {
                for (int a=0;a<4;++a) {
                    for (int b=0;b<4;++b) {
                        V p;
                        p[axis]=7.5*size;
                        p[(axis+1)%3]=(i+.2+.2*a)*size;
                        p[(axis+2)%3]=(j+.2+.2*b)*size;
                        cloud.push_back(p);
                        if (axis==0) walls.push_back(p);
                    }
                }
            }
        }
    }
    const fs::path path="synthetic_geometry_test.pcd";
    {
        std::ofstream out(path,std::ios::binary);
        out<<"FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
              "POINTS "<<cloud.size()<<"\nDATA binary\n";
        for (const auto &p:cloud) {
            const float r[]={float(p.x()),float(p.y()),float(p.z()),0};
            out.write(reinterpret_cast<const char*>(r),sizeof(r));
        }
    }
    PlaneMap map(settings);
    map.load(path);
    fs::remove(path);
    T seed=T::Identity();
    seed.translation()=V(.035,-.04,.01);
    seed.linear()=expR(V(0,0,.003));
    auto obs=map.match(cloud,seed);
    require(obs.reason=="matched" && obs.count==432 && valid(obs.covariance),"三面约束可观测且不重复计数");
    require((seed.translation()+obs.delta.head<3>()).norm()<.001 &&
            std::abs(obs.delta(5)+.003)<1.e-5,"恢复已知偏移与角差");
    P6 cov;
    T corrected;
    require(intersectPose(seed,obs.covariance,obs,corrected,cov) &&
            cov.isApprox(obs.covariance) && corrected.translation().norm()<seed.translation().norm(),
            "同方差的相关观测不可把方差减半");
    require(map.match(walls,seed).reason=="degenerate","单个方向不允许重置完整位姿");
    require(map.match({},seed).reason=="insufficient_planes","空扫描不校正");
    require(!intersectPose(seed,P6::Zero(),obs,corrected,cov),"无效协方差拒绝更新");
    for (auto &p:cloud) p*=1.06;
    require(map.match(cloud,seed).reason!="matched","大偏差地图拒绝匹配");
}
