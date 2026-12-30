#include "../src/fusion/submap.hpp"
using namespace lig;
int main() {
    Submap sm{{{"window_s", 2.}, {"voxel_m", 1.}, {"rate_hz", 10.}, {"distance_m", 1.},
               {"angle_deg", 5.}, {"max_frames", 2}, {"min_hits", 2}, {"max_extra_points", 2}}};
    // 输入为局部世界系坐标。将同一体素内多点、非关键帧与不同新旧程度的历史点混合。
    auto run = [&](double t, float x, std::vector<float> world, std::vector<float> expected) {
        T p = T::Identity();
        p.translation().x() = x;
        std::vector<std::array<float, 4>> data;
        for (float w : world)
            data.push_back({w-x,0,0,0});
        auto cloud = sm.build(packed(std_msgs::msg::Header{},data,false),t,p);
        require(cloud && cloud->width == world.size()+expected.size(), "补点数量");
        for (size_t i=0; i<expected.size(); ++i)
            require(std::abs(point(*cloud,world.size()+i).x()+x-expected[i])<1.e-5,
                    "取最新关键帧首个点，按体素键排序并均匀抽样");
    };
    run(1,0,{3.1f,2.1f,1.1f,1.2f,-.3f},{});
    run(1.1,.1f,{1.3f},{});
    run(1.2,1,{3.4f,3.5f,2.4f,1.4f,1.5f,-.4f},{});
    run(1.3,1.1f,{8.f},{-.4f,2.4f});
    run(1.4,1.2f,{1.8f,2.8f},{-.4f,3.4f});
    run(1.5,2,{1.7f},{-.4f,2.4f});
    run(1.6,2.1f,{8.f},{1.7f});
    run(4,3,{9.f},{});
    require(sm.cells.size()==1 && sm.history.size()==1, "按时间过期");
    sm.build(packed(std_msgs::msg::Header{}, {}, false),4.1,std::nullopt);
    require(sm.cells.empty() && sm.history.empty(), "局部位姿失效清除历史");
}
