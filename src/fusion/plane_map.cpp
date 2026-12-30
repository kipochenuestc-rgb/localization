#include "plane_map.hpp"
#include <sstream>

namespace lig {
PlaneMap::PlaneMap(const J &settings) : cfg(settings), size(num(cfg,"cell_m")) {
    require(size >= .1 && size <= 10., "地图平面体素边长无效");
}
PlaneMap::Key PlaneMap::cell(const V &point) const {
    return {int(std::floor(point.x()/size)), int(std::floor(point.y()/size)),
            int(std::floor(point.z()/size))};
}

// 流式读取本工程导出的 binary XYZI。拒绝把其他 PCD 格式按固定偏移解析。
void PlaneMap::load(const fs::path &path) {
    std::ifstream file(path,std::ios::binary);
    require(bool(file),"无法读取平面地图 " + path.string());
    std::string line;
    std::map<std::string,std::string> header;
    while (std::getline(file,line)) {
        std::istringstream row(line);
        std::string key,token;
        if (!(row>>key) || key[0]=='#') continue;
        auto &value = header[key];
        while (row>>token) value += (value.empty()?"":" ")+token;
        if (key=="DATA") break;
    }
    require(header["FIELDS"]=="x y z intensity" && header["DATA"]=="binary" &&
            header["TYPE"]=="F F F F" && header["SIZE"]=="4 4 4 4" &&
            header["COUNT"]=="1 1 1 1", "平面地图需要 binary XYZI");
    const auto n=std::stoull(header.at("POINTS"));
    require(n>0 && n<=50000000, "地图点数超出限制");
    struct Stats {
        V sum=V::Zero();
        M outer=M::Zero();
        int count=0;
    };
    std::unordered_map<Key,Stats,Hash> stats;
    const size_t maxCells=cfg.at("max_cells");
    std::array<float,4> record;
    for (size_t i=0;i<n;++i) {
        if (!file.read(reinterpret_cast<char*>(record.data()),sizeof(record)))
            throw std::runtime_error("平面地图文件不完整");
        const V p(record[0],record[1],record[2]);
        if (!p.allFinite() || p.cwiseAbs().maxCoeff()>1.e6) continue;
        auto &s=stats[cell(p)];
        if (stats.size()>maxCells)
            throw std::runtime_error("平面地图超过内存预算");
        s.sum+=p;
        s.outer.noalias()+=p*p.transpose();
        ++s.count;
    }
    patches.clear();
    for (const auto &[key,s] : stats) {
        if (s.count<8) continue;
        const V mean=s.sum/s.count;
        Eigen::SelfAdjointEigenSolver<M> eig(s.outer/s.count-mean*mean.transpose());
        if (eig.info()!=Eigen::Success) continue;
        const auto &v=eig.eigenvalues();
        // 剔除线、角点和混合表面。最小特征值代表法向厚度的方差。
        if (v[1]<.01*size*size || v[0]>.10*v[1] || v[0]>.05*.05) continue;
        patches.emplace(key,Patch{mean,eig.eigenvectors().col(0)});
    }
    require(!patches.empty(),"地图中没有可辨识平面");
}

// 每个点只查询一次所属体素，不迭代搜索。每个平面最多一票，防止密集地面主导解算。
PlaneMap::Result PlaneMap::match(const std::vector<V> &scan, const T &seed) const {
    Result result;
    if (!seed.matrix().allFinite()) return result;
    struct Hit {
        V sum=V::Zero();
        int n=0;
    };
    std::unordered_map<const Patch*,Hit> hits;
    hits.reserve(scan.size()/3);
    for (const auto &p : scan) {
        if (!p.allFinite() || p.squaredNorm()>1600 || p.squaredNorm()<2.25) continue;
        const V world=seed*p;
        if (world.cwiseAbs().maxCoeff()>1.e6) continue;
        const auto it=patches.find(cell(world));
        if (it==patches.end()) continue;
        auto &h=hits[&it->second];
        h.sum+=world;
        ++h.n;
    }
    P6 H=P6::Zero();
    V6 b=V6::Zero();
    double rss=0, weight=0;
    int walls=0;
    const double maxResidual=c("gate_m");
    for (const auto &[patch,h] : hits) {
        const V world=h.sum/h.n;
        const V &normal=patch->normal;
        const double r=normal.dot(world-patch->mean);
        if (std::abs(r)>maxResidual) continue;
        const double w=1./(1.+std::pow(r/(maxResidual/2.),2));
        V6 j;
        j << normal,(world-seed.translation()).cross(normal);
        H.noalias()+=w*j*j.transpose();
        b.noalias()-=w*r*j;
        rss+=w*r*r;
        weight+=w;
        walls+=std::abs(normal.z())<.55;
        ++result.count;
    }
    if (result.count<cfg.at("min_planes").get<int>() || walls<cfg.at("min_vertical").get<int>())
        return result;
    result.rms=std::sqrt(rss/weight);
    if (result.rms>c("max_rms_m") || result.count<c("min_inlier_fraction")*hits.size()) {
        result.reason="bad_residual";
        return result;
    }
    // 要求六个自由度均有可用信息。平行墙缺少沿道路方向的约束，禁止把弱方向视为已定位。
    Eigen::LDLT<P6> solve(H);
    if (solve.info()!=Eigen::Success || solve.vectorD().minCoeff()<1.e-6) {
        result.reason="degenerate";
        return result;
    }
    result.delta=solve.solve(b);
    if (!result.delta.allFinite() || result.delta.head<3>().norm()>c("max_translation_m") ||
        result.delta.tail<3>().norm()>rad*c("max_rotation_deg")) {
        result.reason="large_innovation";
        return result;
    }
    // 跨体素相关和地图系统误差不会随点数增加而消失，按单块噪声和整图系统项分别计入。
    const double noise=std::max(c("patch_sigma_m"),2*result.rms);
    result.covariance=solve.solve(P6::Identity())*(noise*noise);
    result.covariance.diagonal().head<3>().array()+=std::pow(c("map_sigma_m"),2);
    result.covariance.diagonal().tail<3>().array()+=std::pow(rad*c("map_angle_deg"),2);
    const auto &R=result.covariance;
    if (!valid(R) || sigma(R)>c("max_xy_sigma_m") || R(2,2)>.15*.15 ||
        R.diagonal().tail<3>().maxCoeff()>std::pow(rad*c("max_angle_sigma_deg"),2)) {
        result.reason="weak_geometry";
        return result;
    }
    result.reason="matched";
    return result;
}

// 两个估计共用激光数据，使用固定等权的协方差交集。不得把它们当作独立测量重复计数。
bool intersectPose(const T &pose, const P6 &prior, const PlaneMap::Result &obs,
                   T &corrected, P6 &cov) {
    if (obs.reason!="matched" || !valid(prior) || !valid(obs.covariance)) return false;
    const Eigen::LDLT<P6> a(prior), b(obs.covariance);
    if (a.info()!=Eigen::Success || b.info()!=Eigen::Success ||
        a.vectorD().minCoeff()<=0 || b.vectorD().minCoeff()<=0) return false;
    const P6 infoA=a.solve(P6::Identity()), infoB=b.solve(P6::Identity());
    const Eigen::LDLT<P6> joint(.5*(infoA+infoB));
    if (joint.info()!=Eigen::Success || joint.vectorD().minCoeff()<=0) return false;
    cov=joint.solve(P6::Identity());
    cov=((cov+cov.transpose())*.5).eval();
    const V6 delta=cov*(.5*infoB*obs.delta);
    corrected=pose;
    corrected.translation()+=delta.head<3>();
    corrected.linear()=expR(delta.tail<3>())*pose.linear();
    return corrected.matrix().allFinite() && valid(cov);
}
} // namespace lig
