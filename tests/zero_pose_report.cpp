// 用正常回放首个对应位姿对齐坐标，再按参考车体横轴比较。输入为本实验的两个目录。
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
using namespace Eigen;
using Json = nlohmann::json;
using Pose = Isometry3d;
using Cov = Matrix<double,6,6>;

std::istringstream fields(std::string row) {
    std::replace(row.begin(), row.end(), ',', ' ');
    return std::istringstream(row);
}

int main(int argc, char **argv) {
    if (argc != 3) return 1;
    std::string dir = std::string(argv[1]) + "/";
    double origin = Json::parse(std::ifstream(dir+"sources.json")).at("origin_ns").get<double>() * 1e-9;
    auto rows = Json::parse(std::ifstream(dir+"bag_tf.json")).at("rows");
    Pose extrinsic = Pose::Identity();
    for (int i=0; i<3; ++i)
        for (int j=0; j<4; ++j)
            extrinsic.matrix()(i,j) = rows.at(rows.size()-2).at("pose").at(i).at(j);
    const Pose body = extrinsic.inverse();
    Matrix3d skew;
    Vector3d v = body.translation();
    skew << 0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;

    std::ifstream ref(std::string(argv[2])+"/trajectory.csv"), raw(dir+"raw.csv");
    std::map<double,Pose> poses;
    std::string line;
    std::getline(ref,line);
    while (std::getline(ref,line)) {
        double t,x,y,z,i,j,k,w;
        if (!(fields(line)>>t>>x>>y>>z>>i>>j>>k>>w)) return 2;
        poses[t] = Translation3d(x,y,z)*Quaterniond(w,i,j,k).normalized();
    }
    std::ofstream out(dir+"local_accuracy.csv");
    out << "elapsed_s,bag_s,lat_var_m2,lat_3sigma_m,major_var_m2,lat_diff_m,xy_diff_m\n" << std::setprecision(12);
    Pose alignment = Pose::Identity();
    double last = -1;
    while (std::getline(raw,line)) {
        auto f = fields(line);
        double stamp,dt;
        Pose imu = Pose::Identity();
        Cov P;
        f >> stamp >> dt >> imu.translation()[0] >> imu.translation()[1] >> imu.translation()[2];
        for (int i=0;i<3;i++) for (int j=0;j<3;j++) f >> imu.linear()(i,j);
        for (int i=0;i<6;i++) for (int j=0;j<6;j++) f >> P(i,j);
        if (!f || !P.allFinite() || dt<=last || (last<0 && (dt!=0 || !P.isZero()))) return 3;
        last=dt;
        if (dt>61) break;
        const Pose cur = imu*body;
        Matrix<double,3,6> J;
        J << Matrix3d::Identity(), -imu.linear()*skew;
        Matrix3d C = J*P*J.transpose();
        Vector3d lateral = cur.linear().col(1);
        double var = lateral.dot(C*lateral);
        double major = (C(0,0)+C(1,1)+std::hypot(C(0,0)-C(1,1),C(0,1)+C(1,0)))/2;
        if (var<0 || !std::isfinite(var)) return 4;
        double t=stamp-origin;
        auto b=poses.lower_bound(t);
        if (b==poses.begin() || b==poses.end()) return 5;
        auto a=std::prev(b);
        if (b->first-a->first>.25) return 6;
        double r=(t-a->first)/(b->first-a->first);
        Pose reference=Pose::Identity();
        reference.translation()=(1-r)*a->second.translation()+r*b->second.translation();
        reference.linear()=Quaterniond(a->second.linear()).slerp(r,Quaterniond(b->second.linear())).toRotationMatrix();
        if (dt==0) alignment=reference*cur.inverse();
        Vector3d diff=(alignment*cur).translation()-reference.translation();
        out << dt << ',' << t << ',' << var << ',' << 3*sqrt(var) << ',' << major << ','
            << reference.linear().col(1).dot(diff) << ',' << diff.head<2>().norm() << '\n';
    }
    return last>=60 && out ? 0 : 7;
}
