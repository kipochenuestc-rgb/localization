#include "ndt_localizer.hpp"

#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

namespace ndt_localization {

// 用稀疏点的截断近邻误差筛选位置和航向候选，再对最佳候选执行 NDT。
NdtLocalizer::Registration NdtLocalizer::SearchInitialPose(
    const Cloud::ConstPtr& source, const Eigen::Matrix4f& guess) {
  constexpr double kRadiansPerDegree = 3.14159265358979323846 / 180.0;
  const auto started = std::chrono::steady_clock::now();
  struct Seed {
    Eigen::Matrix4f pose;
    double score;
    double yaw;
    double x;
    double y;
  };
  std::vector<Seed> seeds;
  const int angles = static_cast<int>(std::ceil(360.0 / initial_search_yaw_step_deg_));
  const int steps = static_cast<int>(std::ceil(
      initial_search_position_radius_m_ / initial_search_position_step_m_));
  // 截取最多 400 个空间样本，避免大范围搜索重复计算整帧点云。
  Cloud sample;
  const size_t stride = std::max<size_t>(1, source->size() / 400);
  for (size_t i = 0; i < source->size(); i += stride) sample.push_back((*source)[i]);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  for (int x = -steps; x <= steps; ++x) {
    for (int y = -steps; y <= steps; ++y) {
      const double dx = std::clamp(x * initial_search_position_step_m_,
          -initial_search_position_radius_m_, initial_search_position_radius_m_);
      const double dy = std::clamp(y * initial_search_position_step_m_,
          -initial_search_position_radius_m_, initial_search_position_radius_m_);
      if (std::hypot(dx, dy) > initial_search_position_radius_m_) continue;
      for (int angle = 0; angle < angles; ++angle) {
        const double yaw = angle * initial_search_yaw_step_deg_;
        Eigen::Matrix4f pose = guess;
        pose.block<3, 3>(0, 0) = Eigen::AngleAxisf(
            static_cast<float>(yaw * kRadiansPerDegree), Eigen::Vector3f::UnitZ())
            .toRotationMatrix() * guess.block<3, 3>(0, 0);
        pose(0, 3) += static_cast<float>(dx);
        pose(1, 3) += static_cast<float>(dy);
        Cloud transformed;
        pcl::transformPointCloud(sample, transformed, pose);
        double score = 0.0;
        for (const auto& point : transformed) {
          const bool found = target_tree_.nearestKSearch(point, 1, indices, distances) > 0;
          score += found ? std::min<double>(distances[0], 9.0) : 9.0;
        }
        seeds.push_back({pose, score / sample.size(), yaw, dx, dy});
      }
    }
  }
  std::stable_sort(seeds.begin(), seeds.end(),
      [](const Seed& left, const Seed& right) { return left.score < right.score; });
  Registration best;
  best.pose = guess;
  const int count = std::min<int>(initial_search_max_candidates_, seeds.size());
  const double rotation_limit = rotation_limit_ +
      initial_search_yaw_step_deg_ * kRadiansPerDegree / 2.0;
  for (int index = 0; index < count; ++index) {
    const auto& seed = seeds[index];
    Registration result = RegisterScan(source, seed.pose);
    result.search_candidates = count;
    result.accepted = IsAccepted(result, rotation_limit);
    result.search_yaw_offset_deg = seed.yaw;
    result.search_offset_x_m = seed.x;
    result.search_offset_y_m = seed.y;
    if ((result.accepted && !best.accepted) ||
        (result.accepted == best.accepted && result.fitness < best.fitness)) {
      best = std::move(result);
    }
  }
  best.search_seeds = seeds.size();
  best.search_candidates = count;
  best.compute_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started).count();
  return best;
}

}  // namespace ndt_localization
