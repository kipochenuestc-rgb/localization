#include "ndt_localizer.hpp"

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace ndt_localization {
namespace {

// 将外部提供的定位初始位置和欧拉角转换为矩阵。
Eigen::Matrix4f InitialPoseMatrix(const std::vector<double>& values) {
  const Eigen::AngleAxisf yaw(values[5], Eigen::Vector3f::UnitZ());
  const Eigen::AngleAxisf pitch(values[4], Eigen::Vector3f::UnitY());
  const Eigen::AngleAxisf roll(values[3], Eigen::Vector3f::UnitX());
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix.block<3, 3>(0, 0) = (yaw * pitch * roll).toRotationMatrix();
  matrix.block<3, 1>(0, 3) = Eigen::Vector3f(values[0], values[1], values[2]);
  return matrix;
}

// 计算两个旋转矩阵之间的最小角度差。
double RotationDifference(const Eigen::Matrix4f& left,
                          const Eigen::Matrix4f& right) {
  const Eigen::Matrix3f delta =
      left.block<3, 3>(0, 0).transpose() * right.block<3, 3>(0, 0);
  return Eigen::AngleAxisf(delta).angle();
}

}  // namespace

// 加载配置、地图和 NDT 优化器，并连接定位话题。
NdtLocalizer::NdtLocalizer() : Node("ndt_map_localizer") {
  LoadParameters();
  LoadMap();
  ConfigureRegistration();
  CreatePublishers();
  CreateSubscriptions();
  map_timer_ = create_wall_timer(std::chrono::seconds(2),
                                 std::bind(&NdtLocalizer::PublishMap, this));
  PublishMap();
  RCLCPP_INFO(get_logger(), "NDT 地图已加载，共 %zu 个点", map_->size());
}

// 读取地图路径、初始化位姿和 NDT 质量门限。
void NdtLocalizer::LoadParameters() {
  map_file_ = declare_parameter<std::string>("map_file", "");
  initial_pose_ = declare_parameter<std::vector<double>>(
      "initial_pose", std::vector<double>{});
  if (map_file_.empty() || initial_pose_.size() != 6 ||
      !std::all_of(initial_pose_.begin(), initial_pose_.end(),
                   [](double value) { return std::isfinite(value); })) {
    throw std::invalid_argument("map_file 和六元素 initial_pose 必须有效");
  }
  fitness_limit_ = declare_parameter<double>("fitness_limit", 0.3);
  inlier_limit_ = declare_parameter<double>("inlier_limit", 0.75);
  translation_limit_ = declare_parameter<double>("translation_limit_m", 2.0);
  for (int axis = 0; axis < 3; ++axis) {
    const std::string name(1, "xyz"[axis]);
    const double tracking = declare_parameter<double>(
        "translation_limit_" + name + "_m", translation_limit_);
    const double initial = declare_parameter<double>(
        "initial_translation_limit_" + name + "_m", axis == 2 ? 8.0 : tracking);
    if (!std::isfinite(tracking) || tracking <= 0.0 ||
        !std::isfinite(initial) || initial <= 0.0) {
      throw std::invalid_argument("XYZ 平移修正门限必须为有限正数");
    }
    translation_limits_[axis] = static_cast<float>(tracking);
    initial_translation_limits_[axis] = static_cast<float>(initial);
  }
  rotation_limit_ = declare_parameter<double>("rotation_limit_rad", 0.2);
  map_leaf_size_ = declare_parameter<double>("map_leaf_size_m", 0.4);
  scan_leaf_size_ = declare_parameter<double>("scan_leaf_size_m", 0.65);
  local_map_radius_m_ = declare_parameter<double>("local_map_radius_m", 90.0);
  max_iterations_ = declare_parameter<int>("max_iterations", 50);
  initial_search_enabled_ = declare_parameter<bool>("initial_search_enabled", true);
  require_current_prior_ = declare_parameter<bool>("initial_search_require_current_prior", false);
  initial_prior_time_tolerance_s_ = declare_parameter<double>("initial_prior_time_tolerance_s", 1.0);
  if (!std::isfinite(initial_prior_time_tolerance_s_) || initial_prior_time_tolerance_s_ <= 0.0)
    throw std::invalid_argument("GNSS 初值时间匹配窗口必须为有限正数");
  initial_confirmation_scans_ = declare_parameter<int>("initial_confirmation_scans", 3);
  localization_timeout_s_ = declare_parameter<double>("localization_timeout_s", 2.0);
  confirmation_timeout_s_ = declare_parameter<double>("initial_confirmation_timeout_s", 5.0);
  if (!std::isfinite(confirmation_timeout_s_) || confirmation_timeout_s_<=0)
    throw std::invalid_argument("候选确认时限必须为有限正数");
  relaxed_fitness_limit_ = declare_parameter<double>("tracking_relaxed_fitness_limit_m2", 0.6);
  relaxed_inlier_limit_ = declare_parameter<double>("tracking_relaxed_inlier_limit", 0.5);
  relaxed_max_duration_s_ = declare_parameter<double>("tracking_relaxed_max_duration_s", 3.0);
  if (!std::isfinite(relaxed_fitness_limit_) || relaxed_fitness_limit_ < fitness_limit_ ||
      !std::isfinite(relaxed_inlier_limit_) || relaxed_inlier_limit_ <= 0 || relaxed_inlier_limit_ > inlier_limit_ ||
      !std::isfinite(relaxed_max_duration_s_) || relaxed_max_duration_s_ <= 0) {
    throw std::invalid_argument("降级配准门限无效");
  }
  if (initial_confirmation_scans_ < 2 || initial_confirmation_scans_ > 100 ||
      !std::isfinite(localization_timeout_s_) || localization_timeout_s_ <= 0.0) {
    throw std::invalid_argument("初始确认至少两帧；定位失效时限必须为有限正数");
  }
  initial_search_yaw_step_deg_ =
      declare_parameter<double>("initial_search_yaw_step_deg", 10.0);
  initial_search_position_radius_m_ =
      declare_parameter<double>("initial_search_position_radius_m", 2.0);
  initial_search_position_step_m_ =
      declare_parameter<double>("initial_search_position_step_m", 2.0);
  initial_search_max_candidates_ =
      declare_parameter<int>("initial_search_max_candidates", 24);
  if (!std::isfinite(initial_search_yaw_step_deg_) ||
      initial_search_yaw_step_deg_ < 1.0 || initial_search_yaw_step_deg_ > 180.0) {
    throw std::invalid_argument("initial_search_yaw_step_deg 必须在 1 到 180 度之间");
  }
  if (!std::isfinite(initial_search_position_radius_m_) ||
      initial_search_position_radius_m_ < 0.0 || initial_search_position_radius_m_ > 50.0 ||
      !std::isfinite(initial_search_position_step_m_) || initial_search_position_step_m_ < 0.5 ||
      initial_search_max_candidates_ < 1 || initial_search_max_candidates_ > 100) {
    throw std::invalid_argument("搜索半径须为 0 到 50 米，步长至少 0.5 米，NDT 候选数为 1 到 100");
  }
  const double width = 2 * std::ceil(initial_search_position_radius_m_ /
                                    initial_search_position_step_m_) + 1;
  if (width * width * std::ceil(360.0 / initial_search_yaw_step_deg_) > 50000) {
    throw std::invalid_argument("搜索候选超过 50000，请增大角度或位置步长");
  }
}

// 设置 NDT 分布网格、优化步长和收敛条件。
void NdtLocalizer::ConfigureRegistration() {
  ndt_.setResolution(declare_parameter<double>("resolution", 1.0));
  ndt_.setStepSize(0.3);
  ndt_.setTransformationEpsilon(0.0001);
  ndt_.setTransformationRotationEpsilon(std::cos(0.001));
  ndt_.setMaximumIterations(max_iterations_);
}

// 读取完整建图点云并生成 NDT 使用的体素地图。
void NdtLocalizer::LoadMap() {
  Cloud::Ptr raw(new Cloud);
  if (pcl::io::loadPCDFile(map_file_, *raw) < 0 || raw->empty()) {
    throw std::runtime_error("无法读取定位地图：" + map_file_);
  }
  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(raw);
  voxel.setLeafSize(map_leaf_size_, map_leaf_size_, map_leaf_size_);
  voxel.filter(*map_);
  if (map_->empty()) throw std::runtime_error("降采样后的地图为空");
}

// 建立 NDT 地图及配准结果的 ROS 发布器。
void NdtLocalizer::CreatePublishers() {
  const auto map_qos = rclcpp::QoS(1).reliable().transient_local();
  map_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/localization/map", map_qos);
  scan_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/localization/registered_scan", 10);
  candidate_scan_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/localization/candidate_scan", rclcpp::SensorDataQoS());
  pose_publisher_ =
      create_publisher<nav_msgs::msg::Odometry>("/localization/ndt", 10);
  status_publisher_ =
      create_publisher<std_msgs::msg::String>("/localization/ndt_status", 10);
}

// 连接 EKF 预测位姿和可配置点云输入。
void NdtLocalizer::CreateSubscriptions() {
  search_radius_subscriber_ = create_subscription<std_msgs::msg::String>(
      "/localization/search_radius", 1, [this](std_msgs::msg::String::ConstSharedPtr message) {
        double radius=0;
        std::istringstream input(message->data);
        if (input>>radius && std::isfinite(radius) && radius>=0 && radius<=50) {
          const double width=2*std::ceil(radius/initial_search_position_step_m_)+1;
          if (width*width*std::ceil(360.0/initial_search_yaw_step_deg_)<=50000)
            initial_search_position_radius_m_=radius;
        }
      });
  fusion_health_subscriber_ = create_subscription<std_msgs::msg::String>(
      "/localization/fusion_health", 1, [this](std_msgs::msg::String::ConstSharedPtr message) {
        std::istringstream input(message->data);
        int healthy = 0;
        if (input >> fusion_health_stamp_ >> healthy) {
          fusion_healthy_ = healthy == 1;
          fusion_health_history_.emplace_back(fusion_health_stamp_,fusion_healthy_);
          while (fusion_health_history_.size()>100) fusion_health_history_.pop_front();
        }
        else fusion_healthy_ = false;
      });
  prior_subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/initial_prior", rclcpp::QoS(100).best_effort(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr prior) {
        if (prior->header.frame_id != "map") return;
        initial_priors_.push_back(*prior);
        while (initial_priors_.size() > 100) initial_priors_.pop_front();
      });
  prediction_subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/ekf", 100,
      std::bind(&NdtLocalizer::OnPrediction, this, std::placeholders::_1));
  const std::string scan_topic =
      declare_parameter<std::string>("scan_topic", "/localization/input_scan");
  const int queue_depth = declare_parameter<int>("scan_queue_depth", 2);
  if (queue_depth < 1 || queue_depth > 100)
    throw std::invalid_argument("scan_queue_depth 必须在 1 到 100 之间");
  scan_subscriber_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic, rclcpp::SensorDataQoS().keep_last(queue_depth),
      std::bind(&NdtLocalizer::OnScan, this, std::placeholders::_1));
}

// 缓存 EKF 当前位姿，为下一帧 NDT 配准提供初值。
void NdtLocalizer::OnPrediction(
    nav_msgs::msg::Odometry::ConstSharedPtr message) {
  const auto& position = message->pose.pose.position;
  const auto& orientation = message->pose.pose.orientation;
  const Eigen::Quaternionf rotation(orientation.w, orientation.x, orientation.y,
                                    orientation.z);
  prediction_.setIdentity();
  prediction_.block<3, 3>(0, 0) = rotation.normalized().toRotationMatrix();
  prediction_(0, 3) = static_cast<float>(position.x);
  prediction_(1, 3) = static_cast<float>(position.y);
  prediction_(2, 3) = static_cast<float>(position.z);
  prediction_time_ = rclcpp::Time(message->header.stamp);
}

bool NdtLocalizer::GnssPrior(double stamp, Eigen::Vector3f* position) const {
  for (auto it = initial_priors_.rbegin(); it != initial_priors_.rend(); ++it) {
    const double prior_stamp = rclcpp::Time(it->header.stamp).seconds();
    if (std::abs(prior_stamp - stamp) > initial_prior_time_tolerance_s_) continue;
    const auto& p = it->pose.pose.position;
    *position = Eigen::Vector3f(p.x, p.y, p.z);
    return position->allFinite();
  }
  return false;
}

void NdtLocalizer::ResetLocalization() {
  initialized_ = false;
  confirmation_count_ = 0;
  have_velocity_ = false;
  have_last_gnss_ = false;
  // 不再回到任务起点。自动先验模式必须等待与当前扫描匹配的 GNSS。
}

// 使用有独立位置约束的增量预测，避免配准和融合互相放大漂移。
Eigen::Matrix4f NdtLocalizer::GuessPose(double stamp) {
  if (!seeded_) {
    last_pose_ = InitialPoseMatrix(initial_pose_);
    seeded_ = true;
  }
  if (!initialized_ && confirmation_count_ == 0) {
    Eigen::Matrix4f guess = last_pose_;
    Eigen::Vector3f position;
    if (GnssPrior(stamp,&position)) guess.block<3,1>(0,3)=position;
    return guess;
  }
  const double prediction_stamp = prediction_time_.seconds();
  Eigen::Matrix4f guess = last_pose_;
  if (have_velocity_ && stamp > last_stamp_ && stamp - last_stamp_ < 1.5) {
    guess.block<3, 1>(0, 3) +=
        velocity_ * static_cast<float>(stamp - last_stamp_);
  }
  Eigen::Vector3f gnss;
  if (have_last_gnss_ && GnssPrior(stamp, &gnss)) {
    guess.block<2, 1>(0, 3) = last_pose_.block<2, 1>(0, 3) +
        (gnss - last_gnss_position_).head<2>();
  }
  // 平移只从已接受的 NDT 估计，防止 EKF 无约束外推反馈到配准初值。
  // EKF 姿态也必须与上一帧 NDT 一致，且不能使用未来的预测。
  if (initialized_ && prediction_stamp > 0.0 && prediction_stamp <= stamp + 0.05 &&
      std::abs(stamp - prediction_stamp) < 0.5 && prediction_.allFinite() &&
      RotationDifference(last_pose_, prediction_) < rotation_limit_) {
    guess.block<3, 3>(0, 0) = prediction_.block<3, 3>(0, 0);
  }
  return guess;
}

// 依照当前位姿从完整地图截取局部 NDT 目标点云。
void NdtLocalizer::UpdateTarget(const Eigen::Vector3f& center) {
  if ((center - target_center_).norm() <= 10.0F) return;
  target_->clear();
  target_center_ = center;
  const float radius_squared =
      static_cast<float>(local_map_radius_m_ * local_map_radius_m_);
  for (const auto& point : *map_) {
    if ((point.getVector3fMap() - center).squaredNorm() < radius_squared) {
      target_->push_back(point);
    }
  }
  ndt_.setInputTarget(target_);
  target_tree_.setInputCloud(target_);
}

// 解析并体素降采样一帧前端融合点云。
NdtLocalizer::Cloud::Ptr NdtLocalizer::FilterScan(
    const sensor_msgs::msg::PointCloud2& message) const {
  Cloud::Ptr raw(new Cloud);
  Cloud::Ptr filtered(new Cloud);
  pcl::fromROSMsg(message, *raw);
  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(raw);
  voxel.setLeafSize(scan_leaf_size_, scan_leaf_size_, scan_leaf_size_);
  voxel.filter(*filtered);
  return filtered;
}

// 运行一次 NDT 优化并收集位置、角度和拟合质量。
NdtLocalizer::Registration NdtLocalizer::RegisterScan(
    const Cloud::ConstPtr& source, const Eigen::Matrix4f& guess) {
  const auto start = std::chrono::steady_clock::now();
  Registration result;
  result.pose = guess;
  ndt_.setInputSource(source);
  ndt_.align(*result.aligned, guess);
  result.pose = ndt_.getFinalTransformation();
  result.converged = ndt_.hasConverged();
  result.iterations = ndt_.getFinalNumIteration();
  result.fitness = ndt_.getFitnessScore(2.0);
  result.correction_xyz = result.pose.block<3, 1>(0, 3) - guess.block<3, 1>(0, 3);
  result.correction_m = result.correction_xyz.norm();
  result.correction_rad = RotationDifference(guess, result.pose);
  result.inlier_fraction = CalculateInlierFraction(*result.aligned);
  result.compute_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
          .count();
  return result;
}

// 抽样统计配准点云落在地图近邻范围内的比例。
double NdtLocalizer::CalculateInlierFraction(const Cloud& aligned) const {
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  size_t hits = 0;
  size_t samples = 0;
  for (size_t index = 0; index < aligned.size(); index += 3) {
    ++samples;
    if (target_tree_.nearestKSearch(aligned[index], 1, indices, distances) >
            0 &&
        distances[0] < 0.64F) {
      ++hits;
    }
  }
  return samples == 0 ? 0.0 : static_cast<double>(hits) / samples;
}

// 按收敛状态和地图匹配质量过滤异常位姿。
bool NdtLocalizer::IsAccepted(const Registration& result,
                              double rotation_limit) const {
  return result.converged && result.iterations < max_iterations_ &&
         result.pose.allFinite() && std::isfinite(result.fitness) &&
         result.fitness < (result.relaxed ? relaxed_fitness_limit_ : fitness_limit_) &&
         result.inlier_fraction > (result.relaxed ? relaxed_inlier_limit_ : inlier_limit_) &&
         (result.correction_xyz.cwiseAbs().array() <
          (result.search_candidates > 0 ? initial_translation_limits_ : translation_limits_).array()).all() &&
         result.correction_rad < rotation_limit;
}

// 登记有效 NDT 结果并更新下一帧使用的速度预测。
void NdtLocalizer::UpdateMotion(const Registration& result, double stamp) {
  const double interval = stamp - last_stamp_;
  if (initialized_ && interval > 0.0 && interval < 1.5) {
    velocity_ = (result.pose.block<3, 1>(0, 3) - last_pose_.block<3, 1>(0, 3)) /
                static_cast<float>(interval);
    have_velocity_ = velocity_.allFinite() && velocity_.norm() < 25.0F;
  } else {
    have_velocity_ = false;
  }
  last_pose_ = result.pose;
  have_last_gnss_ = GnssPrior(stamp, &last_gnss_position_);
  last_stamp_ = stamp;
  initialized_ = confirmation_count_ >= initial_confirmation_scans_;
}

// 把已接受的地图位姿和质量相关协方差写入里程计消息。
nav_msgs::msg::Odometry NdtLocalizer::MakeOdometry(
    const Registration& result,
    const sensor_msgs::msg::PointCloud2& source) const {
  nav_msgs::msg::Odometry message;
  message.header = source.header;
  message.header.frame_id = "map";
  message.child_frame_id = "localization_base";
  const auto& position = result.pose.block<3, 1>(0, 3);
  const Eigen::Quaternionf rotation(result.pose.block<3, 3>(0, 0));
  message.pose.pose.position.x = position.x();
  message.pose.pose.position.y = position.y();
  message.pose.pose.position.z = position.z();
  message.pose.pose.orientation.x = rotation.x();
  message.pose.pose.orientation.y = rotation.y();
  message.pose.pose.orientation.z = rotation.z();
  message.pose.pose.orientation.w = rotation.w();
  const double variance = std::clamp(result.fitness * (result.relaxed ? 1.0 : 0.2), 0.01, 0.6);
  for (int index = 0; index < 3; ++index) {
    message.pose.covariance[index * 7] = variance;
    message.pose.covariance[(index + 3) * 7] = 0.0012;
  }
  return message;
}

// 发布 NDT 位姿测量和配准后扫描供 EKF 与 RViz 使用。
void NdtLocalizer::PublishRegistration(
    const Registration& result, const sensor_msgs::msg::PointCloud2& source) {
  pose_publisher_->publish(MakeOdometry(result, source));
  sensor_msgs::msg::PointCloud2 registered;
  pcl::toROSMsg(*result.aligned, registered);
  registered.header = source.header;
  registered.header.frame_id = "map";
  scan_publisher_->publish(registered);
}

// 生成供日志和回放审核使用的单行质量记录。
std::string NdtLocalizer::RejectionReasons(const Registration& result) const {
  std::vector<std::string> reasons;
  if (result.waiting_prior) return "[\"waiting_current_prior\"]";
  if (result.confirming) reasons.push_back("awaiting_confirmation");
  const double rotation_limit = rotation_limit_ + (result.search_candidates > 0
      ? initial_search_yaw_step_deg_ * 3.14159265358979323846 / 360.0 : 0.0);
  if (result.source_points <= 100) reasons.push_back("insufficient_scan_points");
  if (result.target_points <= 1000) reasons.push_back("insufficient_map_points");
  if (!result.converged) reasons.push_back("not_converged");
  if (result.iterations >= max_iterations_) reasons.push_back("iteration_limit");
  if (!result.pose.allFinite() || !std::isfinite(result.fitness)) reasons.push_back("invalid_result");
  if (result.fitness >= (result.relaxed ? relaxed_fitness_limit_ : fitness_limit_)) reasons.push_back("fitness_limit");
  if (result.inlier_fraction <= (result.relaxed ? relaxed_inlier_limit_ : inlier_limit_)) reasons.push_back("low_inlier_fraction");
  const auto& limits = result.search_candidates > 0 ? initial_translation_limits_ : translation_limits_;
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(result.correction_xyz[axis]) >= limits[axis])
      reasons.push_back(std::string("translation_") + "xyz"[axis] + "_limit");
  }
  if (result.correction_rad >= rotation_limit) reasons.push_back("rotation_limit");
  std::ostringstream output;
  output << '[';
  for (size_t i = 0; i < reasons.size(); ++i) {
    if (i) output << ',';
    output << '"' << reasons[i] << '"';
  }
  output << ']';
  return output.str();
}

// 将实际门限、搜索过程和配准结果写入同一条质量记录。
std::string NdtLocalizer::FormatStatus(const Registration& result,
                                       double stamp) const {
  const Eigen::Quaternionf rotation(result.pose.block<3, 3>(0, 0));
  std::ostringstream output;
  output.precision(17);
  output << "{\"stamp_s\":" << stamp
         << ",\"accepted\":" << (result.accepted ? "true" : "false")
         << ",\"converged\":" << (result.converged ? "true" : "false")
         << ",\"initialized\":" << (initialized_ ? "true" : "false")
         << ",\"confirmation_count\":" << confirmation_count_
         << ",\"confirmation_required\":" << initial_confirmation_scans_
         << ",\"search_position_radius_m\":" << initial_search_position_radius_m_
         << ",\"rejection_reasons\":" << RejectionReasons(result)
         << ",\"relaxed\":" << (result.relaxed ? "true" : "false")
         << ",\"fitness_limit_m2\":" << (result.relaxed ? relaxed_fitness_limit_ : fitness_limit_)
         << ",\"inlier_limit\":" << (result.relaxed ? relaxed_inlier_limit_ : inlier_limit_)
         << ",\"source_points\":" << result.source_points
         << ",\"target_points\":" << result.target_points
         << ",\"iterations\":" << result.iterations << ",\"pose\":["
         << result.pose(0, 3) << ',' << result.pose(1, 3) << ','
         << result.pose(2, 3) << ',' << rotation.x() << ',' << rotation.y()
         << ',' << rotation.z() << ',' << rotation.w() << ']'
         << ",\"fitness_m2\":" << result.fitness
         << ",\"inlier_fraction\":" << result.inlier_fraction
         << ",\"correction_m\":" << result.correction_m
         << ",\"correction_xyz_m\":[" << result.correction_xyz.x() << ','
         << result.correction_xyz.y() << ',' << result.correction_xyz.z() << ']'
         << ",\"translation_limits_xyz_m\":["
         << (result.search_candidates > 0 ? initial_translation_limits_ : translation_limits_).x() << ','
         << (result.search_candidates > 0 ? initial_translation_limits_ : translation_limits_).y() << ','
         << (result.search_candidates > 0 ? initial_translation_limits_ : translation_limits_).z() << ']'
         << ",\"correction_rad\":" << result.correction_rad
         << ",\"search_candidates\":" << result.search_candidates
         << ",\"search_seeds\":" << result.search_seeds
         << ",\"search_yaw_offset_deg\":" << result.search_yaw_offset_deg
         << ",\"search_offset_x_m\":" << result.search_offset_x_m
         << ",\"search_offset_y_m\":" << result.search_offset_y_m
         << ",\"compute_s\":" << result.compute_s << '}';
  return output.str();
}

// 发布配准质量状态并同步写入 ROS 日志。
void NdtLocalizer::PublishStatus(const Registration& result, double stamp) {
  std_msgs::msg::String message;
  message.data = FormatStatus(result, stamp);
  status_publisher_->publish(message);
  RCLCPP_INFO(get_logger(), "%s", message.data.c_str());
}

// 周期性发布完整固定地图，方便 RViz 接入后立即显示。
void NdtLocalizer::PublishMap() {
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(*map_, message);
  message.header.frame_id = "map";
  message.header.stamp = now();
  map_publisher_->publish(message);
}

// 处理点云并在质量通过时更新 NDT 与 EKF 定位结果。
void NdtLocalizer::OnScan(
    sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
  const double stamp = rclcpp::Time(message->header.stamp).seconds();
  bool fusion_ok = false;
  for (auto it=fusion_health_history_.rbegin();it!=fusion_health_history_.rend();++it) {
    if (stamp-it->first < -0.05 || stamp-it->first > 0.5) continue;
    fusion_ok=it->second;break;
  }
  if ((initialized_ || confirmation_count_ > 0) && stamp-last_stamp_ >
      (initialized_ ? localization_timeout_s_ : confirmation_timeout_s_))
    ResetLocalization();
  Eigen::Vector3f current_prior;
  if (!initialized_ && require_current_prior_ && !GnssPrior(stamp,&current_prior)) {
    Registration waiting;
    waiting.pose=last_pose_;
    waiting.waiting_prior=true;
    PublishStatus(waiting,stamp);
    return;
  }
  const Eigen::Matrix4f guess = GuessPose(stamp);
  UpdateTarget(guess.block<3, 1>(0, 3));
  const Cloud::Ptr source = FilterScan(*message);
  Registration result;
  result.pose = guess;
  if (source->size() > 100 && target_->size() > 1000) {
    if (!initialized_ && confirmation_count_ == 0 && initial_search_enabled_) {
      result = SearchInitialPose(source, guess);
    } else {
      result = RegisterScan(source, guess);
      result.accepted = IsAccepted(result, rotation_limit_);
      if (result.accepted) last_strict_stamp_ = stamp;
      else if (initialized_ && fusion_ok && stamp-last_strict_stamp_ <= relaxed_max_duration_s_) {
        result.relaxed = true;
        result.accepted = IsAccepted(result, rotation_limit_);
      }
    }
  }
  if (result.accepted) {
    if (!initialized_) ++confirmation_count_;
    UpdateMotion(result, stamp);
    if (initialized_) {
      PublishRegistration(result, *message);
    } else {
      result.accepted = false;
      result.confirming = true;
    }
  } else {
    ResetLocalization();
  }
  result.source_points = source->size();
  result.target_points = target_->size();
  PublishStatus(result, stamp);
  if (!result.aligned->empty()) {
    sensor_msgs::msg::PointCloud2 candidate;
    pcl::toROSMsg(*result.aligned, candidate);
    candidate.header = message->header;
    candidate.header.frame_id = "map";
    candidate_scan_publisher_->publish(candidate);
  }
}

}  // namespace ndt_localization

// 启动 NDT 定位节点并将初始化异常报告给 ROS 日志。
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ndt_localization::NdtLocalizer>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("ndt_map_localizer"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
