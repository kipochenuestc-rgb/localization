# 固定地图定位

**[Ubuntu 22.04 / Humble 离线融合定位（C++17）](LOCALIZATION.md)** 使用 FAST-LIO2、可选轮速、NDT、GNSS 和全局 EKF，包含保护与回放验证说明。

[GNSS 和 NDT 同时断流 60 秒的实现记录](docs/outage_design_notes.md) · [回放验收与 ARM 资源对照](docs/outage_evaluation.md)

## 原有定位流程

定位前端和 NDT 节点使用 C++17。前端同步四路雷达，使用去偏后的 IMU 角速度补偿扫描内旋转。NDT 载入完整的 `SurfMap.pcd`，按当前位置从地图裁取半径 90 m 的局部点云进行配准。C++ `robot_localization` EKF 融合通过质量检查的 NDT 六自由度位姿、IMU 三轴角速度和杆臂补偿后的 GNSS 水平位置。

`localization_frontend` 的 `lidar_topics` 参数也支持一路已合并点云。单路输入直接排队等待 IMU 覆盖扫描时间，使用第一个雷达外参完成一次坐标变换和逐点去畸变。四路输入继续使用近似时间同步。合并输入必须包含 `x/y/z` 浮点字段和 uint32 微秒 `timestamp` 字段，外参必须对应合并点云的输出坐标系。ADToolBox 在构建时通过适配补丁从 bag 的静态 TF 加载该外参。

## 运行回放

在 Ubuntu 24.04 和 ROS 2 Jazzy 中执行以下命令，从原始 bag 第 280 秒开始播放 30 秒。最后两个参数分别为起点和时长，单位为秒。默认启用 RViz，显示全图、配准点云、融合轨迹和 GNSS 轨迹。

```bash
cd /mnt/d/slam/localization
bash scripts/build_ndt.sh
session=/mnt/d/slam/session_20261124_100923_5cbed2
map_run=/mnt/d/slam/slam_lig/runs/new_data_20261124_gnss_buffered
# 用定位数据的 GNSS 或外部先验换算地图本地坐标，以下数值须替换为实际初值。
export SLAM_INITIAL_POSE='[10.0, 20.0, 0.5, 0.0, 0.0, 1.57]'
bash scripts/run_localization_cpp.sh "$session/bag" "$map_run" "$session/calibration" 280 30
```

定位数据可来自另一时间、另一录制包。初始化统一使用定位数据 GNSS 或外部显式位置先验，再执行位置和航向搜索。NDT 节点不读取建图位姿或轨迹，不比较两份 bag 的时间戳。独立启动脚本通过 `SLAM_INITIAL_POSE` 传入地图本地坐标和弧度欧拉角，离线准备与回放工具通过必填 `--initial-pose X Y Z ROLL PITCH YAW` 传入先验。省略先验会报告输入缺失。ADToolBox Web 入口可自动读取定位 bag 的 GNSS 生成先验。相同录制数据上的回放可评估一致性，绝对精度需要独立参考。

设置 `SLAM_NO_RVIZ=1` 可在回放结束后自动退出，`SLAM_ROS_DOMAIN` 可隔离同时运行的回放。运行日志位于 `runs/cpp_*`，`ndt.log` 包含每帧的接受状态、内点比例和拟合误差。

已有准备数据的相机导出及离线审核流程见 [定位和相机工具说明](docs/ndt_localization.md)。

初始化默认启用整圈航向搜索，配置位于 `config/ndt_initial_search.yaml`。`initial_search_enabled` 控制开关，`initial_search_yaw_step_deg` 为候选航向间隔，默认 10 度，支持 1 到 180 度。间隔越小，候选越多，初始化耗时越长。搜索在初始位置附近生成平面网格，保持高程和倾角，围绕地图 Z 轴改变航向。先以稀疏点的截断近邻误差排序，再对最佳候选执行 NDT。`initial_search_position_step_m` 为网格步长，`initial_search_max_candidates` 限制精配准数量。候选须通过收敛、拟合误差、内点比例和平移修正门限，旋转修正门限在初始化时增加半个搜索间隔。有效候选中选择拟合误差最小者，单次通过只保留为候选；默认连续 3 帧确认后才向 EKF 发布测量，确认数量由 `initial_confirmation_scans` 配置。跟踪中任意一次配准失败立即退回初始化，后续扫描继续搜索。质量日志的 `search_candidates`、`search_yaw_offset_deg` 和 `compute_s` 分别记录候选数量、选中角度偏移及整轮搜索耗时。重复结构仍可能产生误匹配。

ADToolBox 使用 `initial_search_fixed_radius_m`、`initial_search_uncertain_radius_m` 和 `initial_search_manual_radius_m` 分别配置固定解、其他解和手动先验半径。固定解判定要求消息状态等于 `initial_search_fixed_status`，并且水平协方差不超过 `initial_search_fixed_max_variance_m2`。协方差未知时，仅当 `initial_search_trust_fixed_topic` 启用且话题以 `/fix_fixed` 结尾才按固定解处理。NavSatFix 标准状态 2 表示 GBAS，是否等价于 RTK 固定解须核对驱动协议。其他状态使用扩大搜索范围。

NDT 的 `/localization/ndt_status` 包含收敛状态、实际质量门限、扫描与局部地图点数及 rejection_reasons。`/localization/candidate_scan` 发布本次配准的地图坐标点云，包含被拒绝的候选，供界面诊断。`/localization/registered_scan` 继续只发布被接受的结果。
