# HASCO 离线融合定位（ROS 2 Humble）

本目录独立构建。在 Ubuntu 22.04 Docker 中运行 C++17 程序，回放由 Bash 和 ROS 2 CLI 调度。旧版工具没有接入此流程。仅用于离线验证，未经实车安全认证。

## 坐标系与数据流

```mermaid
flowchart TD
    B[rosbag2 与静态外参] --> P[prepare 校验、初值、参数快照]
    B --> A[adapter 逐点时间和外参转换]
    A -->|lio_points| L[FAST-LIO2 迭代误差状态滤波器]
    I[IMU] --> L
    W[可选后轴轮速] --> A
    A -->|wheel_speed| L
    L -->|lio| A
    A -->|local_odom| H[历史位姿与局部子地图]
    B --> F[点云前端]
    F -->|input_scan| H
    H -->|submap_scan| N[NDT]
    D[固定地图 SurfMap.pcd] --> N
    G[GNSS] --> S[杆臂补偿、固定解确认与创新检查]
    S -->|自动搜索先验| N
    N -->|ndt + ndt_status| Q[时间配对和恢复检查]
    Q -->|ndt_fusion| E[全局 EKF]
    S -->|gnss| E
    L -->|local_twist| E
    E -->|ekf| M[全局定位管理器]
    H --> M
    Q --> M
    S --> M
    M --> O[分级输出与 TF]
```

全局 EKF 不重复订阅 IMU、轮速或差分速度。轮速只在局部滤波器内参与更新，超时、异常或缺失时跳过。四路 HASCO 点云按帧首时间拼接，也支持指定安装参数的单路合并点云。适配器要求小端单行点云，点长 20 字节，XYZ 为偏移 0/4/8 的 float32，timestamp 为偏移 16 的 uint32 微秒。

ROS 位姿表示车体 `localization_base` 在配准地图 `map` 中的位置和方向。TF 链为 `map → localization_odom → localization_base`。局部原点由 FAST-LIO2 决定，断流时不重设。导出轨迹用 `gnss_alignment.json` 逆变换到 ENU，Z 加上参考高程，不可直接与原始 PCD 坐标相减。

## 全局 EKF 的延迟观测处理

NDT 消息使用扫描时间戳。点云同步、配准和排队期间，局部速度可能已将全局 EKF 推进到更晚的时刻。若直接用旧位姿修正当前状态，转弯时容易出现航向回跳。

[全局配置](config/localization_global.yaml) 中的 `ekf.smooth_lagged_data` 默认开启。robot_localization 收到迟到的观测时，先恢复到该观测之前的历史状态，插入观测，再按时间顺序重放后续测量。`ekf.history_length` 默认为 1.0 秒，表示保留的历史长度，不要求等满 1 秒才能输出。该设置适用于全局 EKF 的输入，保留原有观测时间戳、输出频率和失效门限。它不负责补齐中断的观测。

历史窗口应覆盖测量时间到滤波处理时间的差值，不能只看 NDT 的计算耗时。历史不足时无法保证回溯成功。可在回放容器内使用与节点相同的 ROS 环境检查这两个参数，并查看任务目录中的 `global.yaml`、`ekf.log` 和 `pose_history.csv`。修改配置需新建回放任务。

## 输出判定

```mermaid
flowchart TD
    Start[首次启动或 LOST] --> Confirm{NDT 确认成功}
    Confirm -->|否| Wait[等待并停发]
    Confirm -->|是| Reset[启动或重置 EKF]
    Reset --> Check{滤波输出有效且及时}
    Check -->|否| Lost[LOST 暂停滤波与正式输出]
    Check -->|是| N{NDT 可信}
    N -->|是| Normal[pose]
    N -->|否| G{GNSS 与局部运动可信}
    G -->|是| Sat[gnss_fallback]
    G -->|否| Budget{局部连续且误差、时间、距离均合格}
    Budget -->|是| DR[laser_fallback]
    Budget -->|否| Lost
    Lost --> Start
```

- 默认 ARM 档目标 10 Hz。局部和全局调参分别见 [localization_local.yaml](config/localization_local.yaml)、[localization_global.yaml](config/localization_global.yaml)。[fusion_ekf.yaml](config/fusion_ekf.yaml) 定义滤波输入和坐标系。修改配置后启动新任务。
- 固定解连续两帧确认，方差下限用 3 秒恢复。GNSS 接管还需通过时差、创新、精度和运动检查。NDT 恢复需连续两帧通过并逐步恢复权重。
- 同时失去绝对观测时，用最后的地图与局部坐标变换乘以当前局部位姿。严格匹配历史足够且一致时，拟合方向并保留位置。普通推算限制 30 秒、50 米、水平主轴标准差 0.5 米。拟合成功后才有机会延长至 70 秒、80 米、1.5 米。任一条件超限就停发，无法保证所有场景都维持一分钟。恢复时检查差异并在 2 秒内过渡。使用历史拟合推算时，过渡结束前保留原来的推算起点、累计里程和误差预算。期间如果绝对观测再次超时，先按原预算检查，合格才从最近输出的变换继续推算。过渡完成后再用新的可信观测更新预算。

## 构建和回放

在 WSL Ubuntu-22.04 内进入本仓库，使用本地镜像 `adtoolbox/autoware-humble:local`。若改用其他 Ubuntu 22.04 镜像，设置 `FUSION_IMAGE`，需包含 Humble、colcon、patch、rosbag2_cpp、对应 Bag 存储插件、robot_localization、PCL、Eigen、yaml-cpp、nlohmann-json 和 GeographicLib 开发库。

```bash
bash scripts/build_fusion.sh
```

构建脚本固定 FAST-LIO2 和 ikd-Tree 提交，在 Docker 卷 `localization-cpp-humble` 内应用补丁、编译并运行 CTest。可设置 `FASTLIO_SOURCE` 指向已检出指定提交和子模块的干净仓库。补丁仅作用于构建副本。

回放时准备新输出目录和 `request.json`。以下示例采用包含静态 TF 的四雷达 Bag，所有路径均为 WSL 绝对路径。地图目录需含 `map/SurfMap.pcd` 和 `gnss_alignment.json`。若使用另行校正的对齐文件，把它放在输出目录，令 `map_run` 指向输出目录。无静态 TF 的直连车辆还需在请求中提供匹配安装的 `direct_vehicle`。

```bash
out=/mnt/d/experiments/fusion-001
bag=/mnt/d/recordings/bag
run=/mnt/d/maps/run
mkdir -p "$out"
cat > "$out/request.json" <<EOF
{"lidars":["/point_cloud_hasco1","/point_cloud_hasco2","/point_cloud_hasco3","/point_cloud_hasco4"],
 "imu":"/imu/data","topic":"/gnss/fix_fixed","map_run":"$run","start":0,
 "wheel_source":"auto","initial_yaw_deg":0,"initial_position":null}
EOF
bash scripts/run_fusion.sh "$out" "$bag" "$run" 0 30 \
  /point_cloud_hasco{1,2,3,4} /imu/data /gnss/fix_fixed
```

两个数字依次是起始秒和持续秒，起始秒需与请求一致。把持续秒换成 `interactive` 时，通过输出目录的 `play`、`pause`、`stop` 文件控制。默认 0.5 倍速，环境变量 `PLAY_RATE` 调整回放速率。轮速来源可选 auto、off、/odom 或 /inspection/chassis/velocity_only。

## 验证与诊断

仅在测试时给回放命令加环境变量 `TEST_OUTAGE="378 63"`，即按 Bag 时间从第 378 秒开始，在管理器输入端屏蔽 GNSS 与 NDT 结果 63 秒。底层 NDT 仍在运行，这不能模拟实际隧道内的点云退化。此时独立进程订阅实际输出并写入 `received.csv`。检查最大间隔、话题切换和恢复，不能只看后台 EKF。

| 输出 | 用途 |
| --- | --- |
| /localization/pose | NDT 可信时的地图位姿 |
| /localization/gnss_fallback | GNSS 辅助降级位姿 |
| /localization/laser_fallback | 局部推算降级位姿 |
| /localization/global_status | 状态、原因、观测年龄和累计距离 |
| trajectory.csv / ekf_raw.csv | 通过保护的轨迹与未筛选滤波结果 |
| pose_links.csv / pose_history.csv | 三段坐标变换、方向拟合结果及残差 |
| global_states.jsonl / fusion_modes.csv | 状态时间线及输出模式 |
| quality.jsonl / submap.csv | NDT 指标和历史补点数量 |
| wheel_updates.csv / local_odometry.csv | 轮速创新与局部扫描位姿 |
| pose_covariance.json / scan.json | ENU 协方差与配准预览 |

应用端应同时检查状态和时间戳。LOST 后磁盘仍保留上一次有效位置，不能将其当成当前位置。

## 启用回溯后的离线回归记录

11 月 24 日四雷达和 /odom 数据，368 秒起播，Humble x86-64 Docker，ARM 参数档。独立进程订阅三类位姿。两组均在管理器入口屏蔽 GNSS 与 NDT 63 秒，原有 3° 历史拟合门限及推算限制保持不变。

| 屏蔽区间（Bag 秒） | 倍速 | 姿态修正 | 区间内收帧 | 首次恢复 pose | LOST |
| --- | --- | --- | --- | --- | --- |
| 378–441 | 0.65 | 0.72° | 630 | 441.683 秒 | 0 |
| 382–445 | 0.60 | 0.72° | 629 | 445.706 秒 | 0 |

两次从断流到回放结束，最大相邻间隔均约 137 毫秒。急转弯组中，原来第 382.198 秒出现的航向回跳消失，恢复过程结束时回到 EKF。与启用回溯且不屏蔽观测的同一 Bag 对照，筛选来源为 ekf、插值间隔不超过 0.5 秒的参考位姿，急转弯组 191 个可比时刻的水平差均值为 0.268 米，最大为 0.395 米。对照轨迹不代表独立真值。

## 启用回溯前的离线回归记录

Ubuntu 22.04.5、Humble、x86-64 Docker，ARM 参数档。独立订阅进程统计三类位姿，时间均为 Bag 时间。

| 记录与设置 | 结果 |
| --- | --- |
| 11 月 24 日四雷达，/odom，368 秒起播，0.65 倍速，378–441 秒屏蔽两路绝对观测 | 63 秒内收到 630 帧，含 619 帧局部推算，最大相邻间隔 0.1372 秒。441.71 秒再次收到 pose |
| 同一记录，0.6 倍速，382–393 秒屏蔽 | 姿态修正约 5.85° 超过 3°，拒绝历史拟合。389.49 秒因不确定度超限停发，393.49 秒重新收到 pose |
| 12 月 25 日合并点云，关闭轮速，0.75 倍速 | 回放前 17 秒，结束时为 NORMAL |

第一组与同一记录既有未注入故障的滤波结果对照。仅比较参考轨迹中来源为 ekf、相邻间隔不超过 0.5 秒且可插值的 284 个时刻，地图系水平差均值 0.237 米，最大 0.416 米。该参考与测试共享传感器，无法据此确定绝对精度。未验证 ARM 实时性能和真实隧道表现。
