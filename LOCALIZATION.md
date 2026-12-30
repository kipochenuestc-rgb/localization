# HASCO 离线融合定位（ROS 2 Humble）

本目录独立构建。在 Ubuntu 22.04 Docker 中运行 C++17 程序，回放由 Bash 和 ROS 2 CLI 调度。旧版工具没有接入此流程。仅用于离线验证，未经实车安全认证。

[双断流 60 秒的实现记录](docs/outage_design_notes.md)从一次直行回放说明地图平面如何校正局部推算，并给出关键代码、误差计算和恢复日志。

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
    D --> Patches[启动时提取地图平面块]
    Patches --> Aid[低频点到平面观测]
    F -->|input_scan| Aid
    Aid -->|连续确认后校正推算锚点| M
    G[GNSS] --> S[杆臂补偿、固定解确认与创新检查]
    S -->|自动搜索先验| N
    N -->|ndt + ndt_status| Q[时间配对和恢复检查]
    Q -->|ndt_fusion| E[全局 EKF]
    S -->|gnss| E
    L -->|local_twist 三轴角速度| E
    A -->|laser_twist 车体平面速度| E
    E -->|ekf| M[全局定位管理器]
    H --> M
    Q --> M
    S --> M
    M --> O[分级输出与 TF]
```

全局 EKF 从 FAST-LIO2 的高频外推取三轴角速度，从相邻车体激光位姿差分取 X、Y 线速度。两组速度掩码不重叠。全局 EKF 不直接订阅 IMU 和轮速。轮速只在局部滤波器内参与更新，超时、异常或缺失时跳过。四路 HASCO 点云按帧首时间拼接，也支持指定安装参数的单路合并点云。适配器要求小端单行点云，点长 20 字节，XYZ 为偏移 0/4/8 的 float32，timestamp 为偏移 16 的 uint32 微秒。

ROS 位姿表示车体 `localization_base` 在配准地图 `map` 中的位置和方向。TF 链为 `map → localization_odom → localization_base`。局部原点由 FAST-LIO2 决定，断流时不重设。导出轨迹用 `gnss_alignment.json` 逆变换到 ENU，Z 加上参考高程，不可直接与原始 PCD 坐标相减。

## 全局 EKF 的延迟观测处理

NDT 消息使用扫描时间戳。点云同步、配准和排队期间，局部速度可能已将全局 EKF 推进到更晚的时刻。若直接用旧位姿修正当前状态，转弯时容易出现航向回跳。

[全局配置](config/localization_global.yaml) 中的 `ekf.smooth_lagged_data` 默认开启。robot_localization 收到迟到的观测时，先恢复到该观测之前的历史状态，插入观测，再按时间顺序重放后续测量。`ekf.history_length` 默认为 1.0 秒，表示保留的历史长度，不要求等满 1 秒才能输出。该设置适用于全局 EKF 的输入，保留原有观测时间戳、输出频率和失效门限。它不负责补齐中断的观测。

ARM 档位的全局 EKF 运行在 10 Hz。`arm_overrides.ekf.sensor_timeout` 为 0.10 秒。没有新的测量可融合时，EKF 可用运动模型预测并传播协方差。`manager.ekf_timeout_s` 仍为 0.30 秒，用于检查滤波结果时间戳是否已过期。原来两个值均为 0.30 秒，短时缺测时管理器可能在下一次 EKF 定时回调前先判超时。提前预测不会更新 NDT、GNSS、激光或局部运动观测的时间戳。局部推算仍有独立的运动、里程、时限和不确定度保护。standard 档位的配置未改。

当绝对观测仍可信而同一时刻的局部位姿缺失时，输出采用 EKF 的位姿和协方差。此帧不能建立新的地图到局部坐标变换，也不重置推算的时间或里程预算。如果下一次需要切入推算，局部运动和扫描必须已恢复，上次成功配对距今不得超过 `local_timeout_s`（默认 0.55 秒），基于该配对的推算结果与当前 EKF 还须通过原有的恢复位置和角度门限。任何一项不合格都拒绝接续。局部坐标跳变或长时间缺帧会清理旧变换。已经在推算或恢复过渡中时，缺少局部位姿的停发规则不变。

回放恢复时分别看三个信号。`accuracy.csv` 报告官方的协方差诊断。`global_states.jsonl` 中 `pose_source=ekf` 且 `ndt_ok=true` 代表已切回 NDT 和全局 EKF。`state=NORMAL` 还要求 GNSS 和局部运动均合格等条件。低频固定解间隔超过 `gnss_takeover_age_s` 时可见 `DEGRADED`，此时仍可能正常发布经过 NDT 校正的位姿。用 `bash tests/check_geometry.sh 回放目录 geometry` 核对注入区间的观测来源、恢复时间和末帧状态。

历史窗口应覆盖测量时间到滤波处理时间的差值，不能只看 NDT 的计算耗时。历史不足时无法保证回溯成功。可在回放容器内使用与节点相同的 ROS 环境检查这两个参数，并查看任务目录中的 `global.yaml`、`ekf.log` 和 `pose_history.csv`。修改配置需新建回放任务。

四雷达前端按每帧实际有效的最大逐点时间偏移等待 IMU 覆盖，保留 0.15 秒的异常点过滤上限。无逐点时间的合并云按消息时间处理。Humble 的 ApproximateTime 使用 `localization_local.yaml` 中的 `lidar_min_interval_s` 作为每个雷达相邻两帧的最小间隔下界，帮助同步器在已知没有更近的组合时提前发出。当前 0.04 秒仅适用于本组 10 Hz 雷达。其他设备无法确认此下界时应配置为 0。组内时间偏差上限仍为 20 毫秒，NDT 有效期仍为 0.5 秒。

## 绝对观测断流时的协方差

`Tracking::scan` 接收已经过 IMU 安装变换的 FAST-LIO2 车体位姿及 6×6 协方差。位置和小角度在父坐标系中表达。全局锚点会保存同一时刻的局部位置与协方差，断流超过扫描缓存长度后仍可使用。若保存时使用了外推，第一帧覆盖该时刻的激光校正到达后，检查外推与插值差异。差异合格才更新局部起点，保留补偿项，保持全局位置和拟合方向。位姿跳变、非法或缺失的协方差会使旧锚点失效。

1. 用局部起点和当前时刻的相对运动更新全局位姿。插值时取相邻协方差的线性加权上界。每次有效激光校正到达时，回放此前各帧到本次校正的局部速度，记录三维平移及旋转预测残差。保留最近 5 秒，按外推跨度相似度加权，至少需要 12 个不同的校正终点。使用误差二阶矩，保留偏差及轴间相关，叠加速度误差下限。超过 0.25 秒的部分另计消息速度方差。样本不足或已启用的轮速超时，回退到输入速度噪声的保守上界。该统计只描述局部短时预测一致性，不能代表全局漂移。
2. 起点姿态误差通过实际位移传播到位置。全局锚点和未拟合时的局部起点采用 `J = [[I, -skew(Δp)], [0, I]]`，分别使用 map 和局部系的位移。历史方向拟合成功时，起点位置保留 EKF 位置协方差与拟合偏移项，姿态使用拟合残差和系统误差下限。拟合的 map ← odom 方向直接作用于局部两点的位置差，此时不再单独传播一次局部起始姿态。未拟合时使用原锚点完整协方差。
3. 现有里程计消息只包含单帧协方差，没有跨帧交叉协方差。对局部两端使用 `B(A,C) = (1+r)A + (1+1/r)C`，其中 `r = sqrt(trace(C)/trace(A))`。这是对任意未知相关性的一阶保守上界，零矩阵单独处理。将结果旋转到 map 后，历史方向拟合通过时将后续局部增量当作相对锚点的过程创新，按协方差相加。这一条件不相关假设并非严格上界，需用独立真值检验。拟合失败时对全局锚点和局部增量再次使用未知相关性上界。每次从同一锚点重算，避免按帧反复累加。
4. 另加模型外漂移方差 `(k_d × distance)² + k_t² × elapsed`。位置系数为 0.003 m/m 和 0.01 m/√s，角度系数为 0.01 °/m 和 0.05 °/√s，历史方向拟合下限为 0.20°。启用轮速后，速度话题中断超过 0.30 秒会标记 `wheel_stale`，该阶段的路程按双倍计入漂移项，恢复后已累计部分保留。信号新鲜不保证滤波器已接受每一帧。仅用于本车低速回放。参考 11 月 24 日两个路段的局部位移与融合轨迹一致性，约 60 秒窗口的水平差 RMS 为 0.17 米量级。窗口重叠且数据相关，这些系数是试验估计，不能当作独立真值标定。
5. 重新获得绝对观测后，若 EKF 水平不确定度仍比当前推算和初始化门限都高，先保留推算并检查保护条件。开始过渡后按位置方差限制 EKF 权重，以该权重组合推算和 EKF 协方差，并以 `f(1-f) ΔΔᵀ` 计入两者差异，其中 `f` 是恢复比例。首尾与各自的协方差连续。过渡结束才提交新的绝对观测时间，中途断流不清零推算预算。原保护门限及官方监控门限保持不变。

静止段分开累计位置的时间漂移。当轮速可用且连续 1 秒满足轮速绝对值 ≤ 0.01 m/s、局部角速度模长 ≤ 0.05 rad/s、相对于固定静止起点的激光和外推位移 ≤ 0.04 m，并且扫描在短时预测窗口内，后续已确认区间的位置时间系数取 0.003 m/√s。此值是根据低速静止对照的量级留出余量的试验值。启动、蠕动、转动或数据过期即重新确认。历史确认时长保留，不将确认期追认成静止。关闭轮速时全程使用原模型。两种时间分别累加方差，里程、角度、局部协方差、绝对观测年龄、限时和限距都照常计算。输出仍使用实测局部增量。可在 `global_states.jsonl` 检查 `stationary` 和从当前锚点累计的 `stationary_s`。

回放目录的 `dr_covariance.csv` 仅记录正式推算帧。`anchor_var_m2`、`local_var_m2` 分别是传播后的锚点和局部增量水平主轴方差；`combined_var_m2` 是合并矩阵的水平主轴方差，不能由前两列直接相加。`residual_var_m2` 是额外位置漂移，`total_var_m2` 是最终水平主轴方差，`yaw_var_rad2` 是航向方差。横向 3σ 由官方监控单独计算。

NDT 不可用时，GNSS 观测必须满足 `gnss_takeover_age_s`（默认 0.35 秒）才能接管。`gnss_timeout_s` 仍用于固定解连续性检查。本实验分支默认开启地图平面辅助。设置 `map_geometry.enabled: false` 或在单次 `request.json` 中加入 `"map_geometry": false` 可切回纯推算。早期纯推算数据的复现需要关闭此选项。

### GNSS 和 NDT 同时不可用时的地图辅助

沿用同一份 `map/SurfMap.pcd`，只支持本工程的小端 binary XYZI 布局。启动脚本用 `LIG_GEOMETRY_MAP` 传入与 NDT 一致的文件。融合管理器流式读取，按 0.8 米体素累计一阶和二阶矩，提取薄且有足够面积的平面，释放临时统计。索引加载失败时打印警告并使用局部推算。此路径在进程内运行，不增加常驻节点。

1. 在严格历史拟合成功、局部推算有效、未进入恢复过渡时，以最多 3 Hz 从 `input_scan` 均匀抽取最多 6000 个点。匹配输入来自 IMU 旋转去畸变后的前端扫描。不会读取 NDT 的候选点云、配准结果或断流期间的 GNSS。使用扫描时间戳，在局部里程计两帧间插值。传感器原始扫描内的平移畸变仍可能引入误差。
2. 每点只查其所在的地图体素。将同一体素内的点合并为一票，用点到平面的残差与小角度雅可比做一次加权六自由度解算。地面和不同方向的立面共同提供约束。残差过大、立面不足、退化、位置或角度不确定度过大时拒绝。仅有平行墙和地面时可能沿道路方向不可观，此时不能把它当成全位姿观测。
3. 连续两个合格位姿用局部运动对齐后一致才更新。FAST-LIO2 与地图匹配共用雷达，按等权协方差交集融合。令先验和观测协方差为 P、R，新协方差为 `(0.5 P⁻¹ + 0.5 R⁻¹)⁻¹`。R 包含几何矩阵、单块噪声和整图系统误差。模型参数仍需用独立真值标定。
4. 在扫描时刻校正 `map ← localization_odom`，用局部增量传播到输出时刻，并重新计入两端协方差。只从新观测起计算后续增量漂移。全程保留距最近 GNSS/NDT 的时间、总里程和丢失保护，不重置全局 EKF 或 FAST-LIO2。观测不再合格时继续从最近校正位置推算，超过保护范围即停发。

输出保持 `DEAD_RECKONING` 降级标记和 `laser_fallback` 通道。查看 `global_states.jsonl` 中的 `geometry_enabled`、`geometry_age_s`、`motion_age_s` 与 `reason`。地图观测新鲜时原因为 `map_geometry`，过期后为 `local_delta_after_geometry`。始终未获得几何校正时年龄为 null。每次尝试的平面数量、拒绝原因、点面残差、融合前的修正量、测量水平主轴标准差和匹配耗时在 `geometry.csv`。前端扫描失效或地图没有可用特征时，不能保证通过一分钟精度验收。详见[回放对照](docs/outage_evaluation.md)。

### 低速外推和轮速

只有静态 TF 可确定 rear_axle 杆臂、轮速已启用且新鲜、车速和横纵向残差合格时，才对短时外推施加后轴侧向速度软约束。用 `v_rear = v_base + ω × arm` 检查侧滑，按速度方差给约束分配权重。没有将轮速当成第二路全局 EKF 观测，也不修改 FAST-LIO2 内部状态。`rear_constraint` 表示最近是否用过约束。标称角速度噪声最大约 0.02 rad/s，全局 EKF 的航向过程噪声按一秒尺度试设为 0.0004 rad²/s，需结合实际车辆标定。

11 月 24 日录包每路雷达有 5158 帧，整包跨度约 801.88 秒。用 `tests/lidar_intervals.cpp` 读取原文件 bag_11.mcap，按录包时间选择 [380,410) 秒，每路有 192 帧，消息头间隔中 89 次约 100 ms、101 次约 200 ms、各 1 次约 300 和 400 ms。四路与合并云都从约 389.303 秒跳到 389.603 秒。此数据无法区别驱动、同步、传输与录包缺帧。定位输出频率与点云实际到达频率分开统计。

## 输出判定

```mermaid
flowchart TD
    Start[首次启动或 LOST] --> Confirm{NDT 确认成功}
    Confirm -->|否| Wait[等待并停发]
    Confirm -->|是| Reset[启动或重置 EKF]
    Reset --> Check{滤波输出有效且及时}
    Check -->|否| Lost[LOST 暂停滤波与正式输出]
    Check -->|是| N{NDT 可信}
    N -->|是| Ready{冷启动或重定位是否已收敛}
    Ready -->|否| W[继续滤波并报告等待原因]
    Ready -->|是或运行中| Normal[pose]
    N -->|否| G{GNSS 与局部运动可信}
    G -->|是| Sat[gnss_fallback]
    G -->|否| Budget{局部连续且误差、时间、距离均合格}
    Budget -->|是| Usable{地图几何观测通过连续确认}
    Usable -->|是| Correct[更新地图到局部坐标变换]
    Correct --> DR[laser_fallback]
    Usable -->|否| DR
    Budget -->|否| Lost
    Lost --> Start
```

- 默认 ARM 档目标 10 Hz。局部和全局调参分别见 [localization_local.yaml](config/localization_local.yaml)、[localization_global.yaml](config/localization_global.yaml)。[fusion_ekf.yaml](config/fusion_ekf.yaml) 定义滤波输入和坐标系。修改配置后启动新任务。
- 固定解连续两帧确认，方差下限用 3 秒恢复。GNSS 接管还需通过时差、创新、精度和运动检查。NDT 恢复需连续两帧通过并逐步恢复权重。
- 同时失去绝对观测时，用最后的地图与局部坐标变换乘以当前局部位姿。严格匹配历史足够且一致时，拟合方向并保留位置。普通推算限制 30 秒、50 米、水平主轴标准差 0.5 米。拟合成功后才有机会延长至 70 秒、80 米、1.5 米。任一条件超限就停发，无法保证所有场景都维持一分钟。恢复时检查差异并在 2 秒内过渡。使用历史拟合推算时，过渡结束前保留原来的推算起点、累计里程和误差预算。期间如果绝对观测再次超时，先按原预算检查，合格才从最近输出的变换继续推算。过渡完成后再用新的可信观测更新预算。

## 构建和回放

在 WSL Ubuntu-22.04 内进入本仓库，使用本地镜像 `adtoolbox/autoware-humble:local`。若改用其他 Ubuntu 22.04 镜像，设置 `FUSION_IMAGE`，需包含 Humble、colcon、patch、rosbag2_cpp、对应 Bag 存储插件、robot_localization、PCL、Eigen、yaml-cpp、nlohmann-json 、GeographicLib 和 spdlog（libspdlog-dev）开发库。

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

## 统一日志

重新运行 `bash scripts/build_fusion.sh` 后使用 `scripts/run_fusion.sh`。每次任务的主日志在 `$out/logs/localization.log`，最终有效轨迹在 `$out/trajectory.csv`。单独的 C++ 节点 timeline_node 订阅 ROS 消息和定位命名空间的 /rosout，由 spdlog 统一写入。按接收顺序记录，适合排查迟到观测。各节点的 stdout/stderr 文件、原有 CSV 和 JSON 诊断仍独立保存，便于排查启动失败、未发布到 /rosout 的原生输出和复核数值。

```bash
tail -F "$out/logs/localization.log"
grep -E '\[(NDT|EKF|MANAGER|OUTPUT)\]' "$out/logs/localization.log"
grep -E '\[(WARN|ERROR|CRITICAL)\]' "$out/logs/localization.log"
```

| 字段 | 含义 |
| --- | --- |
| system_time | 日志节点入队时的 UTC 系统时间 |
| bag_s | 接收时的 ROS 回放时钟减去 Bag 起点，单位秒 |
| sensor_time | 消息时间戳，单位秒。对滤波结果表示状态时刻 |
| latency_ms | 接收时 ROS 时钟减去消息时间戳，包含排队和传输，受 /clock 更新精度影响，可能略为负值 |
| last_ekf_minus_stamp_ms | 日志节点最近收到的 EKF 状态时刻减去转发的 NDT 测量时刻，只用于对照，不能据此确定 EKF 内部实际回溯时长 |

无采样时间的原生日志标为 NA，保留 rosout_time。按 sensor_time 可对齐不同模块的同一时刻，跨时钟域不能直接相减。GNSS 和 WHEEL 的 input 记录代表输入，是否融合需结合 gnss 话题和 wheel_updates.csv 判断。测试屏蔽发生在管理器入口，底层传感器和 NDT 日志仍会出现。

[全局配置](config/localization_global.yaml) 的 logger 段控制等级、异步写入、控制台和文件开关。默认 info 记录逐帧管理器状态和各路主要输入输出，debug 增加原始 IMU 角速度。默认每秒刷新，警告及以上触发刷新，正常退出等待后台队列排空。订阅采用 best effort，过载时日志可能缺帧，不能代替原始 Bag。日志进程运行中意外退出不会停止定位。

默认单文件 50 MiB，保留 10 个历史文件，另加当前文件。最近历史为 localization.1.log。容量限制仅针对每次任务的统一文件，其他诊断和外部重定向不受此限制。若启动器将终端重定向到 launch.log，可关闭 console 避免重复写入。

## 从日志离线绘制轨迹

用本地浏览器打开 [trajectory.html](scripts/trajectory.html)，拖入同一次任务的 `logs/localization.log` 及需要的滚动文件。页面直接读取统一日志，不需要启动 ROS 或加载地图、CSV。请使用 info 或更详细的日志等级。多文件按消息时间排序、去重，不要混入其他任务。

- 按有效定位源着色时，以 sensor_time 配对 [OUTPUT] 和 [MANAGER]，依据 ndt_ok、gnss_ok 和 local_ok 分类。绿为三路同时有效，蓝为 NDT 与局部，紫为 GNSS 与局部，橙为纯局部推算。红圈标识丢失前的位置。有效状态不能证明 EKF 采纳了每个观测。旧版日志可同时选入含 origin_s 的启动日志和同一任务的 global_states.jsonl，未匹配的帧显示灰色。
- “实际输出”按发布话题和 pose_source 区分 EKF、局部增量推算与平滑恢复。时间轴单列 GNSS 输入、NDT 配准通过、转发给 EKF 的观测和各源可用性。紫圈表示 GNSS 消息对应的最近轨迹位置（相差不超过 0.15 秒），不代表天线坐标。测试屏蔽按 [TEST] 记录标出。
- 按定位质量着色时，使用 sigma_m 的水平标准差，以 0.2、0.5、1.0 米分档。这些仅为显示阈值。坐标取自 map 帧，和导出的 ENU 轨迹不同。
- 轨迹和下方的时间曲线可以悬停联动，支持缩放、平移和 PNG 导出。遇到 LOST 或相邻有效位姿间隔超过 0.5 秒时不连线。

## Autoware 1.9.0 定位输出

依据 [官方版本清单](https://github.com/autowarefoundation/autoware/blob/1.9.0/repositories/autoware.repos) 使用 autoware_launch 0.52.0、autoware_core 1.9.0、autoware_adapi_msgs 1.9.2。编译和运行需要 autoware_adapi_v1_msgs 与 diagnostic_msgs。以下接口由 fusion_manager 直接发布，无需输出转接节点。接入时关闭原定位栈和旧 state_adapter 对相同话题及 TF 的发布。此处只提供输出，未实现外部初始化服务 /localization/initialize。

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| /localization/kinematic_state | nav_msgs/msg/Odometry | map 中的位姿、base_link 速度及各自协方差 |
| /localization/pose_with_covariance | geometry_msgs/msg/PoseWithCovarianceStamped | 同一帧的地图位姿和协方差 |
| /localization/acceleration | geometry_msgs/msg/AccelWithCovarianceStamped | base_link 线加速度、角加速度和协方差 |
| /localization/initialization_state | autoware_adapi_v1_msgs/msg/LocalizationInitializationState | 初始化中 2、已初始化 3、丢失后未初始化 1 |
| /tf | tf2_msgs/msg/TFMessage | map → base_link，保留内部 TF 链 |
| /diagnostics | diagnostic_msgs/msg/DiagnosticArray | lig: localization，正常 OK、初始化及降级 WARN、丢失 ERROR |

前四项使用可靠传输、深度 1，初始化状态使用 transient_local，前三项使用 volatile。加速度由连续车体系速度按采样时间差分，协方差按两帧独立近似。首帧、恢复首帧、间隔超过 ekf_timeout_s 时不发加速度。正常、GNSS 辅助、局部推算共用标准话题，只有通过管理器保护的结果才输出。LOST 时停止标准位姿、速度、加速度和 map → base_link，继续报告状态与诊断。下游仍需检查消息时效。

车体原点和方向需要与 base_link 一致。标准 map 使用配准用 SurfMap.pcd 坐标，接入使用 ENU 导出地图的系统前必须统一地图基准。原始传感器和 ROS 公共话题保持原名。当前 run_fusion.sh 链路的内部话题统一使用 /lig/localization/ 前缀，例如 ndt、ndt_fusion、ekf、local_twist、global_status。日志内仍用短名称。旧版独立工具不适用这套话题约定。

## 官方精度监控回放

在镜像内使用 `TEST_ACCURACY=1 bash scripts/run_fusion.sh ...`，命令的位置参数和上文一致。测试会启动 Autoware 原生 `localization_error_monitor`，订阅 `/localization/kinematic_state`，加载镜像内 autoware_launch 的原始门限。独立接收进程将 `ellipse_error_status` 写入 `accuracy.csv`。不启用此选项时本脚本不会启动官方节点。与整车系统联调时避免重复启动同名监控。

- `bag_s` 为诊断时间，可能略晚于观测采样。按时间检查 `global_states.jsonl` 和 `received.csv` 以识别等待、停发及恢复，缺失诊断不能算通过。
- `level` 为 0 正常、1 警告、2 错误。官方 3σ 水平长半轴 `major_m` 警告及错误门限分别为 1.2、1.5 米，车体横向 `lateral_m` 分别为 0.25、0.30 米。
- 初始化和 LOST 重定位时，NDT 确认后等待全局 EKF 水平主轴标准差不超过 `manager.initial_max_sigma_m`，此时原始滤波日志继续记录，原因是 `waiting_initial_covariance`。正常运行后不再用这个启动门限。推算期保留漂移预算和原有保护机制，可能持续发布带有精度告警的位姿。
- 低速回放的平面位置过程噪声为每轴 0.0016 m²/s，激光差分平面速度标准差为 0.06 m/s。局部子地图提交上限调为 10 Hz，实际频率受前端同步和计算耗时限制。匹配开始跟踪后使用 NDT 历史运动预测，不再用低频 GNSS 整段位移覆盖单帧平移。若 EKF 角速度未及时到达，最多在 0.55 秒内用最近成功匹配的相对转角估计航向初值，仍按原始匹配条件验收。NDT 和 GNSS 观测方差下限保持不变。
- 这里检查的是估计协方差。激光局部和全局配准使用相同点云，GNSS 也参与了融合，它们的相互残差不能替代独立真值。部署前需要单独验证实际误差、时延和算力余量。

### 纯推算验收（短时外推与恢复更新后）

使用 Ubuntu 22.04 Docker、ROS 2 Humble、ARM 参数档和 11 月 24 日 Bag。短时注入回放倍率 0.70，63 秒注入和无故障对照倍率 0.75。未修改官方门限。断流按传感器时间在管理器入口屏蔽 GNSS 与 NDT 更新，NDT 进程仍在后台运行。定位使用 FAST-LIO2、IMU 和轮速，不增加备用地图定位。此试验不包含真实隧道环境造成的几何退化。

| 回放 | 双断流 | 前 3 秒内横向 3σ 峰值 | 前 10 秒内横向 3σ 峰值 | 首次 ERROR | 结果 |
| --- | ---: | ---: | ---: | ---: | --- |
| drCheck114s1 | 1 s | 20.10 cm | — | 无 | 通过 |
| drObserver0、1、2 | 3 s | 19.64～19.99 cm | — | 无 | 三次均通过 |
| drCheck114s10 | 10 s | 20.48 cm | 25.44 cm | 无 | WARN，恢复无 ERROR |
| drCheck382s10 | 10 s | 19.93 cm | 24.37 cm | 无 | 通过 |
| drCheck114s63 | 63 s | 20.44 cm | 25.40 cm | 14.71 s | 精度未通过 |
| drCheck382s63 | 63 s | 20.19 cm | 25.27 cm | 18.01 s | 精度未通过 |

原先一次 3 秒回放在测试观察进程退出时崩溃。改为同步退出执行器并释放订阅后，以 0.70、0.65、1.00 倍速重测，三次均正常退出。

两次 63 秒中断分别有 630 帧，均无 LOST，首发后最大间隔分别为 0.162 和 0.137 秒。恢复后约 2.52 和 2.50 秒回到 EKF 且精度诊断 OK。断流第 30 秒的横向 3σ 分别为 47.71 和 43.06 cm，第 60 秒为 86.57 和 82.84 cm。仅按约 57 米路程和 60 秒时间计算，附加漂移项自身的 3σ 已约 56 cm，尚未包含起点方差、偏航传播等。不能用压低发布协方差来代替精度验证。

横向差已使用 `tests/compare_outage.cpp` 重新计算。先前临时脚本误将高度列纳入四元数，影响了车体横向投影。这里按列名核对 ENU 轨迹，使用参考轨迹的插值航向，表中的官方 3σ 和诊断计数不受影响。用 `cmake --build /ws/fusion --target compare_outage` 构建，运行 `/ws/fusion/compare_outage 无故障对照目录 双断流目录`。

无故障对照 drCheckRef114 共 822 帧，其中 1 帧 WARN，无 ERROR。drCheckRef382 共 816 帧，全部 OK。按相同时间插值并投影到无故障车体横向，两个 10 秒试验的最大横向偏差分别约 4.55 和 10.36 cm。两个 63 秒试验约第 60 秒的偏差分别为 22.42 和 0.29 cm，最大偏差 24.40 和 9.76 cm。共享传感器的对照不能替代独立真值，也不能由此推断 3σ 覆盖率。

若开始双断流时激光扫描已超出短时外推窗口，但局部输入和绝对锚点仍在局部时限内，先输出原始 EKF 的短时预测和原始协方差。用 `waiting_fresh_scan` 和 `ekf_prediction` 标识，保持绝对观测时间不变。超过时限时仍执行丢失保护，已有推算不会倒回 EKF 预测。无故障对照是否遇到这一分支取决于调度，另用单元测试验证时限。

回放时同时指定 `TEST_OUTAGE="382 63"` 和 `TEST_ACCURACY=1`。结束后运行 `bash tests/check_outage.sh /回放目录`，按顺序核对里程计与官方诊断的主轴 3σ，并报告短时峰值、超限和恢复。退出码 0 表示该窗口通过，1 表示告警或连续性未达目标，2 表示日志不完整或无法对应。脚本不能验证绝对精度。

### HASCO 低速回放结果（前一版协方差模型）

11 月 24 日 Bag，分别屏蔽 GNSS 和 NDT 两路绝对观测 63 秒。取断流区间最后一次正式输出，按发布顺序配对 received.csv 和 accuracy.csv，核对主轴 3σ。恢复时间从解除屏蔽算到精度诊断首次返回 OK。

| 回放目录 | 屏蔽区间（秒） | 水平主轴方差（m²） | 横向 3σ（m） | 末帧 / 最大横向偏差（cm） | 恢复到 OK（秒） |
| --- | --- | ---: | ---: | ---: | ---: |
| drSync114 | [114,177) | 0.1648 | 1.214 | 20.17 / 22.71 | 2.52 |
| drSync382 | [382,445) | 0.2709 | 1.558 | 3.11 / 15.35 | 2.41 |

两次均连续输出，无 LOST。断流期间精度诊断分别有 627/629、621/630 帧 ERROR。旧版 awCheckDrop 在 382 秒起点的末帧主轴方差为 1.3879 m²，横向 3σ 为 3.520 m。各次回放的末帧时刻略有不同。横向偏差以同一 Bag 未屏蔽回放 drSyncRef100、drSyncRef 为参考，按时间插值并投影到参考车体横向。两者共享传感器，不能替代独立真值。低速漂移参数仅为试验值，未知相关性上界可能偏保守。

无注入对照中，drSyncRef100 有 13/817 帧 ERROR，约 180.11 秒时 NDT 观测年龄达到 0.509 秒，触发短时推算及恢复过渡。drSyncRef 有 1/820 帧 WARN，无 ERROR。12 月 25 日两段合并点云回放 drSyncB、drSyncC 正式输出分别为 240、197 帧，精度诊断均为 OK，drSyncC 首次输出前记录了 15 次 LOST。

### HASCO 低速回放结果（协方差重构前的基线）

Ubuntu 22.04 Docker，ROS 2 Humble，ARM 参数档，x86-64 主机。官方节点使用原始门限。主测试按 0.60 倍速回放，单独的掉头复测为 0.72 倍速。统计仅包含正式发布且收到官方诊断的时刻。不同调度时序可能导致结果不同。

| 任务目录 | Bag 时间范围（秒） | 首次有效位姿（秒） | OK / WARN / ERROR | 横向 3σ 中位 / P95 / 最大（厘米） |
| --- | --- | ---: | ---: | ---: |
| awCheckA，11 月 24 日 100923 | 368–453 | 371.29 | 815 / 4 / 0 | 17.15 / 19.35 / 28.27 |
| awCheckB，12 月 25 日 061644 | 0–32 | 1.31 | 311 / 0 / 0 | 13.65 / 14.35 / 18.07 |
| awCheckC，12 月 25 日 064102 | 0–25 | 5.18 | 200 / 0 / 0 | 14.20 / 15.88 / 22.27 |
| awCheckTurn，重复掉头段 | 368–400 | 371.70 | 286 / 1 / 0 | 17.36 / 19.67 / 25.22 |

前三段合计 1330 帧，1326 帧正常、4 帧警告、0 帧错误。警告在 371.61、385.71、422.12 和 442.12 秒。C 启动期间出现 EKF 超时和局部位姿不连续，重定位收敛后才开始发布。官方精度等级与管理器的 GNSS、NDT 健康状态分别统计。

**检查依据**

- GNSS 固定解水平方差下限仍为 0.04 m²。A、B、C 三段把发布到 EKF 的 GNSS 观测按时间对齐到最终轨迹，仅统计日志水平标准差小于 0.5 米的观测，横向绝对残差中位数为 2.66、7.25、10.01 厘米。静止段仍有偏差，不能直接采用驱动上报的近零方差。
- 三段已接受 NDT 的 fitness 中位数约为 0.030–0.035 m²。严格匹配的位置方差下限仍为 0.01 m²，补点和恢复时按原逻辑增大。A 段 NDT 与融合轨迹横向绝对残差 P95 为 3.14 厘米，两者具有相关性。
- A 段相隔约一秒的 NDT 与局部车体位姿横向增量差 RMS 约 2.74 厘米。低转速时三组原始激光差分横向速度 RMS 约 0.024–0.042 m/s。当前过程噪声和速度噪声是这组低速数据的试验取值，仍需独立标定。

**双断流对照**。awCheckDrop 在 382–445 秒屏蔽两路绝对观测。按官方诊断时间统计，该区间 630 帧中 7 帧正常、7 帧警告、616 帧错误。首次错误约 383.02 秒，解除屏蔽后于 447.41 秒首次恢复正常。取无故障 A 轨迹按时间线性插值作参考，约第 60 秒时水平差 19.5 厘米，横向差 9.39 厘米。此对照共享地图、雷达、IMU 和轮速，不能证明隧道内的真实精度，也不能据此缩小推算漂移预算。

## 验证与诊断

仅在测试时给回放命令加环境变量 `TEST_OUTAGE="378 63"`，即按 Bag 时间从第 378 秒开始，在管理器输入端屏蔽 GNSS 与 NDT 结果 63 秒。底层 NDT 仍在运行，这不能模拟实际隧道内的点云退化。此时独立进程订阅实际输出并写入 `received.csv`，另写 `autoware.csv` 供按纳秒时间戳核对标准输出与受保护位姿。检查最大间隔、话题切换和恢复，不能只看后台 EKF。

| 输出 | 用途 |
| --- | --- |
| /lig/localization/pose | NDT 可信时的地图位姿 |
| /lig/localization/gnss_fallback | GNSS 辅助降级位姿 |
| /lig/localization/laser_fallback | 局部推算降级位姿 |
| /lig/localization/global_status | 状态、原因、观测年龄和累计距离 |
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
