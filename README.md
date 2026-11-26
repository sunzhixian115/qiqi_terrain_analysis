# qiqi_terrain_analysis

ROS 2 Humble 近场地形分析包，基于北极熊开源导航栈的 `terrain_analysis` 改造。节点接收已配准的激光点云和雷达里程计，估计局部地面高度，将点相对地面的高度写入 `PointCloud2.intensity`。输出可接入 Nav2 `IntensityVoxelLayer`，供 MPPI 等局部控制器使用。

```text
registered_scan + lidar_odometry
  → 历史点整理 → 地面高度估计 → 局部平面拟合 → terrain_map
```

## 改动

- **近场历史点管理**。近场与远场分别使用有限保留时间。体素批量整理时，按年龄过滤并将点数限制在配置上限内，超限时优先保留时间戳较新的点。清理按点云时间戳推进，在批量整理时执行。
- **局部地面拟合**。先计算平面栅格的地面高度候选，再用邻域内有效候选拟合 `z = ax + by + c`。检查样本数量、矩阵退化、坡度和 RMS 残差。拟合通过后用平面高度计算偏差，失败时沿用原有高度估计。
- **接口兼容**。保留 `terrain_analysis` 节点名、话题和消息类型。输出使用 `odom` 坐标系并保留输入点云的原始时间戳。

当前利用有限寿命维护历史点。射线可见性清除尚未实现，配置内的三个可见性参数为预留项。

## 构建与启动

在已安装 ROS 2 Humble 的环境中执行：

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/terrain_ws/src
cd ~/terrain_ws
git clone https://github.com/sunzhixian115/qiqi_terrain_analysis.git src/qiqi_terrain_analysis
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select qiqi_terrain_analysis --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch qiqi_terrain_analysis terrain_analysis.launch.xml
```

默认加载 [`config/terrain_analysis.yaml`](config/terrain_analysis.yaml)。可通过 `params_file:=<yaml路径>` 覆盖，YAML 节点键仍为 `terrain_analysis`。已有导航 launch 直接指定 `package="qiqi_terrain_analysis"`、`executable="terrainAnalysis"`、`name="terrain_analysis"` 即可接入。输入由上游驱动和配准节点提供。

| 方向 | 话题 | 消息 |
| --- | --- | --- |
| 输入 | `registered_scan` | `sensor_msgs/msg/PointCloud2`，配准到 `odom` 的 XYZ/I 点云 |
| 输入 | `lidar_odometry` | `nav_msgs/msg/Odometry`，与点云使用同一 `odom` 坐标系 |
| 可选输入 | `map_clearing`、`joy` | `std_msgs/msg/Float32`、`sensor_msgs/msg/Joy`，保留原有手动清理入口 |
| 输出 | `terrain_map` | `sensor_msgs/msg/PointCloud2`，`intensity` 表示相对地面高度，单位为米 |

## 主要参数

| 参数 | 配置值 | 作用 |
| --- | --- | --- |
| `noDecayDis` | `3.0` m | 近场范围 |
| `nearFieldMaxAge` / `decayTime` | `2.0` / `0.5` s | 近场和远场的点年龄阈值 |
| `maxCachedPointsPerTerrainVoxel` | `4000` | 每个大体素批量整理后的点数上限 |
| `useLocalPlaneFit` | `true` | 关闭后沿用原高度估计，历史点管理仍生效 |
| `planeFitRadius` / `planeFitMinPoints` | `0.6` m / `6` | 拟合的邻域半径及最少候选栅格数 |
| `planeFitMaxSlopeDeg` / `planeFitResidualThreshold` | `35.0`° / `0.08` m | 坡度及 RMS 残差的验收条件 |

## 验证记录

在 Mid-360 建图模式下验证了点云到 Nav2 局部代价地图的链路。Release 构建中，配准点云和 `/terrain_map` 都约为 **20 Hz**。记录的 **168 帧**地形输出与输入时间戳逐帧一致，XYZ 和高度字段均为有限值。

另用同一路真实点云对齐 **278 帧**作对照，仅切换局部平面拟合开关。两组均约为 **20 Hz**，达到局部代价层 `0.15 m` 门槛的点数中位数由 387.5 变为 367。该批数据未标注地面和障碍，结果反映输出差异。坡道误检率、障碍移走后的清除耗时与整车绕障收益仍待测量。

## 来源与许可

基于 [SMBU PolarBear Robotics Team 的 `terrain_analysis`](https://github.com/SMBU-PolarBear-Robotics-Team/terrain_analysis) 改造，保留源文件版权声明。许可证见 [Apache-2.0](LICENSE)。
