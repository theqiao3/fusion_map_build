# 融合建图框架 (Fusion Mapping Framework)

## 项目概述

这是一个基于ROS的2D融合建图框架，结合激光雷达扫描和视觉边缘检测进行地图构建。主要用于机器人SLAM（同时定位与建图）应用。

## 包结构

### 2dpcl
核心建图包，包含点云处理、数据融合和概率栅格地图构建功能。

- **功能模块**:
  - `bianyuan`: 从RGB和深度图像中提取边缘并生成点云
  - `BYchuli`: 点云预处理（变换、滤波、坐标系转换）
  - `fusion`: 将激光扫描和点云融合为统一的激光扫描数据
  - `map_build`: 基于融合数据的概率栅格地图构建

- **脚本工具**:
  - `build_map.py`: 轨迹记录工具
  - `map_compare.py`: 地图比较和评估工具

### mycar
机器人描述和仿真包，包含URDF模型和Gazebo世界文件。

- **功能**: 提供机器人模型定义和仿真环境

## 依赖项

- ROS (推荐Melodic或Noetic)
- PCL (Point Cloud Library)
- OpenCV
- Gazebo (用于仿真)

## 安装

1. 将项目文件夹放置在ROS工作空间的`src`目录下：
   ```
   cd ~/catkin_ws/src
   cp -r /path/to/融合建图 .
   ```

2. 安装依赖：
   ```
   sudo apt-get update
   sudo apt-get install ros-$ROS_DISTRO-pcl-ros ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-gazebo-ros
   ```

3. 编译工作空间：
   ```
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash
   ```

## 使用方法

### 核心建图流程

```
roslaunch 2dpcl yunxing.launch
```

该launch文件串联了从传感器采集、点云处理、扫描融合到地图构建的全部核心节点：
- `bianyuan`：读取RGB-D图像、提取边缘并发布点云
- `BYchuli`：旋转/坐标变换和直通滤波，生成面向激光雷达坐标系的点云
- `fusion`：融合真实LaserScan与处理后的点云，保证角度范围内得到更密集的扫描
- `map_build` 或 `map_build2`：消费融合扫描并维护概率栅格地图

### 选择地图构建器
'''
（本算法只进行建图，并没有SLAM里程计追踪，需要另外安装2D激光SLAM算法Gmapping、Cartographer等，提供机器人位姿的实时追踪（map->imu）,如果SLAM算法发布的是map到其他frame的位姿追踪，需要在代码“transformStamped = tf_buffer.lookupTransform("map", "imu", ros::Time(0), ros::Duration(0.1));”部分更改。如果使用map_build2，则必须使用Cartographer提供的位姿追踪，因为需要监听Cartographer发布的/trajectory_node_list话题来判断闭环）。如果需要运行其他数据集或者使用其他激光雷达和相机进行建图，则需要更改代码中的相机内参以及激光雷达到相机的位姿转换
'''

#### map_build（基础版）

- 订阅 `/fusion_scan`，将点云投影到地图栅格；网格尺寸 1800×1800，分辨率 0.03m
- 融合区域仅在 ±29°、8米以内，命中点会标记为“冻结”防止被后续低置信度覆盖
- 每帧更新空闲栅格的 log-odds 值并限制在 [-10, 20]，最终发布 0~100 的 OccupancyGrid
- 建图过程中若检测到连续旋转（3帧累计>3°）会阻塞 1 秒以稳定TF
- 运行命令：

```
rosrun 2dpcl map_build
```

#### map_build2（增强版）

- 使用更大的地图网格 2500×2500，并引入高斯权重（`sigma_range = 8.0m`）对远近栅格做衰减
- 缓存扫描历史（300帧）和每帧的栅格更新记录，可在闭环时回滚并重新绘制部分地图
- 订阅 `/trajectory_node_list`，检测轨迹 ID 2 的 loop closure，触发回滚重建；旋转检测改为非阻塞暂停
- 记录击中与空闲格子，并在重新发布时保留未知区域（值为 -1）以提高地图质量
- 依赖 DBoW3，因此在首次编译前请确保 `catkin_make` 能找到该库
- 运行命令：

```
rosrun 2dpcl map_build2
```

> 两个构建器均将地图发布到 `/map0`，默认 node name 都是 `probability_grid_mapping`，请勿同时运行它们以免 TF/话题互相干扰。

### 仿真环境

```
roslaunch mycar demo1.launch  # 或替换为 demo2、demo3
```

该包包含完整的 URDF、Gazebo world 以及传感器配置，可直接在仿真中验证建图效果并检查 TF 关系。

### 高级工具

#### 轨迹记录脚本

`build_map.py` 监听 `/trajectory_node_list` 的 `MarkerArray`，记录带时间戳的轨迹数据，适用于离线分析和地图修正：

```
rosrun 2dpcl build_map.py
```

默认在运行目录生成 `trajectory_<timestamp>.pkl`，日志输出当前写入的节点信息。

#### 地图比较脚本

```
python3 scrips/map_compare.py --base_yaml map/map_room_yuan.yaml \
   --other_yaml map/map_room2.yaml \
   --out_dir result/compare_out
```

脚本会读取两张 ROS 地图（PGM + YAML），在 `result/compare_out` 下生成对齐图像、几何误差指标（`metrics.json`）和其他辅助文件，便于定量评估不同建图流程的输出。

## 地图构建器对比

- **共性**：两个可执行文件都订阅 `/fusion_scan`、使用 `tf_buffer.lookupTransform("map", "imu", ...)` 得到机器人位姿，并发布到 `/map0`，默认 node name 是 `probability_grid_mapping`。
- **map_build**（基础版）：网格大小 1800×1800，±29°角度内、8m范围的击中点会被“冻结”，未命中栅格用 log-odds（[-10, 20]）更新，检测到连续旋转时会阻塞 1 秒以稳定 TF；不存储历史帧，直接发布 0~100 的 OccupancyGrid。
- **map_build2**（增强版）：网格扩大到 2500×2500，引入 `sigma_range = 8.0` 的高斯衰减调整命中/空闲权重，维护 300 帧的 `scan_history_buffer_` 和最多 100 帧的 `grid_update_history_`，在收到闭环信号（来自 `/trajectory_node_list` 的 id=2）时可以回滚、清除回滚范围并重新绘制；旋转检测改为非阻塞式暂停，并在重新发布时保留未知格（值为 -1）以保持地图质量。
- **额外依赖**：`map_build2` 使用 `DBoW3`，确保编译环境中能找到该库，否则需要先安装或指定路径。

## 数据流

1. 相机图像 → 边缘检测 → 点云生成
2. 点云预处理（变换、滤波）
3. 激光扫描 + 处理后点云 → 融合扫描
4. 融合扫描 → 概率栅格地图

## 结果文件

`result/` 目录收集了逐帧/版本的匹配评估、轨迹记录及 ablation 输出：
- `matching_results_summary*.txt`、`orb-slam_results.txt` 等文件记录不同参数组合的配准精度
- `pipei_*` 系列文本详述与地面真值或者不同算法的配准对比；`12.22/` 目录下保存了消融实验的结果
- `result/compare_out` 是 `map_compare.py` 的默认输出，包含对齐后的图像、`metrics.json` 与其他辅助文件

这些输出可结合主程序实时生成的 `/map0` 订阅数据进一步分析地图质量和轨迹稳定性。


## 许可证

TODO