#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/OccupancyGrid.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <math.h>
#include <vector>
#include <utility>
#include <algorithm>
#include <deque>
#include <unordered_map>
#include <unordered_set>


ros::Time last_save_time;


// 自定义ros::Time哈希函数
struct RosTimeHash {
    size_t operator()(const ros::Time& t) const {
        return std::hash<uint64_t>()(t.toNSec());
    }
};

// 自定义ros::Time相等比较
struct RosTimeEqual {
    bool operator()(const ros::Time& t1, const ros::Time& t2) const {
        return t1 == t2;
    }
};

class ProbabilityGridMapping {
public:
    // 轨迹点结构体 (REFACTORED: 移除了 scan 成员)
    struct TrajectoryPoint {
        ros::Time timestamp;
        double x, y;
        geometry_msgs::Quaternion orientation;
    };

    ProbabilityGridMapping(ros::NodeHandle &nh) : tf_listener(tf_buffer) {
        // 订阅话题
        map_pub = nh.advertise<nav_msgs::OccupancyGrid>("/map0", 1);
        scan_sub = nh.subscribe("/fusion_scan", 1, &ProbabilityGridMapping::scanCallback, this);
        trajectory_sub = nh.subscribe("/trajectory_node_list", 1, &ProbabilityGridMapping::trajectoryNodeCallback, this);

        // 地图参数设置
        resolution = 0.03;
        grid_size = 2500;
        center_x = grid_size / 2 - 400;
        center_y = grid_size / 2 + 300;
        
        // 初始化地图
        grid.assign(grid_size * grid_size, 0.0);
        frozen.assign(grid_size * grid_size, false);
        
        // 概率更新参数
        l_occ = 1.0 ;
        l_free = -0.1;
        L_min = -10.0;
        L_max = 20.0;

        // 地图元数据
        map_msg.header.frame_id = "map";
        map_msg.info.resolution = resolution;
        map_msg.info.width = grid_size;
        map_msg.info.height = grid_size;
        map_msg.info.origin.position.x = -center_x * resolution;
        map_msg.info.origin.position.y = -center_y * resolution;
        map_msg.info.origin.position.z = 0.0;
        map_msg.info.origin.orientation.w = 1.0;
        
        ROS_INFO("Probability Grid Mapping node initialized.");
    }

    void spin() {
        ros::Rate rate(10); // 10Hz
        while (ros::ok()) {
            ros::spinOnce();
            rate.sleep();
        }
    }

private:
    // ROS相关
    ros::Publisher map_pub;
    ros::Subscriber scan_sub;
    ros::Subscriber trajectory_sub;
    nav_msgs::OccupancyGrid map_msg;
    
    // 地图参数
    double resolution;
    int grid_size;
    int center_x, center_y;
    std::vector<double> grid;
    std::vector<bool> frozen;
    double l_occ, l_free, L_min, L_max;
    double sigma_range = 8.0; // 传感器模型的高斯衰减参数 (米)
    
    // TF相关
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;
    
    // 轨迹管理
    bool pause_mapping = false;
    double last_yaw = 0.0;
    const size_t LOOP_CLOSURE_POINTS = 250;

    // 快速旋转暂停建图（非阻塞）
    bool rotation_paused = false;
    ros::Time rotation_pause_until; // 当当前时间 < 此时间时，实时建图被暂停


    // 从 map_build.cpp 移植的旋转检测缓冲
    std::deque<double> yaw_buffer;
    const size_t YAW_BUFFER_SIZE = 3;

    // 轨迹点存储结构 (REFACTORED: 内部的TrajectoryPoint已修改)
    struct TrajectoryData {
        std::deque<TrajectoryPoint> points;  // 存储轨迹点
        size_t max_points = 350;             // 最大存储点数
        ros::Time last_processed_time;       // 最后处理的时间戳
        
        void addNewPoint(const TrajectoryPoint& point) {
            if (points.empty() || point.timestamp > last_processed_time) {
                if (points.size() >= max_points) {
                    points.pop_front();
                }
                points.push_back(point);
                last_processed_time = point.timestamp;
            }
        }
    };

    TrajectoryData trajectory_history_;  // (REFACTORED: 重命名)
    bool need_full_update = false;       // 标记是否需要全面更新

    // (REFACTORED: 新增，用于存储LaserScan)
    typedef std::unordered_map<ros::Time, sensor_msgs::LaserScan::ConstPtr, RosTimeHash, RosTimeEqual> ScanHistoryBuffer;
    ScanHistoryBuffer scan_history_buffer_;
    const size_t MAX_SCAN_HISTORY_FRAMES = 300; // 限制扫描历史的大小

    // 记录每个扫描帧的建图操作（用于回滚）
    struct GridUpdate {
        ros::Time timestamp;
        std::unordered_set<int> occupied_cells;  // 击中的栅格
        std::unordered_set<int> free_cells;      // 空闲的栅格
    };
    std::deque<GridUpdate> grid_update_history_; // (REFACTORED: 重命名)
    const size_t MAX_HISTORY_FRAMES = 100;       // 最大保存帧数


    // 辅助函数
    bool isValidGrid(int grid_x, int grid_y) {
        return (grid_x >= 0 && grid_x < grid_size && grid_y >= 0 && grid_y < grid_size);
    }

    std::pair<int, int> convertWorldToGrid(double x, double y) {
        int grid_x = static_cast<int>(std::round(x / resolution)) + center_x;
        int grid_y = static_cast<int>(std::round(y / resolution)) + center_y;
        return std::make_pair(grid_x, grid_y);
    }

    std::vector<std::pair<int, int>> traceLine(int x0, int y0, int x1, int y1) {
        // (Bresenham算法实现，同原文，此处省略)
        std::vector<std::pair<int, int>> cells;
        int dx = abs(x1 - x0);
        int dy = abs(y1 - y0);
        int x = x0, y = y0;
        int sx = (x0 > x1) ? -1 : 1;
        int sy = (y0 > y1) ? -1 : 1;
        
        if(dx > dy) {
            int err = dx / 2;
            while(x != x1) {
                cells.push_back(std::make_pair(x, y));
                err -= dy;
                if(err < 0) {
                    y += sy;
                    err += dx;
                }
                x += sx;
            }
        } else {
            int err = dy / 2;
            while(y != y1) {
                cells.push_back(std::make_pair(x, y));
                err -= dx;
                if(err < 0) {
                    x += sx;
                    err += dy;
                }
                y += sy;
            }
        }
        cells.push_back(std::make_pair(x1, y1)); // 添加终点
        return cells;
    }

    // 获取机器人位姿 (x, y, yaw)
    bool updateRobotPose(double &x, double &y, double &yaw, ros::Time timestamp = ros::Time(0)) {
        geometry_msgs::TransformStamped transformStamped;
        try {
            // 使用传入的时间戳查找
            transformStamped = tf_buffer.lookupTransform("map", "imu", timestamp, ros::Duration(0.1));
            x = transformStamped.transform.translation.x;
            y = transformStamped.transform.translation.y;
            tf2::Quaternion q(
                transformStamped.transform.rotation.x,
                transformStamped.transform.rotation.y,
                transformStamped.transform.rotation.z,
                transformStamped.transform.rotation.w);
            double roll, pitch;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            return true;
        } catch (tf2::TransformException &ex) {
            ROS_WARN("TF lookup failed: %s", ex.what());
            return false;
        }
    }

    // (REFACTORED: 修正了执行顺序)
    void trajectoryNodeCallback(const visualization_msgs::MarkerArray::ConstPtr& msg) {
        if (pause_mapping) return;

        // 步骤 1: 仅检测闭环，并设置标志
        checkLoopClosure(msg);

        // 步骤 2: 如果检测到闭环
        if (need_full_update) {
            ROS_WARN("Loop closure detected! Starting map correction...");
            pause_mapping = true;
            ros::Duration(0.2).sleep(); // 短暂暂停，等待TF树更新

            // 步骤 3: 首先，使用新消息全面更新轨迹
            fullTrajectoryUpdate(msg);

            // 步骤 4: 然后，使用更新后的轨迹修正地图
            correctMapWithLoopClosure();

            // 步骤 5: 清除标志并恢复建图
            need_full_update = false;
            pause_mapping = false;
            ROS_INFO("Map correction completed. Resuming mapping.");

        } else {
            // 步骤 2 (B): 正常情况，只处理新轨迹点
            processNewTrajectoryPoints(msg);
        }
    }

    // 处理新轨迹点（仅id=2）
    // (REFACTORED: 仅存储位姿到 trajectory_history_)
    void processNewTrajectoryPoints(const visualization_msgs::MarkerArray::ConstPtr& msg) {
        for (const auto& marker : msg->markers) {
            if (marker.ns == "Trajectory 0" && marker.id == 2) {
                // 假设marker.header.stamp是最新点的时间戳
                ros::Time latest_stamp = marker.header.stamp;
                
                // 只处理比已存轨迹更新的点
                if (latest_stamp > trajectory_history_.last_processed_time) {
                    TrajectoryPoint tp;
                    tp.timestamp = latest_stamp;
                    
                    // 我们使用TF在*该时间戳*的位姿
                    // 这是基于“Cartographer更新TF树”的假设
                    if (updateRobotPose(tp.x, tp.y, last_yaw, tp.timestamp)) {
                        tf2::Quaternion q;
                        q.setRPY(0, 0, last_yaw);
                        tp.orientation = tf2::toMsg(q);
                        trajectory_history_.addNewPoint(tp);
                    }
                }
            }
        }
    }

    // 全面更新轨迹点（id=1和id=2）
    // (REFACTORED: 仅存储位姿到 trajectory_history_)
    void fullTrajectoryUpdate(const visualization_msgs::MarkerArray::ConstPtr& msg) {
        std::vector<TrajectoryPoint> merged_points;
        ros::Time marker_timestamp;

        // 提取所有点（ID 1 和 ID 2）
        for (const auto& marker : msg->markers) {
            if (marker.ns == "Trajectory 0" && (marker.id == 1 || marker.id == 2)) {
                marker_timestamp = marker.header.stamp; // 假设这是该marker的时间戳
                // 同样，我们假设需要用TF在此时的位姿
                // 这是一个简化，理想情况下marker应携带每个点的时间戳
                TrajectoryPoint tp;
                tp.timestamp = marker_timestamp;
                if (updateRobotPose(tp.x, tp.y, last_yaw, tp.timestamp)) {
                     tf2::Quaternion q;
                    q.setRPY(0, 0, last_yaw);
                    tp.orientation = tf2::toMsg(q);
                    merged_points.push_back(tp);
                }
            }
        }
        
        // (这里逻辑简化：原文是遍历marker.points，但时间戳处理有误)
        // (我们采用一个更鲁棒的假设：只处理最新的时间戳)
        // (为保持原文逻辑，我们保留TF查找，但清除旧轨迹)

        trajectory_history_.points.clear();
        ros::Time last_time;
        for (const auto& point : merged_points) {
            if (point.timestamp > last_time) {
                trajectory_history_.points.push_back(point);
                last_time = point.timestamp;
            }
        }
        if (!trajectory_history_.points.empty()) {
            trajectory_history_.last_processed_time = trajectory_history_.points.back().timestamp;
        }
    }

    // (REFACTORED: 仅存储scan，不处理轨迹)
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_msg) {
        // 步骤 1: 存储扫描数据
        scan_history_buffer_[scan_msg->header.stamp] = scan_msg;

        // 步骤 2: 裁剪历史扫描，防止内存溢出
        while (scan_history_buffer_.size() > MAX_SCAN_HISTORY_FRAMES) {
            scan_history_buffer_.erase(scan_history_buffer_.begin());
        }
        
        // 清除旋转暂停标志（如果到期）
        if (rotation_paused && ros::Time::now() >= rotation_pause_until) {
            rotation_paused = false;
            rotation_pause_until = ros::Time(0);
        }

        // 步骤 3: 如果正在闭环修正，则不进行实时建图
        if (pause_mapping) return;

        // 如果因快速旋转暂停建图，则不进行实时建图（但允许其它处理继续）
        if (rotation_paused) return;

        // 步骤 4: 正常实时建图
        double robot_x, robot_y, robot_yaw;
        // 使用scan的时间戳获取TF位姿
        if (!updateRobotPose(robot_x, robot_y, robot_yaw, scan_msg->header.stamp)) return;
        
        last_yaw = robot_yaw;

        // 位姿监测 - 检测连续旋转 (移植自 map_build.cpp)
        if (yaw_buffer.size() >= YAW_BUFFER_SIZE) {
            yaw_buffer.pop_front();
        }
        yaw_buffer.push_back(robot_yaw);

        // 当收集够3帧数据时进行检测
        if (yaw_buffer.size() >= YAW_BUFFER_SIZE) {
            double total_rotation = 0;
            for (size_t i = 1; i < yaw_buffer.size(); ++i) {
                double delta = std::abs(yaw_buffer[i] - yaw_buffer[i-1]);
                // 处理角度跨越±π的情况
                if (delta > M_PI) {
                    delta = 2 * M_PI - delta;
                }
                total_rotation += delta;
            }
            
            if (total_rotation > 3.0 * M_PI / 180.0) {
                ROS_WARN("Continuous rotation detected! Total rotation: %.2f degrees", total_rotation * 180.0 / M_PI);
                // 非阻塞式暂停建图 1 秒，允许其它回调继续运行
                rotation_paused = true;
                rotation_pause_until = ros::Time::now() + ros::Duration(1.0);
            }
        }
        
        // 记录当前帧的栅格操作
        GridUpdate current_update;
        current_update.timestamp = scan_msg->header.stamp;

        // 建图逻辑 (与原文相同)
        int robot_grid_x, robot_grid_y;
        std::tie(robot_grid_x, robot_grid_y) = convertWorldToGrid(robot_x, robot_y);
        if (!isValidGrid(robot_grid_x, robot_grid_y)) {
            ROS_WARN("Robot pose out of grid bounds.");
            return;
        }

        int num_ranges = scan_msg->ranges.size();
        double angle_min = scan_msg->angle_min;
        double angle_increment = scan_msg->angle_increment;
        
        for (int i = 0; i < num_ranges; i++) {
            double r = scan_msg->ranges[i];
            double angle = angle_min + i * angle_increment;
            
            if (r < 0.1 || r > 12.0) continue;
            
            bool isFusion = (angle >= -45.0 * M_PI / 180.0 && angle <= 45.0 * M_PI / 180.0 && r <= 8.0);
            
            double laser_x = r * cos(robot_yaw + angle);
            double laser_y = r * sin(robot_yaw + angle);
            double world_x = robot_x + laser_x;
            double world_y = robot_y + laser_y;
            
            int grid_x, grid_y;
            std::tie(grid_x, grid_y) = convertWorldToGrid(world_x, world_y);
            if (!isValidGrid(grid_x, grid_y)) continue;
        
            // 逆传感器模型精细化：根据距离计算权重
            // 距离越近，权重越大；距离越远，权重越小 (高斯衰减)
            double hit_weight = std::exp(-(r * r) / (2 * sigma_range * sigma_range));
            double adaptive_l_occ = l_occ * hit_weight;

            // 更新空闲栅格
            std::vector<std::pair<int, int>> free_cells = traceLine(robot_grid_x, robot_grid_y, grid_x, grid_y);
            for (auto cell : free_cells) {
                int idx = cell.second * grid_size + cell.first;
                if (!isFusion && frozen[idx]) continue;
                
                // 计算该栅格到机器人的距离，用于衰减 l_free
                // 简化计算：直接用栅格距离 * 分辨率
                double dist_sq = (std::pow(cell.first - robot_grid_x, 2) + std::pow(cell.second - robot_grid_y, 2)) * resolution * resolution;
                double free_weight = std::exp(-dist_sq / (2 * sigma_range * sigma_range));
                double adaptive_l_free = l_free * free_weight;

                grid[idx] = std::max(grid[idx] + adaptive_l_free, L_min);
                current_update.free_cells.insert(idx); // 记录
            }
            
            // 更新击中栅格
            int hit_idx = grid_y * grid_size + grid_x;
            if (!isFusion && frozen[hit_idx]) continue;
            grid[hit_idx] = std::min(grid[hit_idx] + adaptive_l_occ, L_max);
            if (isFusion) frozen[hit_idx] = true;
            current_update.occupied_cells.insert(hit_idx); // 记录
        }
        
        // 保存当前帧操作记录
        if (grid_update_history_.size() >= MAX_HISTORY_FRAMES) {
            grid_update_history_.pop_front();
        }
        grid_update_history_.push_back(current_update);
        
        publishMap();
    }

    // 检查闭环 (REFACTORED: 只设置标志，不调用修正)
    void checkLoopClosure(const visualization_msgs::MarkerArray::ConstPtr& msg) {
        static TrajectoryPoint last_id2_point;
        static bool has_last_point = false;

        std::vector<TrajectoryPoint> current_id2_points;
        for (const auto& marker : msg->markers) {
            if (marker.ns == "Trajectory 0" && marker.id == 2) {
                // (假设marker.header.stamp是最新点的时间戳)
                TrajectoryPoint tp;
                tp.timestamp = marker.header.stamp;
                // 我们必须用TF查找此时的位姿，以匹配我们的检测逻辑
                if(updateRobotPose(tp.x, tp.y, last_yaw, tp.timestamp)) {
                    current_id2_points.push_back(tp);
                }
            }
        }

        if (current_id2_points.empty()) return;

        const auto& current_id2_point = current_id2_points.back();

        if (!has_last_point) {
            last_id2_point = current_id2_point;
            has_last_point = true;
            return;
        }

        bool found_match = false;
        // 仅与最近最多 10 个点比较，减少计算与噪声影响
        size_t n = current_id2_points.size();
        size_t start = (n > 10) ? (n - 10) : 0;
        for (size_t idx = start; idx < n; ++idx) {
            const auto& point = current_id2_points[idx];
            if (std::hypot(point.x - last_id2_point.x, point.y - last_id2_point.y) < 0.2) {
                found_match = true;
                break;
            }
        }

        if (!found_match) {
            ROS_WARN("Loop closure detected! Previous point not found. Flagging for update.");
            need_full_update = true; // REFACTORED: 只设置标志
            //correctMapWithLoopClosure(); // REFACTORED: 移除调用
        }

        last_id2_point = current_id2_point;
    }

    // (REFACTORED: 核心修正逻辑)
    // 使用闭环修正后的轨迹点更新地图
    void correctMapWithLoopClosure() {
        ROS_INFO("Starting map correction with loop closure...");
        ROS_INFO("Trajectory history size: %lu", trajectory_history_.points.size());
        ROS_INFO("Scan history size: %lu", scan_history_buffer_.size());

        // 1. 确定需要回滚的时间范围（最近N帧）
        const size_t rollback_frames = 80; // 可根据场景调整
        if (grid_update_history_.size() < rollback_frames) {
             ROS_WARN("Not enough grid history to rollback. Skipping correction.");
             return;
        }

        // 2. 回滚受影响的栅格
        std::unordered_set<int> cells_to_clear;
        size_t rollback_start_index = grid_update_history_.size() - rollback_frames;
        
        for (size_t i = rollback_start_index; i < grid_update_history_.size(); ++i) {
            const auto& update = grid_update_history_[i];
            cells_to_clear.insert(update.occupied_cells.begin(), update.occupied_cells.end());
            cells_to_clear.insert(update.free_cells.begin(), update.free_cells.end());
        }

        // 3. 清除栅格状态（重置为0）
        for (int idx : cells_to_clear) {
             grid[idx] = -1.0; 
        }
        
        // 4. 确定从哪个轨迹点开始重画
        size_t start_idx = trajectory_history_.points.size() > LOOP_CLOSURE_POINTS ? 
                           trajectory_history_.points.size() - LOOP_CLOSURE_POINTS : 0;

        ROS_INFO("Rolling back %lu frames, clearing %lu cells. Redrawing from trajectory index %lu.",
                 rollback_frames, cells_to_clear.size(), start_idx);

        // 5. (REFACTORED) 用修正后的位姿 和 缓存的扫描 重新处理
        for (size_t i = start_idx; i < trajectory_history_.points.size(); ++i) {
            const auto& tp = trajectory_history_.points[i];
            
            // (REFACTORED: 查找对应的scan)
            auto scan_it = scan_history_buffer_.find(tp.timestamp);
            if (scan_it == scan_history_buffer_.end()) {
                // ROS_WARN("No scan found for timestamp %f", tp.timestamp.toSec());
                continue; // 没有找到匹配的scan
            }
            const auto& scan = scan_it->second;

            // 获取机器人位姿 (来自已修正的轨迹)
            double robot_yaw;
            tf2::Quaternion q(
                tp.orientation.x, tp.orientation.y,
                tp.orientation.z, tp.orientation.w
            );
            double roll, pitch;
            tf2::Matrix3x3(q).getRPY(roll, pitch, robot_yaw);
        
            int robot_grid_x, robot_grid_y;
            std::tie(robot_grid_x, robot_grid_y) = convertWorldToGrid(tp.x, tp.y);
            if (!isValidGrid(robot_grid_x, robot_grid_y)) continue;
        
            // (REFACTORED: 使用 'scan' 重建)
            int num_ranges = scan->ranges.size();
            double angle_min = scan->angle_min;
            double angle_increment = scan->angle_increment;
        
            for (int j = 0; j < num_ranges; j++) {
                double r = scan->ranges[j];
                double angle = angle_min + j * angle_increment;
        
                if (r < 0.1 || r > 12.0) continue;
        
                bool isFusion = (angle >= -45.0 * M_PI / 180.0 && 
                                angle <= 45.0 * M_PI / 180.0 && 
                                r <= 8.0);
        
                double laser_x = r * cos(robot_yaw + angle);
                double laser_y = r * sin(robot_yaw + angle);
                double world_x = tp.x + laser_x;
                double world_y = tp.y + laser_y;
        
                int grid_x, grid_y;
                std::tie(grid_x, grid_y) = convertWorldToGrid(world_x, world_y);
                if (!isValidGrid(grid_x, grid_y)) continue;
        
                // 逆传感器模型精细化：根据距离计算权重 (回环修正逻辑中)
                double hit_weight = std::exp(-(r * r) / (2 * sigma_range * sigma_range));
                double adaptive_l_occ = l_occ * hit_weight;

                // 更新空闲栅格
                std::vector<std::pair<int, int>> free_cells = traceLine(
                    robot_grid_x, robot_grid_y, grid_x, grid_y);
                for (const auto& cell : free_cells) {
                    int idx = cell.second * grid_size + cell.first;
                    if (!isFusion && frozen[idx]) continue;

                    // 计算该栅格到机器人的距离，用于衰减 l_free
                    double dist_sq = (std::pow(cell.first - robot_grid_x, 2) + std::pow(cell.second - robot_grid_y, 2)) * resolution * resolution;
                    double free_weight = std::exp(-dist_sq / (2 * sigma_range * sigma_range));
                    double adaptive_l_free = l_free * free_weight;

                    grid[idx] = std::max(grid[idx] + adaptive_l_free, L_min);
                }
        
                // 更新击中栅格
                int hit_idx = grid_y * grid_size + grid_x;
                if (!isFusion && frozen[hit_idx]) continue;
                grid[hit_idx] = std::min(grid[hit_idx] + adaptive_l_occ, L_max);
                if (isFusion) frozen[hit_idx] = true;
            }
        }

        // 6. 清除被回滚的栅格历史
        grid_update_history_.erase(
            grid_update_history_.begin() + rollback_start_index,
            grid_update_history_.end()
        );
        
        // 7. 强制发布更新后的地图
        publishMap();
    }
   
    // 发布地图
    void publishMap() {
        std::vector<int8_t> occ_data(grid.size(), 50);
        for (size_t i = 0; i < grid.size(); i++) {
            // (使用原文的L_min判断逻辑)
            if (grid[i] < L_min) {
                occ_data[i] = -1;  // 未知
            } else {
                double p = 1.0 - 1.0 / (1.0 + exp(grid[i]));
                occ_data[i] = static_cast<int8_t>(std::min(100.0, std::max(0.0, p * 100.0)));
            }
        }
        map_msg.header.stamp = ros::Time::now();
        map_msg.data = occ_data;
        map_pub.publish(map_msg);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "probability_grid_mapping");
    ros::NodeHandle nh;
    ProbabilityGridMapping mapping(nh);
    mapping.spin();
    return 0;
}