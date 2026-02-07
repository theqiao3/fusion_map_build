#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/MapMetaData.h>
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
#include <deque> // ++ 引入deque头文件

class ProbabilityGridMapping {
public:
ProbabilityGridMapping(ros::NodeHandle &nh) : tf_listener(tf_buffer)
{
    // 此处订阅/fusion_scan话题，数据类型仍为 LaserScan（假设/fusion_scan已转换为 LaserScan格式）
    map_pub = nh.advertise<nav_msgs::OccupancyGrid>("/map0", 1);
    scan_sub = nh.subscribe("/fusion_scan", 1, &ProbabilityGridMapping::scanCallback, this);

    // 地图参数设置
    resolution = 0.03;         // 每个栅格分辨率
    grid_size = 1800;          // 地图尺寸1000x1000栅格
    center_x = grid_size / 2 -400;   // X 方向偏移，偏右50单位
    center_y = grid_size / 2 ;  // Y 方向偏移，偏左200单位
    // 初始化内部地图：初始 log odds 为 0（对应0.5概率）
    grid.assign(grid_size * grid_size, 0.0);
    // 初始化冻结标记数组，初始为false
    frozen.assign(grid_size * grid_size, false);
    
    // 对数概率更新参数
    l_occ = 1.0;              // 命中时增加 log odds
    l_free = -0.1;            // 空闲时减少 log odds
    L_min = -10.0;             // 下限
    L_max =  20.0;            // 上限

    // 设置 OccupancyGrid 元数据
    map_msg.header.frame_id = "map";
    map_msg.info.resolution = resolution;
    map_msg.info.width = grid_size;
    map_msg.info.height = grid_size;
    map_msg.info.origin.position.x = -center_x * resolution;
    map_msg.info.origin.position.y = -center_y * resolution;
    map_msg.info.origin.position.z = 0.0;
    map_msg.info.origin.orientation.x = 0.0;
    map_msg.info.origin.orientation.y = 0.0;
    map_msg.info.origin.orientation.z = 0.0;
    map_msg.info.origin.orientation.w = 1.0;
    
    ROS_INFO("Probability Grid Mapping node initialized.");
}

    void spin() {
        ros::spin();
    }

private:
    ros::Publisher map_pub;
    ros::Subscriber scan_sub;
    nav_msgs::OccupancyGrid map_msg;

    double resolution;
    int grid_size;
    int center_x ; 
    int center_y ;  
    std::vector<double> grid;   // 存储 log odds 值
    std::vector<bool> frozen;   // 冻结标记；若为 true，则该栅格不会被普通点云更新
    double l_occ;
    double l_free;
    double L_min;
    double L_max;

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;

    // ++ 从 map_build2.cpp 引入的部分
    std::deque<double> yaw_buffer;
    const size_t YAW_BUFFER_SIZE = 3;
    // --

    bool isValidGrid(int grid_x, int grid_y) {
        return (grid_x >= 0 && grid_x < grid_size && grid_y >= 0 && grid_y < grid_size);
    }

    std::pair<int, int> convertWorldToGrid(double x, double y) {
        int grid_x = static_cast<int>(std::round(x / resolution)) + center_x;
        int grid_y = static_cast<int>(std::round(y / resolution)) + center_y;
        return std::make_pair(grid_x, grid_y);
    }

    std::vector<std::pair<int, int>> traceLine(int x0, int y0, int x1, int y1) {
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
                    err += dx;
                }
                y += sy;
            }
        }
        return cells;
    }

    // TF 变换获取机器人在 map 坐标系下的位姿 (x,y,yaw)
    bool updateRobotPose(double &x, double &y, double &yaw) {
        geometry_msgs::TransformStamped transformStamped;
        try {
            transformStamped = tf_buffer.lookupTransform("map", "imu", ros::Time(0), ros::Duration(0.1));
            // transformStamped = tf_buffer.lookupTransform("map", "base_odom", ros::Time(0), ros::Duration(0.1));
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
            ROS_WARN("%s", ex.what());
            return false;
        }
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_msg) {
        double robot_x, robot_y, robot_yaw;
        if (!updateRobotPose(robot_x, robot_y, robot_yaw))
            return;
        
        // ++ 从 map_build2.cpp 引入的旋转检测逻辑
        // 位姿监测 - 检测连续旋转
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
                ros::Duration(1.0).sleep(); // 暂停1秒
            }
        }
        // -- 旋转检测逻辑结束

        // 将机器人位姿转换为栅格坐标
        int robot_grid_x, robot_grid_y;
        std::tie(robot_grid_x, robot_grid_y) = convertWorldToGrid(robot_x, robot_y);
        if (!isValidGrid(robot_grid_x, robot_grid_y)) {
            ROS_WARN("Robot pose out of grid bounds.");
            return;
        }
        
        int num_ranges = scan_msg->ranges.size();
        double angle_min = scan_msg->angle_min;
        double angle_increment = scan_msg->angle_increment;
        
        // 设置激光角度和距离的过滤条件
        double valid_min_range = 0.1;
        double valid_max_range = 12.0;
        // 融合区域：角度[-45°,45°]（以弧度表示）且有效距离<=8.0m
        // double fusion_lower_angle = -45.0 * M_PI / 180.0;
        // double fusion_upper_angle =  45.0 * M_PI / 180.0;
        double fusion_lower_angle = -29.0 * M_PI / 180.0;
        double fusion_upper_angle =  29.0 * M_PI / 180.0;
        double fusion_max_range = 8.0;
        
        for (int i = 0; i < num_ranges; i++) {
            double r = scan_msg->ranges[i];
            double angle = angle_min + i * angle_increment;
            
            if (r < valid_min_range || r > valid_max_range)
                continue;
            
            // 判定此扫描点是否为融合更新（fusion区域）
            bool isFusion = (angle >= fusion_lower_angle && angle <= fusion_upper_angle && r <= fusion_max_range);
            
            // 计算激光点在世界坐标系中的位置
            double laser_x = r * cos(robot_yaw + angle);
            double laser_y = r * sin(robot_yaw + angle);
            double world_x = robot_x + laser_x;
            double world_y = robot_y + laser_y;
            int grid_x, grid_y;
            std::tie(grid_x, grid_y) = convertWorldToGrid(world_x, world_y);
            if (!isValidGrid(grid_x, grid_y))
                continue;
        
            // 对机器人到激光点之间所有空闲栅格执行 l_free 更新
            std::vector<std::pair<int, int>> free_cells = traceLine(robot_grid_x, robot_grid_y, grid_x, grid_y);
            for (auto cell : free_cells) {
                int cx = cell.first;
                int cy = cell.second;
                if (isValidGrid(cx, cy)) {
                    int idx = cy * grid_size + cx;
                    // 普通更新时，如果该栅格被冻结则跳过更新
                    if (!isFusion && frozen[idx])
                        continue;
                    double current_value = grid[idx];
                    double new_value = current_value + l_free;
                    grid[idx] = std::max(new_value, L_min);
                }
            }
            // 对激光击中点执行 l_occ 更新
            int hit_idx = grid_y * grid_size + grid_x;
            // 普通更新时，若该栅格已被冻结则不更新
            if (!isFusion && frozen[hit_idx])
                continue;
            double current_value = grid[hit_idx];
            double new_value = current_value + l_occ;
            grid[hit_idx] = std::min(new_value, L_max);
            // 如果是融合更新，则置该栅格为“冻结”状态：
            if (isFusion) {
                frozen[hit_idx] = true;
            }
        }
        publishMap();
    }

    void publishMap() {
        // 转换 log odds 到概率，再转换为 0～100 的整数表示：p = 1 - 1/(1+exp(l))
        std::vector<int8_t> occ_data(grid.size(), 50);
        for (size_t i = 0; i < grid.size(); i++) {
            double odds = grid[i];
            double p = 1.0 - 1.0 / (1.0 + exp(odds));
            int occ = static_cast<int>(round(p * 100.0));
            // 限制 occ 在 [0, 100]
            occ = std::min(100, std::max(0, occ));
            occ_data[i] = occ;
        }
        map_msg.header.stamp = ros::Time::now();
        map_msg.data = occ_data;
        map_pub.publish(map_msg);
        ROS_INFO("Map published.");
    }

};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "probability_grid_mapping");
    ros::NodeHandle nh;
    ProbabilityGridMapping mapping(nh);
    mapping.spin();
    return 0;
}