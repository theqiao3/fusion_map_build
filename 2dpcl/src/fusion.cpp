#include <ros/ros.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/LaserScan.h>
#include <cmath>  // 用于数学运算

class LaserScanFusion {
public:
    LaserScanFusion() : nh_("~"), scan_pub_rate_(10) {
        // 订阅原始LaserScan消息
        laser_scan_sub_ = nh_.subscribe("/scan", 1, &LaserScanFusion::laserScanCallback, this);
        // 订阅点云消息
        point_cloud_sub_ = nh_.subscribe("/processed_point_cloud", 1, &LaserScanFusion::pointCloudCallback, this);
        // 发布融合后的LaserScan消息
        fused_scan_pub_ = nh_.advertise<sensor_msgs::LaserScan>("/fusion_scan", 1);
    }

    // LaserScan回调函数
    void laserScanCallback(const sensor_msgs::LaserScanConstPtr& scan_msg) {
        latest_scan_ = *scan_msg;  // 保存最新的LaserScan消息
    }

    // 点云回调函数
    void pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*cloud_msg, *cloud);  // 将点云消息转换为PCL格式

        // 初始化LaserScan消息，基于最新的LaserScan来初始化
        sensor_msgs::LaserScan laser_scan_msg = latest_scan_;  // 使用原始的LaserScan初始化
        int num_readings = (laser_scan_msg.angle_max - laser_scan_msg.angle_min) / laser_scan_msg.angle_increment;

        // 将点云投影到XOY平面，并转换为LaserScan格式
        for (const auto& point : cloud->points) {
            // 忽略Z轴，直接计算点的XOY平面距离和角度
            float range = sqrt(point.x * point.x + point.y * point.y);
            float angle = atan2(point.y, point.x);  // 计算点的角度

            // 计算激光束的索引
            int index = (angle - laser_scan_msg.angle_min) / laser_scan_msg.angle_increment;
            if (index >= 0 && index < num_readings) {
                // 如果点云中的点距离比原始LaserScan中的更近，则更新range
                if (range < laser_scan_msg.ranges[index]) {
                    laser_scan_msg.ranges[index] = range;
                }
            }
        }

        // 发布融合后的LaserScan消息
        laser_scan_msg.header.stamp = ros::Time::now();
        fused_scan_pub_.publish(laser_scan_msg);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber laser_scan_sub_;
    ros::Subscriber point_cloud_sub_;
    ros::Publisher fused_scan_pub_;
    sensor_msgs::LaserScan latest_scan_;
    double scan_pub_rate_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "laser_scan_fusion");
    LaserScanFusion fusion;
    ros::spin();
    return 0;
}